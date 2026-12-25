"""The map archive's state machine: bus messages in, snapshots and session-index lines out.

It knows nothing of Zenoh: `feed(key, message, t_ns)` takes each message with the time it was received (the clock of
the machine that heard it; a replay passes the recording's log time), `tick(t_ns)` does what is due by time, `finish()`
what is due at shutdown. The service (service.py) wires it to the bus; replay.py feeds it a recorded session.

What it keeps, per robot and map id (store.py has the files): the grid assembled from `map/tiles` the way a console
does (`MapMirror`), the station graph (`map/stations`), the labelled objects (`map/objects`), the off-limits list and
the map's name (`map/status`), and from the runs the mapper reports (`map/status`: EXPLORING until ENDED) a line each
in the session index. Snapshots are taken

- `run_end`, 1.5 s after a run's end is announced, so the last tiles of the run are in (all kept),
- `new_map` / `load`, of the map the robot just left (all kept),
- `shutdown`, of every map held when the archiver stops (all kept),
- `saved`, when the robot saved the map (a new `MapStatus.saved_revision`): once the grid has reached that revision, or
  after SAVED_WAIT_S at the latest (the rover saves up to every 30 s while it moves: thinned like `interval`),
- `interval`, every INTERVAL_S while the map changes (thinned by store.Archive.thin).

Each map's `Keyframe` messages (`map/keyframe`) go into its `keyframes.jsonl`, once per id, from the time the map is worth
archiving (it has a station, or a snapshot was written); the pictures stay in the keyframe mirror.

A snapshot needs a whole grid. A map joined late (the archiver started in the middle of a build) has none until the
mapper's next full MapTiles, at most 60 s later; nothing is written for it meanwhile and a run that ends in that time
gets its index line without area and picture. A map the robot never put a cell, a station or a run on is not archived.
"""
from __future__ import annotations

import time
from typing import Any

from google.protobuf import json_format

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo.maps import grid, render
from robo.maps.store import Archive, log, utc, valid_name
from robo.slam import MapMirror, SnapshotAssembler

INTERVAL_S = 180.0          # an interval snapshot at most this often, and only if the map changed
FIRST_SNAPSHOT_S = 30.0     # a map seen for this long gets its first interval snapshot
SETTLE_S = 1.5              # after a run's end is announced, wait for the last tiles
RUN_SILENT_S = 300.0        # a run whose status has been silent this long is closed (END "SILENT")
RESUME_WAIT_S = 120.0       # a run found in the state file is closed as lost if no status confirms it by then
STATE_EVERY_S = 30.0
SESSION_FRESH_S = 6.0
MIN_AREA_M2 = 2.0           # a map with no station and no run is archived only from this much known floor (a restarted
                            # mapper's empty map shows 0.6 m2 around the robot)
KEEP_MAPS = 4              # maps held in memory per robot
MAX_DIRECTOR_CHANGES = 20
SAVED_WAIT_S = 75.0         # a saved snapshot waits this long at most for the grid to reach the saved revision (the mapper
                            # sends the whole map every 60 s)
KEYFRAMES_PENDING_MAX = 5000  # keyframes held for a map not yet worth archiving

_END = {v: k[4:] for k, v in pb.ExploreEnd.items()}
_GOAL_SRC = {v: k[12:].lower() for k, v in pb.GoalSource.items()}


def _pose(p: pb.Pose2D) -> dict:
    return {"x": round(p.x_m, 4), "y": round(p.y_m, 4), "yaw": round(p.yaw_rad, 4)}


def station_dict(s: pb.Station) -> dict:
    return {"id": s.id, "x": round(s.pose.x_m, 4), "y": round(s.pose.y_m, 4), "yaw": round(s.pose.yaw_rad, 4),
            "stamp_ns": s.stamp_ns, "keyframe_ids": list(s.keyframe_ids)}


def edge_dict(e: pb.StationEdge) -> dict:
    return {"from_id": e.from_id, "to_id": e.to_id, "kind": e.kind, "sigma_m": round(e.sigma_m, 4),
            "relative": _pose(e.relative)}


def object_dict(o: pb.MapObject) -> dict:
    return {"id": o.id, "label": o.label, "confidence": round(o.confidence, 3), "x_m": round(o.x_m, 4),
            "y_m": round(o.y_m, 4), "size_x_m": round(o.size_x_m, 4), "size_y_m": round(o.size_y_m, 4),
            "yaw_rad": round(o.yaw_rad, 4), "height_m": round(o.height_m, 3), "keyframe_ids": list(o.keyframe_ids),
            "first_seen_ns": o.first_seen_ns, "last_seen_ns": o.last_seen_ns,
            "operator_edited": o.operator_edited, "merged_from": list(o.merged_from)}


def edit_dict(e: pb.ObjectEditRecord) -> dict:
    """One line of the labeller's edit log (docs/labeller.md, operator edits), as a snapshot keeps it."""
    return {"sender": e.sender, "edit_id": e.edit_id, "kind": pb.ObjectEditKind.Name(e.kind), "object_ids": list(e.object_ids),
            "keyframe_ids": list(e.keyframe_ids), "undo_edit_id": e.undo_edit_id, "time_ns": e.time_ns, "undone": e.undone,
            "result_ids": list(e.result_ids), **({"undo_split_id": e.undo_split_id} if e.undo_split_id else {})}


def keyframe_line(kf: pb.Keyframe, t_ns: int) -> dict:
    """A keyframe as the archive keeps it: the whole message in protobuf's JSON mapping (field names as in the schema,
    64-bit numbers as strings, fields at their default left out), with its id and the time it was heard."""
    return {"id": kf.id, "t_ns": t_ns, "keyframe": json_format.MessageToDict(kf, preserving_proto_field_name=True)}


def keyframe_message(line: dict) -> pb.Keyframe:
    """The `Keyframe` a line of `keyframes.jsonl` holds, as it came off the bus."""
    return json_format.ParseDict(line["keyframe"], pb.Keyframe(), ignore_unknown_fields=True)


def rect_dict(r: pb.MapRect) -> dict:
    return {"min_x_m": round(r.min_x_m, 4), "min_y_m": round(r.min_y_m, 4), "max_x_m": round(r.max_x_m, 4),
            "max_y_m": round(r.max_y_m, 4)}


class _Map:
    def __init__(self, map_id: str, t_ns: int) -> None:
        self.map_id = map_id
        self.first_t = t_ns
        self.mirror = MapMirror()
        self.lagging = False
        self.st_asm = SnapshotAssembler("stations", "edges")
        self.ob_asm = SnapshotAssembler("objects")
        self.stations: list[dict] = []
        self.edges: list[dict] = []
        self.stations_revision = 0
        self.objects: list[dict] = []
        self.objects_revision = 0
        self.object_edits: list[dict] = []     # the labeller's operator edit log (map/object_edits), kept with the snapshot
        self.labeller = ""
        self.off_limits: list[dict] = []
        self.trail: dict | None = None      # the newest MapTrail, as the snapshot's meta keeps it
        self.name = ""
        self.began_at_home: bool | None = None
        self.home_evidence = ""
        self.last_sig: Any = None
        self.next_snap_t = t_ns + int(FIRST_SNAPSHOT_S * 1e9)
        self.runs = 0
        self.kf_ids: set[int] | None = None          # the keyframe ids written (read from the file on first need)
        self.kf_pending: list[dict] = []             # heard before the map was worth archiving
        self.saved_revision = 0                      # the newest saved revision a `saved` snapshot holds
        self.saved_due: dict | None = None           # a save heard: {"revision", "heard_ns", "rising"}
        self.saved_seen: int | None = None           # the saved revision of the first status heard of the map

    def has_grid(self) -> bool:
        return self.mirror.revision > 0 and "occupancy" in self.mirror.specs and \
            any(k[0] == "occupancy" for k in self.mirror.tiles)

    def signature(self) -> Any:
        return (self.mirror.revision, self.mirror.map_id, len(self.stations), self.stations_revision,
                tuple((o["id"], o["label"], round(o["x_m"], 1), round(o["y_m"], 1)) for o in self.objects),
                tuple((e["edit_id"], e["undone"]) for e in self.object_edits),
                tuple(tuple(r.values()) for r in self.off_limits), self.began_at_home, self.name)


class _Robot:
    def __init__(self, rid: str) -> None:
        self.id = rid
        self.maps: dict[str, _Map] = {}
        self.cur: str | None = None
        self.status: pb.MapStatus | None = None
        self.status_t = 0
        self.pose: dict | None = None
        self.info: dict = {}
        self.director: tuple[int, pb.DirectorState] | None = None
        self.run: dict | None = None
        self.closing: list[tuple[int, dict]] = []      # (due ns, run) ended, waiting for their last tiles
        self.resume: dict | None = None                # a run the state file said was open
        self.resume_t = 0
        self.state_t = 0
        self.last_reply_to = 0


class Archiver:
    def __init__(self, archive: Archive, namespace: str = "", robots: frozenset[str] | None = None,
                 interval_s: float = INTERVAL_S, merge: bool = False) -> None:
        # `merge`: fill an archive a live service is also writing. It reads and writes no state file, takes no
        # snapshot but a run's end, leaves a map's metadata as it is, and skips a run the index already holds.
        self.merge = merge
        self.archive = archive
        self.namespace = namespace or robo_bus.namespace()
        self.robots_filter = robots
        self.interval_ns = int(interval_s * 1e9)
        self.r: dict[str, _Robot] = {}
        self.sessions: dict[tuple, tuple[int, pb.SessionState]] = {}
        self.counts: dict[str, int] = {"snapshots": 0, "runs": 0, "no_grid": 0, "errors": 0, "refused_names": 0}
        self.now_ns = 0
        import threading
        self.lock = threading.RLock()
        archive.clean_orphans()

    # ------------------------------------------------------------------ input
    def feed(self, key: str, msg: Any, t_ns: int | None = None) -> None:
        t = t_ns if t_ns is not None else time.time_ns()
        rid, topic = robo_bus.topic_of(key)
        with self.lock:
            self.now_ns = max(self.now_ns, t)
            try:
                if rid is None:
                    if topic == "session/state" and isinstance(msg, pb.SessionState):
                        self.sessions[(msg.host, msg.pid, msg.sessions_dir)] = (t, msg)
                    return
                if self.robots_filter is not None and rid not in self.robots_filter:
                    return
                if not valid_name(rid):
                    self.counts["refused_names"] += 1
                    return
                fn = {"map/tiles": self._on_tiles, "map/stations": self._on_stations, "map/objects": self._on_objects,
                      "map/object_edits": self._on_object_edits, "map/trail": self._on_trail,
                      "map/status": self._on_status, "pose": self._on_pose, "info": self._on_info,
                      "map/director": self._on_director, "map/keyframe": self._on_keyframe}.get(topic)
                if fn is not None:
                    fn(self._robot(rid, t), msg, t)
            except Exception as e:                                        # one bad message never stops the archive
                self.counts["errors"] += 1
                log(f"{key}: {type(e).__name__}: {e}")
            self.tick(t)

    def _robot(self, rid: str, t: int) -> _Robot:
        r = self.r.get(rid)
        if r is None:
            r = self.r[rid] = _Robot(rid)
            saved = None if self.merge else self.archive.read_state(rid).get("run")
            if saved:
                r.resume, r.resume_t = saved, t
        return r

    def _map(self, r: _Robot, map_id: str, t: int) -> _Map | None:
        if not valid_name(map_id):
            self.counts["refused_names"] += 1
            return None
        mp = r.maps.get(map_id)
        if mp is None:
            mp = r.maps[map_id] = _Map(map_id, t)
            mp.next_snap_t = t + min(int(FIRST_SNAPSHOT_S * 1e9), self.interval_ns)
            meta = self.archive.map_meta(r.id, map_id)
            mp.name = meta.get("map_name", "")
            mp.began_at_home = meta.get("began_at_home")
            mp.home_evidence = meta.get("home_evidence", "")
            mp.saved_revision = int(meta.get("saved_revision") or 0)
            mp.runs =0 if self.merge else max([x.get("run") or 0 for x in self.archive.runs(r.id, map_id)
                                                if not x.get("imported")] or [0])
            while len(r.maps) > KEEP_MAPS:
                old = next((k for k in r.maps if k != r.cur and k != map_id), None)
                if old is None:
                    break
                del r.maps[old]
        return mp

    def _on_tiles(self, r: _Robot, m: pb.MapTiles, t: int) -> None:
        mp = self._map(r, m.map_id, t)
        if mp is None:
            return
        ok = mp.mirror.apply(m)
        mp.lagging = not ok

    def _on_stations(self, r: _Robot, m: pb.MapStations, t: int) -> None:
        mp = self._map(r, m.map_id, t)
        whole = mp.st_asm.add(m) if mp else None
        if whole is not None:
            # A station without a pose has no place on the map: every reader of a snapshot draws its stations, so it is left out.
            mp.stations = [station_dict(s) for s in whole.stations if s.HasField("pose")]
            mp.edges = [edge_dict(e) for e in whole.edges]
            mp.stations_revision = whole.revision
            self._flush_keyframes(r, mp)

    def _on_trail(self, r: _Robot, m: pb.MapTrail, t: int) -> None:
        """The newest path history the robot sent of this map, kept with each snapshot (`trail` in the meta: the message's
        arrays as they are; older than the one held is not taken)."""
        mp = self._map(r, m.map_id, t)
        if mp is None or len(m.y_mm) != len(m.x_mm):
            return
        if mp.trail is not None and m.last_stamp_ns and m.last_stamp_ns < mp.trail["last_stamp_ns"]:
            return
        mp.trail = {"revision": m.revision, "spacing_m": round(m.spacing_m, 4), "x_mm": list(m.x_mm), "y_mm": list(m.y_mm),
                    "flags": list(m.flags), "first_stamp_ns": m.first_stamp_ns, "last_stamp_ns": m.last_stamp_ns,
                    "stamp_clock": pb.TimeBase.Name(m.stamp_clock)}

    def _on_objects(self, r: _Robot, m: pb.MapObjects, t: int) -> None:
        mp = self._map(r, m.map_id, t)
        whole = mp.ob_asm.add(m) if mp else None
        if whole is not None:
            mp.objects = [object_dict(o) for o in whole.objects]
            mp.objects_revision = whole.revision
            mp.labeller = whole.labeller

    def _on_object_edits(self, r: _Robot, m: pb.ObjectEditLog, t: int) -> None:
        mp = self._map(r, m.map_id, t)
        if mp is not None:
            mp.object_edits = [edit_dict(e) for e in m.edits]

    def _on_keyframe(self, r: _Robot, m: pb.Keyframe, t: int) -> None:
        mp = self._map(r, m.map_id, t)
        if mp is None:
            return
        if mp.kf_ids is None:
            mp.kf_ids = self.archive.keyframe_ids(r.id, mp.map_id)
        if m.id in mp.kf_ids or any(x["id"] == m.id for x in mp.kf_pending):
            self.counts["keyframes_known"] = self.counts.get("keyframes_known", 0) + 1
            return
        if len(mp.kf_pending) >= KEYFRAMES_PENDING_MAX:
            mp.kf_pending.pop(0)
            self.counts["keyframes_dropped"] = self.counts.get("keyframes_dropped", 0) + 1
        mp.kf_pending.append(keyframe_line(m, t))
        self._flush_keyframes(r, mp)

    def merge_keyframes(self, items: list[tuple[str, pb.Keyframe, int]]) -> dict:
        """Keyframes read back from a recorded session (`(key, Keyframe, log time)`, those the logger caught up after a gap
        among them; sessions.py): each one a map lacks is added, as if heard live. A map held in memory takes it through
        the same path as the bus (written once the map is worth archiving); a map only on disk gets the line appended; a
        map the archive has not kept is left alone (`unarchived`). Nothing else of the archive changes."""
        out = {"added": 0, "known": 0, "unarchived": 0, "refused": 0}
        direct: dict[tuple[str, str], list[tuple[pb.Keyframe, int]]] = {}
        with self.lock:
            for key, kf, t in items:
                rid = robo_bus.topic_of(key)[0]
                if not rid or (self.robots_filter is not None and rid not in self.robots_filter):
                    continue
                if not (valid_name(rid) and valid_name(kf.map_id)):
                    out["refused"] += 1
                    continue
                r = self.r.get(rid)
                mp = r.maps.get(kf.map_id) if r is not None else None
                if mp is None:
                    direct.setdefault((rid, kf.map_id), []).append((kf, t))
                    continue
                if mp.kf_ids is None:
                    mp.kf_ids = self.archive.keyframe_ids(rid, mp.map_id)
                known = kf.id in mp.kf_ids or any(x["id"] == kf.id for x in mp.kf_pending)
                self._guard(self._on_keyframe, r, kf, t)
                out["known" if known else "added"] += 1
            for (rid, map_id), kfs in direct.items():
                have = self.archive.keyframe_ids(rid, map_id)
                if not (have or self.archive.map_meta(rid, map_id)):
                    out["unarchived"] += len(kfs)
                    continue
                lines = []
                for kf, t in kfs:
                    if kf.id in have:
                        out["known"] += 1
                        continue
                    have.add(kf.id)
                    lines.append(keyframe_line(kf, t))
                self.archive.append_keyframes(rid, map_id, lines)
                out["added"] += len(lines)
                self.counts["keyframes"] = self.counts.get("keyframes", 0) + len(lines)
            self.counts["keyframes_merged"] = self.counts.get("keyframes_merged", 0) + out["added"]
        return out

    def _flush_keyframes(self, r: _Robot, mp: _Map) -> None:
        """Write the keyframes heard, once the map is worth archiving: it has a station or the archive holds it already."""
        if not mp.kf_pending:
            return
        if not (mp.stations or self.archive.map_meta(r.id, mp.map_id)):
            return
        if mp.kf_ids is None:
            mp.kf_ids = self.archive.keyframe_ids(r.id, mp.map_id)
        lines = [x for x in mp.kf_pending if x["id"] not in mp.kf_ids]
        self.archive.append_keyframes(r.id, mp.map_id, lines)
        mp.kf_ids.update(x["id"] for x in lines)
        mp.kf_pending = []
        self.counts["keyframes"] = self.counts.get("keyframes", 0) + len(lines)

    def _on_pose(self, r: _Robot, m: pb.PoseEstimate, t: int) -> None:
        if m.HasField("map_pose"):           # without one it is no pose (interfaces.md section 9), but it names the map
            r.pose = {**_pose(m.map_pose), "state": pb.PoseState.Name(m.state).removeprefix("POSE_"), "map_id": m.map_id,
                      "map_revision": m.map_revision, "t_ns": t}
        if r.status is None and m.map_id and r.cur is None:      # no mapper status heard: the pose names the map
            self._set_current(r, m.map_id, t, None)

    def _on_info(self, r: _Robot, m: pb.Info, t: int) -> None:
        r.info = {"adapter_version": m.adapter_version, "description_commit": m.description_commit,
                  "firmware_version": m.firmware_version, "simulated": m.simulated, "hostname": m.hostname,
                  "kind": m.kind}

    def _on_director(self, r: _Robot, m: pb.DirectorState, t: int) -> None:
        r.director = (t, m)
        run = r.run
        if run is not None:
            now = self._director_view(r, t)
            ch = run["director"]["changes"]
            last = ch[-1] if ch else {"goal": run["director"]["goal"], "hints": run["director"]["hints"]}
            if now["goal"] != last["goal"] or now["hints"] != last["hints"]:
                if len(ch) < MAX_DIRECTOR_CHANGES:
                    ch.append({"t_ns": t, "goal": now["goal"], "hints": now["hints"]})

    def _director_view(self, r: _Robot, t: int) -> dict:
        if r.director is None or t - r.director[0] > 20e9:
            return {"goal": "", "goal_source": "", "hints": [], "model": "", "director": ""}
        d = r.director[1]
        return {"goal": d.goal, "goal_source": _GOAL_SRC.get(d.goal_source, ""), "hints": [h.text for h in d.hints],
                "model": d.model, "director": d.director}

    # ------------------------------------------------------------------ status, runs
    def _lab_session(self, t: int) -> tuple[str, str]:
        best = None
        for (seen, st) in self.sessions.values():
            if st.recording and st.session_id and t - seen <= SESSION_FRESH_S * 1e9:
                if best is None or (st.service, seen) > (best[1].service, best[0]):
                    best = (seen, st)
        return (best[1].session_id, best[1].path) if best else ("", "")

    def _set_current(self, r: _Robot, new_id: str, t: int, st: pb.MapStatus | None) -> None:
        old = r.cur
        if old == new_id:
            return
        if old is not None and old in r.maps:
            kind = "load" if st is not None and st.reply_kind == pb.MAP_COMMAND_LOAD_MAP and st.reply_accepted else "new_map"
            if r.run is not None and r.run["map_id"] == old:
                self._end_run(r, t, "MAP_CHANGED", "the robot moved to another map during the run", None)
            self._snapshot(r, r.maps[old], kind, t)
        r.cur = new_id
        self._map(r, new_id, t)

    def _on_status(self, r: _Robot, st: pb.MapStatus, t: int) -> None:
        if not st.map_id:
            return
        if not valid_name(st.map_id):
            self.counts["refused_names"] += 1
            return
        self._set_current(r, st.map_id, t, st)
        mp = self._map(r, st.map_id, t)
        if mp is None:
            return
        if st.map_name and st.map_name != mp.name:
            mp.name = st.map_name
            self.archive.update_map_meta(r.id, mp.map_id, map_name=mp.name)
        mp.off_limits = [rect_dict(x) for x in st.off_limits]
        if st.home_phase == "parked" and st.home_seen and st.home_park_error_m <= 0.5 and not mp.began_at_home:
            mp.began_at_home = True
            mp.home_evidence = f"a go-home run parked with the marker seen, error {st.home_park_error_m:.2f} m"
            self.archive.update_map_meta(r.id, mp.map_id, began_at_home=True, home_evidence=mp.home_evidence)
        if mp.saved_seen is None:
            mp.saved_seen = st.saved_revision
        if st.saved_revision > mp.saved_revision and (mp.saved_due is None or mp.saved_due["revision"] < st.saved_revision):
            mp.saved_due = {"revision": st.saved_revision, "heard_ns": t, "save_heard": st.saved_revision > mp.saved_seen}
        if r.resume is not None:
            self._resolve_resume(r, st, t)
        if st.explore_state == pb.EXPLORE_EXPLORING:
            if r.run is None:
                self._start_run(r, mp, st, t, joined=st.explore_time_s > 5.0)
            else:
                self._update_run(r, st, t)
        elif r.run is not None:
            if st.explore_state == pb.EXPLORE_ENDED:
                self._end_run(r, t, _END.get(st.end_reason, "OTHER"), st.end_text, st)
            else:
                self._end_run(r, t, "MAPPER_RESTARTED", "the mapper reports no run: it restarted", st)
        r.status, r.status_t = st, t
        r.last_reply_to = st.reply_to

    def _resolve_resume(self, r: _Robot, st: pb.MapStatus, t: int) -> None:
        saved, r.resume = r.resume, None
        est = t - int(st.explore_time_s * 1e9)
        if (st.explore_state == pb.EXPLORE_EXPLORING and saved["map_id"] == st.map_id
                and abs(est - saved["start_ns"]) < 20e9):
            saved["archive_restarts"] = saved.get("archive_restarts", 0) + 1
            r.run = saved
            log(f"{r.id}: resumed the run of {saved['map_id']} that began {utc(saved['start_ns'])}")
        else:
            self._write_line(r, saved, saved.get("last_seen_ns", t), "ARCHIVE_DOWN",
                             "the archive was not running when this run ended", None, complete=False)

    def _start_run(self, r: _Robot, mp: _Map, st: pb.MapStatus, t: int, joined: bool) -> None:
        start = max(0, t - int(st.explore_time_s * 1e9))
        sid, spath = self._lab_session(t)
        d = self._director_view(r, t)
        mp.runs = max([mp.runs] + [x.get("run") or 0 for x in self.archive.runs(r.id, mp.map_id)
                                   if not x.get("imported")]) + 1     # the index may have been filled by a replay
        r.run = {
            "robot": r.id, "namespace": self.namespace, "map_id": mp.map_id, "run": mp.runs,
            "start_ns": start, "joined_late": bool(joined), "kind": "go_home" if st.home_phase in
            ("approach", "search", "final") else "explore", "last_seen_ns": t,
            "director": {"mode": "external" if st.director == pb.DIRECTOR_EXTERNAL else "onboard",
                         "goal": d["goal"], "goal_source": d["goal_source"], "hints": d["hints"],
                         "model": d["model"], "director": d["director"], "changes": []},
            "limits": self._limits(st), "build": dict(r.info),
            "lab_sessions": [sid] if sid else [], "lab_session_path": spath, "returned_home": False,
            "path_m": 0.0, "frontiers_left": None,
        }
        self._update_run(r, st, t)
        self._persist(r, t, force=True)

    @staticmethod
    def _limits(st: pb.MapStatus) -> dict:
        lim = st.limits
        out = {"time_limit_s": round(lim.time_limit_s, 1), "speed_cap_mps": round(lim.speed_cap_mps, 3)}
        if lim.has_box:
            out["box"] = [round(lim.box_min_x_m, 2), round(lim.box_min_y_m, 2), round(lim.box_max_x_m, 2),
                          round(lim.box_max_y_m, 2)]
        return out

    def _update_run(self, r: _Robot, st: pb.MapStatus, t: int) -> None:
        run = r.run
        run["last_seen_ns"] = t
        run["path_m"] = round(st.path_m, 2)
        run["explore_time_s"] = round(st.explore_time_s, 1)
        run["frontiers_left"] = st.frontiers_left if st.frontiers_known else None
        run["last_choice_source"] = pb.ChoiceSource.Name(st.last_choice_source)
        if st.home_phase and run["kind"] != "go_home":
            run["returned_home"] = True
        sid, _ = self._lab_session(t)
        if sid and sid not in run["lab_sessions"]:
            run["lab_sessions"].append(sid)
        if r.pose:
            run["pose_end"] = {k: r.pose[k] for k in ("x", "y", "yaw", "state", "map_revision")}

    def _end_run(self, r: _Robot, t: int, reason: str, text: str, st: pb.MapStatus | None) -> None:
        run, r.run = r.run, None
        if run is None:
            return
        if st is not None:
            self._update_run_from_end(run, st)
        run["end"] = {"t_ns": t, "reason": reason, "text": text}
        r.closing.append((t + int(SETTLE_S * 1e9), run))
        self._persist(r, t, force=True)

    @staticmethod
    def _update_run_from_end(run: dict, st: pb.MapStatus) -> None:
        # an ENDED status keeps the run's totals until the next run begins
        if st.explore_state == pb.EXPLORE_ENDED:
            run["path_m"] = round(st.path_m, 2)
            run["explore_time_s"] = round(st.explore_time_s, 1)
            run["frontiers_left"] = st.frontiers_left if st.frontiers_known else None
        run["last_choice_source"] = pb.ChoiceSource.Name(st.last_choice_source)
        if st.home_phase == "parked":
            run["home"] = {"parked": True, "home_seen": st.home_seen, "park_error_m": round(st.home_park_error_m, 3)}
        run["saved_revision"] = st.saved_revision

    def _write_line(self, r: _Robot, run: dict, end_ns: int, reason: str, text: str, mp: _Map | None,
                    complete: bool = True, snap: dict | None = None) -> dict:
        start = run["start_ns"]
        area = None
        if snap is not None and snap.get("stats"):
            s = snap["stats"]
            area = {"free_m2": s["free_m2"], "occupied_m2": s["occupied_m2"], "known_m2": s["known_m2"],
                    "unknown_border_m2": s["unknown_border_m2"]}
        d = run["director"]
        sids = run.get("lab_sessions", [])
        line = {
            "v": 1, "robot": run["robot"], "namespace": run["namespace"], "map_id": run["map_id"],
            "map_name": (mp.name if mp else "") or "", "run": run["run"], "kind": run["kind"], "imported": False,
            "start_ns": start, "start_utc": utc(start), "end_ns": end_ns, "end_utc": utc(end_ns),
            "duration_s": round((end_ns - start) / 1e9, 1), "end_reason": reason, "end_text": text,
            "complete": complete, "joined_late": run["joined_late"], "archive_restarts": run.get("archive_restarts", 0),
            "path_m": run.get("path_m"), "explore_time_s": run.get("explore_time_s"),
            "stations": len(mp.stations) if mp else None, "objects": len(mp.objects) if mp else None,
            "area": area, "frontiers_left": run.get("frontiers_left"),
            "frontier_cells": snap["stats"]["frontier_cells"] if snap and snap.get("stats") else None,
            "director": {"mode": d["mode"], "model": d["model"], "director": d["director"], "goal": d["goal"],
                         "goal_source": d["goal_source"], "hints": d["hints"], "changes": d["changes"],
                         "last_choice_source": run.get("last_choice_source", "")},
            "limits": run.get("limits"), "pose_end": run.get("pose_end"), "build": run.get("build"),
            "lab_session": {"id": sids[0] if sids else "", "ids": sids, "path": run.get("lab_session_path", ""),
                            "from_ns": start, "to_ns": end_ns},
            "snapshot": snap["seq"] if snap else None, "revision": snap["revision"] if snap else None,
            "home": run.get("home"), "returned_home": run.get("returned_home", False),
            "began_at_home": mp.began_at_home if mp else None,
        }
        self.archive.append_run(run["robot"], line)
        self.counts["runs"] += 1
        return line

    def _known(self, run: dict) -> bool:
        """True if the index already holds this run (same map, began within 30 s): a replay must not write it twice."""
        return any(abs(x.get("start_ns", 0) - run["start_ns"]) < 30e9 for x in self.archive.runs(run["robot"], run["map_id"])
                   if not x.get("imported"))

    def _finalize(self, r: _Robot, run: dict, t: int) -> None:
        if self.merge and self._known(run):
            self.counts["known_runs"] = self.counts.get("known_runs", 0) + 1
            return
        mp = r.maps.get(run["map_id"])
        snap = None
        if mp is not None:
            snap = self._snapshot(r, mp, "run_end", t, run=run)
        end = run["end"]
        self._write_line(r, run, end["t_ns"], end["reason"], end["text"], mp, snap=snap,
                         complete=end["reason"] not in ("OPEN", "SILENT"))
        self._persist(r, t, force=True)

    # ------------------------------------------------------------------ snapshots
    def _saved_due(self, r: _Robot, mp: _Map, t: int, final: bool = False) -> None:
        """Take the `saved` snapshot of a save heard, once the grid holds the saved revision (the rover's saved revision is
        its grid's), or after SAVED_WAIT_S with the grid as it is; `final` (shutdown): now, with what is held."""
        due = mp.saved_due
        if due is None:
            return
        waited = t - due["heard_ns"]
        reached = mp.mirror.revision >= due["revision"]
        if not final and (waited < SETTLE_S * 1e9 or (not reached and waited < SAVED_WAIT_S * 1e9)):
            return
        mp.saved_due = None
        mp.saved_revision = max(mp.saved_revision, due["revision"])     # not asked again for this revision
        if not mp.has_grid():
            self.counts["saved_no_grid"] = self.counts.get("saved_no_grid", 0) + 1
            log(f"{r.id}/{mp.map_id}: saved revision {due['revision']} not kept: no whole grid yet")
            return
        snap = self._snapshot(r, mp, "saved", t, saved={**due, "reached": reached})
        if snap is not None:
            self.archive.update_map_meta(r.id, mp.map_id, saved_revision=due["revision"], saved_name=mp.name,
                                         saved_snapshot=snap["seq"])

    def _snapshot(self, r: _Robot, mp: _Map, kind: str, t: int, run: dict | None = None,
                  saved: dict | None = None) -> dict | None:
        """Write a snapshot of the map as held; the meta it wrote (with `seq`, `stats`) or None."""
        if self.merge and kind not in ("run_end", "saved"):
            return None
        if not mp.has_grid():
            if kind == "run_end":
                self.counts["no_grid"] += 1
            return None
        layers = grid.layers_from_mirror(mp.mirror)
        cell = mp.mirror.cell_m
        stats = grid.stats(layers, cell)
        sig = mp.signature()
        worthwhile = stats["known_m2"] >= MIN_AREA_M2 or bool(mp.stations) or run is not None or saved is not None
        if not worthwhile:
            return None
        if kind not in ("run_end", "saved") and sig == mp.last_sig:
            return None
        sid, _ = self._lab_session(t)
        meta = {
            "format": 1, "kind": kind, "time_ns": t, "time_utc": utc(t), "namespace": self.namespace,
            "map_name": mp.name, "revision": mp.mirror.revision, "cell_m": cell,
            "tile_cells": mp.mirror.tile_cells, "stale": mp.lagging, "imported": False,
            "run": run["run"] if run else None, "stats": stats, "stations": mp.stations, "edges": mp.edges,
            "stations_revision": mp.stations_revision, "objects": mp.objects, "objects_revision": mp.objects_revision,
            "object_edits": mp.object_edits, "labeller": mp.labeller, "off_limits": mp.off_limits, "trail": mp.trail,
            "home": {"began_at_home": mp.began_at_home, "evidence": mp.home_evidence},
            "pose": r.pose if r.pose and r.pose.get("map_id") == mp.map_id else None,
            "build": dict(r.info), "lab_session": sid,
            "frontiers_left": run.get("frontiers_left") if run else None,
        }
        if saved is not None:
            # the save: the robot's saved revision, when the archive heard it, whether it heard the revision rise (false:
            # it joined after the save, so the grid may be newer than what was saved) and whether the grid had reached it
            meta["saved"] = {"revision": saved["revision"], "heard_ns": saved["heard_ns"],
                             "save_heard": saved["save_heard"], "reached": saved["reached"]}
        png = None
        if kind not in ("interval", "saved"):           # those two are drawn on request
            try:
                seq_next = self.archive.next_seq(r.id, mp.map_id)
                png = render.render_png({**meta, "robot": r.id, "map_id": mp.map_id, "seq": seq_next}, layers)
            except Exception as e:
                log(f"{r.id}/{mp.map_id}: could not draw the picture: {type(e).__name__}: {e}")
        seq = self.archive.write_snapshot(r.id, mp.map_id, meta, layers, png)
        have = self.archive.map_meta(r.id, mp.map_id)
        fields = dict(map_name=mp.name, namespace=self.namespace, first_seen_ns=have.get("first_seen_ns", mp.first_t),
                      began_at_home=mp.began_at_home, home_evidence=mp.home_evidence, cell_m=cell, imported=False)
        if self.merge:      # a map the archive already holds keeps what it says; only blanks are filled
            fields = {k: v for k, v in fields.items() if have.get(k) in (None, "") and v not in (None, "")}
            if mp.name and not have.get("map_name"):
                fields["map_name"] = mp.name
        self.archive.update_map_meta(r.id, mp.map_id, **fields)
        self._flush_keyframes(r, mp)            # the map is archived now: its keyframes go with it
        mp.last_sig = sig
        mp.next_snap_t = t + self.interval_ns
        self.counts["snapshots"] += 1
        if kind in ("interval", "saved"):
            self.archive.thin(r.id, mp.map_id, kind)
        return {**meta, "seq": seq}

    # ------------------------------------------------------------------ time
    def tick(self, t: int | None = None) -> None:
        t = t if t is not None else time.time_ns()
        with self.lock:
            self.now_ns = max(self.now_ns, t)
            for r in self.r.values():
                due = [x for x in r.closing if x[0] <= t]
                if due:
                    r.closing = [x for x in r.closing if x[0] > t]
                    for _, run in due:
                        self._guard(self._finalize, r, run, t)
                if r.run is not None and r.status is not None and t - r.status_t > RUN_SILENT_S * 1e9:
                    self._end_run(r, r.status_t, "SILENT", f"no map status for {RUN_SILENT_S:.0f} s", None)
                if r.resume is not None and t - r.resume_t > RESUME_WAIT_S * 1e9 and r.status is None:
                    saved, r.resume = r.resume, None
                    self._write_line(r, saved, saved.get("last_seen_ns", t), "ARCHIVE_DOWN",
                                     "the archive was down and heard no status afterwards", None, complete=False)
                    self._persist(r, t, force=True)
                for m in list(r.maps.values()):
                    if m.saved_due is not None:
                        self._guard(self._saved_due, r, m, t)
                mp = r.maps.get(r.cur) if r.cur else None
                if mp is not None and t >= mp.next_snap_t:
                    self._guard(self._snapshot, r, mp, "interval", t)
                    mp.next_snap_t = max(mp.next_snap_t, t + self.interval_ns)
                self._persist(r, t)

    def _guard(self, fn, *a, **kw):
        try:
            return fn(*a, **kw)
        except Exception as e:
            self.counts["errors"] += 1
            log(f"{fn.__name__}: {type(e).__name__}: {e}")
            return None

    def _persist(self, r: _Robot, t: int, force: bool = False) -> None:
        if self.merge or (not force and (r.run is None or t - r.state_t < STATE_EVERY_S * 1e9)):
            return
        r.state_t = t
        try:
            self.archive.write_state(r.id, {"run": r.run if r.run is not None else (r.resume or None), "t_ns": t})
        except OSError as e:
            log(f"{r.id}: could not write the state file: {e}")

    def finish(self, close_open: bool = False) -> None:
        """At shutdown: finish the runs waiting for their last tiles, take a save still waiting for its grid, and snapshot
        every map held. A run still open is
        left in the state file for the next start to resume, or (`close_open`, for a replay) closed as `OPEN`."""
        with self.lock:
            t = self.now_ns or time.time_ns()
            for r in self.r.values():
                for _, run in r.closing:
                    self._guard(self._finalize, r, run, t)
                r.closing = []
                if r.run is not None and close_open:
                    run = r.run
                    self._end_run(r, t, "OPEN", "the run was still going when the recording or the archive ended", None)
                    for _, run in r.closing:
                        self._guard(self._finalize, r, run, t)
                    r.closing = []
                for mp in r.maps.values():
                    self._guard(self._saved_due, r, mp, t, final=True)
                    self._guard(self._snapshot, r, mp, "shutdown", t)
                    self._guard(self._flush_keyframes, r, mp)
                self._persist(r, t, force=True)

    def health(self) -> dict:
        with self.lock:
            return {**self.counts, "robots": sorted(self.r),
                    "open_runs": sum(1 for r in self.r.values() if r.run is not None)}
