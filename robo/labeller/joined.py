"""What the labeller knows of two saved maps, carried into the map they were joined into (docs/labeller.md, "Joined maps";
rover-bot#164).

A join makes a NEW map: A's stations and keyframes under their own ids, B's with an offset added, every pose solved again.
The mapper announces no keyframe of a map it loads, only the station graph (`MapStations`: each station's id, pose, time
and keyframe ids), so this finds out from the graph which of the maps the labeller has a history of are in it:

  * a keyframe of a kept history was taken at the station that has the newest `stamp_ns` before its `capture_ns` (both
    are kept to the nanosecond by a save and by a join, and both are set in one go from one clock);
  * the station's and the keyframe's ids then differ from the joined map's by two offsets, the same for the whole map
    (`match`). One pair of offsets must fit more than half of the map's keyframes, and only one, else it is not taken.

Nothing else is asked of the mapper, and a join of a join, or one with a cut or chosen map id, is found the same way.

`carry` then writes the histories found into the joined map's own directory, in the format history.py replays, so a restart,
an edit and the next join treat them like any other: ids moved by the offsets, every sighting moved with its station
(joined pose o announced pose^-1, which also takes in what the map was corrected by since), crops and occupancy grids copied,
the operator's edits and the labeller's splits moved to the new sighting refs, object ids kept (the first map's as they
are, the next one's above them). The maps carried from are only read.
"""
from __future__ import annotations

import base64
import bisect
import collections
import json
import math
import os
import re
import shutil
import time
from dataclasses import dataclass, field
from pathlib import Path

from google.protobuf.message import DecodeError

import robo_v1_pb2 as pb
from robo.labeller.history import History, read_ids

VIEW_STATION = 0xFFFFFFFF          # Keyframe.station_id of a view keyframe: taken on the way, at no station (rover-bot view_keyframe.hpp)
OWN_IDS = 900_000_000              # a carried view keyframe whose id a new keyframe of the joined map may get: an id from here on
EARLY_NS = 1_100_000_000           # a station's first picture may be this much older than its stop (rover-bot station_keeper.hpp: 1 s)
LATE_NS = 600_000_000_000          # and its last this much younger (180 s is the longest on the maps recorded so far)

Pose = tuple[float, float, float]


def compose(a: Pose, b: Pose) -> Pose:
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def inverse(a: Pose) -> Pose:
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def pose_of(p: pb.Pose2D) -> Pose:
    return p.x_m, p.y_m, p.yaw_rad


@dataclass(frozen=True)
class Offsets:
    station: int
    keyframe: int


@dataclass
class Source:
    """A map whose keyframes are in the joined one."""
    map_id: str
    at: Offsets
    fits: int                                       # keyframes the offsets explain
    # what `carry` did with it
    keyframes: int = 0
    views: int = 0                                  # of those, view keyframes
    left_out: int = 0                               # labelled keyframes with no place in the joined map
    edits: int = 0
    edits_cut: list[int] = field(default_factory=list)   # edits in force that lost sightings (they were on keyframes left out)
    splits: int = 0


def read_rows(directory: Path, name: str) -> list[dict]:
    p = Path(directory) / name
    if not p.exists():
        return []
    out = []
    for line in p.read_text(encoding="utf-8").splitlines():
        try:
            out.append(json.loads(line))
        except ValueError:
            continue                                # a torn last line
    return out


def with_keyframes(rows: list[dict]) -> list[tuple[dict, pb.Keyframe]]:
    """Lines of keyframes.jsonl, each with its message; one whose message cannot be read is left out."""
    out = []
    for r in rows:
        kf = pb.Keyframe()
        try:
            kf.ParseFromString(base64.b64decode(r["pb"]))
        except (KeyError, ValueError, DecodeError):
            continue
        out.append((r, kf))
    return out


# -- which maps are in it ------------------------------------------------------------------------------------------
class Times:
    """The stations of a graph by the time the robot stopped at them."""

    def __init__(self, stations) -> None:
        self.stations = sorted((s for s in stations if s.stamp_ns and s.keyframe_ids), key=lambda s: s.stamp_ns)
        self.stamps = [s.stamp_ns for s in self.stations]

    def at(self, capture_ns: int) -> list[pb.Station]:
        """The station the robot was at when it took a picture at `capture_ns`: the newest stop before it. (More than one
        where a map was joined in twice: its stations are then there twice, with one time.)"""
        i = bisect.bisect_right(self.stamps, capture_ns + EARLY_NS)
        if not capture_ns or i == 0 or capture_ns - self.stamps[i - 1] > LATE_NS:
            return []
        return self.stations[bisect.bisect_left(self.stamps, self.stamps[i - 1]):i]


def match(keyframes: list[pb.Keyframe], stations: list[pb.Station]) -> tuple[Offsets | None, int, str]:
    """(the offsets that put a map's keyframes into the graph `stations`, how many they explain, why not). Not found
    and no reason: none of the map's keyframes was taken at one of these stations."""
    times = Times(stations)
    votes: collections.Counter = collections.Counter()
    asked = 0
    for kf in keyframes:
        if kf.station_id == VIEW_STATION:
            continue
        asked += 1
        for s in times.at(kf.capture_ns):
            for kid in s.keyframe_ids:
                votes[Offsets(s.id - kf.station_id, kid - kf.id)] += 1
    if not votes:
        return None, 0, ""
    best = max(votes.values())
    if 2 * best <= asked:
        return None, best, f"only {best} of its {asked} keyframes fit"
    top = sorted((o for o, n in votes.items() if n == best), key=lambda o: (o.station, o.keyframe))
    first = [o for o in top if o.station == top[0].station]
    if len(first) > 1:                               # too few pictures named to say which is which
        return None, best, f"its {asked} keyframes fit in {len(first)} ways"
    return top[0], best, ""


def find_sources(root: Path, graph: pb.MapStations,
                 waiting: dict[str, list[pb.Keyframe]] | None = None) -> tuple[list[Source], list[str]]:
    """The maps under `root` (and those of `waiting`: keyframes not labelled yet, by map) that are in the graph, in the order
    of their ids there (a join before the maps it was made of); and, in words, those partly in it that cannot be placed."""
    waiting = waiting or {}
    root = Path(root)
    kept = {p.name for p in root.iterdir() if p.is_dir() and not p.is_symlink()} if root.is_dir() else set()
    found, problems = [], []
    for map_id in sorted((kept | set(waiting)) - {graph.map_id}):
        rows = with_keyframes(read_rows(root / map_id, "keyframes.jsonl")) if map_id in kept else []
        if any(graph.map_id in r.get("block", ()) for r, _ in rows):
            continue                                 # a join of this map, not a part of it
        at, n, why = match([kf for _, kf in rows] + waiting.get(map_id, []), list(graph.stations))
        if at is not None:
            src = Source(map_id, at, n)
            placer = Placer(src, graph)
            if all(placer.moved(kf) is not None for r, kf in rows if r.get("block") and kf.station_id != VIEW_STATION):
                found.append(src)                    # (else: a join that shares one of its maps with this one)
        elif why:
            problems.append(f"{map_id}: {why}")
    found.sort(key=lambda s: (s.at.keyframe, -s.fits, s.map_id))
    return found, problems


def unknown_stations(graph: pb.MapStations, known: set[int]) -> list[int]:
    """The stations with keyframes none of which is in `known`."""
    return [s.id for s in graph.stations if s.keyframe_ids and known.isdisjoint(s.keyframe_ids)]


def in_words(ids: list[int]) -> str:
    """[3, 4, 5, 9] -> "3 to 5, 9"."""
    runs: list[list[int]] = []
    for i in sorted(ids):
        if runs and i == runs[-1][1] + 1:
            runs[-1][1] = i
        else:
            runs.append([i, i])
    return ", ".join(f"{a} to {b}" if a != b else str(a) for a, b in runs)


# -- moving one keyframe -------------------------------------------------------------------------------------------
class Placer:
    """Where the keyframes of one source map are in the joined one."""

    def __init__(self, source: Source, graph: pb.MapStations) -> None:
        self.source, self.map_id = source, graph.map_id
        self.times = Times(graph.stations)
        self.station_of = {kid: s for s in graph.stations for kid in s.keyframe_ids}

    def moved(self, kf: pb.Keyframe) -> pb.Keyframe | None:
        """A station keyframe as the joined map has it (its picture there is the same one, under its new id); None when the
        joined map does not hold it. The time must fit as well as the ids: a map gone on with after the join, and the joined map
        gone on with, both give the next ids to new keyframes."""
        new = kf.id + self.source.at.keyframe
        for s in self.times.at(kf.capture_ns):
            if s.id == kf.station_id + self.source.at.station and new in s.keyframe_ids:
                return self.renamed(kf, new, s.id, pose_of(s.pose))
        return None

    def renamed(self, kf: pb.Keyframe, kf_id: int, station_id: int, pose: Pose) -> pb.Keyframe:
        out = pb.Keyframe()
        out.CopyFrom(kf)
        out.map_id, out.id, out.station_id = self.map_id, kf_id, station_id
        out.pose.x_m, out.pose.y_m, out.pose.yaw_rad = pose
        out.image_url = re.sub(rf"/{kf.id}\.jpg$", f"/{kf_id}.jpg", kf.image_url)
        return out


def move_row(row: dict, before: pb.Keyframe, after: pb.Keyframe, block: list[str]) -> dict:
    """A line of keyframes.jsonl as the joined map's: every place and bearing in it moved as the robot's pose was."""
    t = compose(pose_of(after.pose), inverse(pose_of(before.pose)))
    out = dict(row, id=after.id, pb=base64.b64encode(after.SerializeToString()).decode(), block=block)
    if row.get("occ") is not None and "occ_at" not in row:
        out["occ_at"] = list(pose_of(before.pose))         # the grid stays as it was drawn: where the robot is in it
    sightings = []
    for i, d in enumerate(row["sightings"]):
        d = dict(d, keyframe_id=after.id, ref=[after.id, i])
        d["x_m"], d["y_m"], d["yaw_rad"] = compose(t, (d["x_m"], d["y_m"], d["yaw_rad"]))
        for k in ("bearing_a", "bearing_b"):
            if k in d:
                d[k] = wrap(d[k] + t[2])
        if d.get("cam_x") is not None and d.get("cam_y") is not None:
            d["cam_x"], d["cam_y"], _ = compose(t, (d["cam_x"], d["cam_y"], 0.0))
        if d.get("station", -1) >= 0:
            d["station"] = after.station_id
        if d.get("view") is not None:
            v = dict(d["view"])
            v["cam_x"], v["cam_y"], v["bearing"] = compose(t, (v["cam_x"], v["cam_y"], v["bearing"]))
            d["view"] = v
        sightings.append(d)
    out["sightings"] = sightings
    return out


# -- carrying ------------------------------------------------------------------------------------------------------
class _Carry:
    """The joined map's files as they will be: what it has already, then what each source adds that is not there yet."""

    def __init__(self, root: Path, graph: pb.MapStations) -> None:
        self.root, self.graph = Path(root), graph
        self.hist = History(self.root, graph.map_id)
        d = self.hist.dir
        self.own_rows, self.own_poses = read_rows(d, "keyframes.jsonl"), read_rows(d, "poses.jsonl")
        self.rows: list[dict] = []
        self.poses: list[dict] = []
        self.edits, self.splits = read_rows(d, "edits.jsonl"), read_rows(d, "splits.jsonl")
        self.next, self.owner, self.retired = self.hist.read_ids() or (1, {}, {})
        self.next_split = 1 + max((int(s.get("split_id", 0)) for s in self.splits), default=0)
        self.by_capture: dict[int, int] = {}                  # capture time -> the keyframe id it has here: one picture is carried once
        self.labelled: set[int] = set()
        for r, kf in with_keyframes(self.own_rows):
            self._note(r["id"], kf.capture_ns)
        self.posed = {p["id"] for p in self.own_poses}
        self.own_id = max([OWN_IDS - 1, *self.labelled, *self.posed]) + 1

    def _note(self, kf_id: int, capture_ns: int) -> None:
        self.labelled.add(kf_id)
        if capture_ns:
            self.by_capture[capture_ns] = kf_id

    def add(self, src: Source) -> None:
        d = self.root / src.map_id
        ids = self._keyframes(src, d)
        self._records(src, d, ids)

    def _keyframes(self, src: Source, d: Path) -> dict[int, int]:
        """The sightings and the driven line; returns the source's keyframe id -> the joined map's, of those that have a place."""
        placer = Placer(src, self.graph)
        rows = with_keyframes(read_rows(d, "keyframes.jsonl"))
        poses = read_rows(d, "poses.jsonl")
        moved = {kf.id: m for _, kf in rows if kf.station_id != VIEW_STATION and (m := placer.moved(kf)) is not None}
        # What the join did to the map around each keyframe, by the station keyframe nearest in the order they were taken (what
        # else is in the source, a view keyframe or a pose of one never labelled, moves with that one).
        shifts = sorted((kf.id, compose(pose_of(moved[kf.id].pose), inverse(pose_of(kf.pose)))) for _, kf in rows if kf.id in moved)
        at = [i for i, _ in shifts]

        def shift(kf_id: int) -> Pose:
            i = bisect.bisect_left(at, kf_id)
            near = [k for k in (i - 1, i) if 0 <= k < len(at)]
            return shifts[min(near, key=lambda k: abs(at[k] - kf_id))][1]

        last = max((i for i in placer.station_of if i - src.at.keyframe in moved), default=-1)
        for _, kf in rows:
            if kf.id not in moved and kf.station_id == VIEW_STATION and shifts:
                new = self.by_capture.get(kf.capture_ns) if kf.capture_ns else None
                if new is None:
                    new = kf.id + src.at.keyframe
                    if new > last or new < 0 or kf.id >= OWN_IDS or new in self.labelled:   # past the source's last station the id is a new keyframe's
                        new, self.own_id = self.own_id, self.own_id + 1
                moved[kf.id] = placer.renamed(kf, new, VIEW_STATION, compose(shift(kf.id), pose_of(kf.pose)))
        ids = {i: m.id for i, m in moved.items()}

        counted = [0]                                          # after n lines of the source: how many of them were carried
        base = len(self.rows)
        for r, kf in rows:
            m = moved.get(kf.id)
            take = m is not None and m.id not in self.labelled and not (kf.capture_ns and kf.capture_ns in self.by_capture)
            counted.append(counted[-1] + take)
            if m is None:
                src.left_out += 1
            elif take:
                self._copy(d, r, m.id)
                self.rows.append(move_row(r, kf, m, [src.map_id, *r.get("block", [])]))
                self._note(m.id, kf.capture_ns)
                src.keyframes += 1
                src.views += kf.station_id == VIEW_STATION
            elif kf.capture_ns in self.by_capture:             # carried already (from the join this map went into): the same picture
                ids[kf.id] = self.by_capture[kf.capture_ns]

        fresh = True                                           # the robot was not driven from the last map's end to this one's start
        for p in poses if shifts else []:
            new = ids.get(p["id"], p["id"] + src.at.keyframe)
            station = placer.station_of.get(new)
            if new in self.posed or (p["id"] not in ids and station is None and new > last):
                continue
            x, y, _ = pose_of(station.pose) if station is not None else compose(shift(p["id"]), (p["x"], p["y"], 0.0))
            n = base + counted[min(int(p.get("n", 0)), len(rows))]
            self.poses.append({"id": new, "x": x, "y": y, "n": n, **({"gap": True} if fresh or p.get("gap") else {})})
            self.posed.add(new)
            fresh = False
        return ids

    def _copy(self, d: Path, row: dict, new_id: int) -> None:
        for i, s in enumerate(row["sightings"]):
            crop = d / "crops" / f"{row['id']}-{i}.jpg"
            if s.get("view") is not None and crop.exists():
                shutil.copyfile(crop, self.hist.dir / "crops" / f"{new_id}-{i}.jpg")
        occ = row.get("occ")
        if occ is not None and (d / occ).exists() and not (self.hist.dir / occ).exists():     # (named by its content)
            shutil.copyfile(d / occ, self.hist.dir / occ)

    def _records(self, src: Source, d: Path, ids: dict[int, int]) -> None:
        """The object ids, the splits and the operator's edits, on the new sighting refs."""
        def ref(r) -> tuple[int, int] | None:
            return (ids[r[0]], r[1]) if r[0] in ids else None

        def refs(rs) -> list[tuple[int, int]]:
            return sorted(q for q in map(ref, rs) if q is not None)

        edits, splits = read_rows(d, "edits.jsonl"), read_rows(d, "splits.jsonl")
        kept = read_ids(d)
        if kept is None:                                       # a history of before ids.json: new numbers, past those its edits name
            named = [i for e in edits for i in (*e.get("object_ids", []), *e.get("result_ids", []), *(p[0] for p in e.get("parts", [])))]
            kept = (max(named, default=0) + 1, {}, {})
        nxt, owner, retired = kept
        up = self.next - 1                                     # the first map's objects keep their ids, the next one's go above them
        here: dict[int, int] = {}
        for r, oid in owner.items():                           # an object that is here already (from the join this map went into)
            q = ref(r)
            if q is not None and q in self.owner:
                here.setdefault(oid, self.owner[q])

        def oid_of(i: int) -> int:
            return here.get(i, i + up)

        for r, oid in owner.items():
            q = ref(r)
            if q is not None:
                self.owner.setdefault(q, oid_of(oid))
        self.retired.update({oid_of(a): oid_of(b) for a, b in retired.items() if oid_of(a) != oid_of(b)})
        self.next = up + nxt

        split_ids: dict[int, int] = {}
        have = {(json.dumps(s["a"]), json.dumps(s["b"])): int(s["split_id"]) for s in self.splits}
        for s in splits:
            a, b = refs(s["a"]), refs(s["b"])
            if s.get("op") != "split" or not a or not b:
                continue
            key = (json.dumps(a), json.dumps(b))
            old = int(s["split_id"])
            if key in have:
                split_ids.setdefault(old, have[key])
                continue
            if old not in split_ids:
                split_ids[old], self.next_split = self.next_split, self.next_split + 1
                src.splits += 1
            self.splits.append(dict(s, split_id=split_ids[old], a=a, b=b, keyframes=sorted(ids[k] for k in s["keyframes"] if k in ids),
                                    **{"from": oid_of(s["from"]), "ids": [oid_of(i) for i in s["ids"]], "from_map": src.map_id}))

        done = {(e.get("sender"), e.get("edit_id")) for e in self.edits}
        undone = {e.get("undo_edit_id") for e in edits if e.get("kind") == pb.OBJECT_EDIT_UNDO}
        for e in edits:
            if e.get("op") != "edit" or (e["sender"], e["edit_id"]) in done:
                continue
            must = [refs(g) for g in e.get("must", [])]
            cannot = [(refs(a), refs(b)) for a, b in e.get("cannot", [])]
            before = sum(len(g) for g in e.get("must", [])) + sum(len(a) + len(b) for a, b in e.get("cannot", []))
            if sum(map(len, must)) + sum(len(a) + len(b) for a, b in cannot) < before and e["edit_id"] not in undone:
                src.edits_cut.append(e["edit_id"])
            self.edits.append(dict(
                e, object_ids=[oid_of(i) for i in e.get("object_ids", [])], result_ids=[oid_of(i) for i in e.get("result_ids", [])],
                keyframe_ids=[ids[k] for k in e.get("keyframe_ids", []) if k in ids],
                must=[g for g in must if g], cannot=[p for p in cannot if p[0] and p[1]],
                parts=[[oid_of(i), refs(rs)] for i, rs in e.get("parts", [])], was=[[oid_of(i), refs(rs)] for i, rs in e.get("was", [])],
                undo_split_id=split_ids.get(e.get("undo_split_id", 0), 0), from_map=src.map_id))
            src.edits += 1

    def write(self, sources: list[Source]) -> None:
        """Each file whole, through a temporary one; the poses, by which a map's stations count as known, last: a carrying cut
        short is done again, and adds only what is not there."""
        n = len(self.rows)
        own = [dict(p, n=int(p.get("n", 0)) + n) for p in self.own_poses]
        self._replace("keyframes.jsonl", self.rows + self.own_rows)
        if self.edits:
            self._replace("edits.jsonl", self.edits)
        if self.splits:
            self._replace("splits.jsonl", self.splits)
        self.hist.write_ids(self.next, self.owner, self.retired)
        self._replace("joined.json", [{
            "map": self.graph.map_id, "revision": self.graph.revision, "time_ns": time.time_ns(),
            "sources": [{"map": s.map_id, "station_offset": s.at.station, "keyframe_offset": s.at.keyframe, "keyframes": s.keyframes,
                         "views": s.views, "left_out": s.left_out, "edits": s.edits, "edits_cut": s.edits_cut, "splits": s.splits}
                        for s in sources],
            "stations_without_records": unknown_stations(self.graph, self.posed)}])
        self._replace("poses.jsonl", self.poses + own)

    def _replace(self, name: str, rows: list[dict]) -> None:
        tmp = self.hist.dir / (name + ".tmp")
        tmp.write_text("".join(json.dumps(r, separators=(",", ":")) + "\n" for r in rows), encoding="utf-8")
        os.replace(tmp, self.hist.dir / name)


def carry(root: Path, graph: pb.MapStations, sources: list[Source]) -> list[int]:
    """Write what is kept of `sources` into the joined map's directory; returns the joined map's stations that nothing is
    known of. Each source says what was carried of it (`Source.keyframes` ...). Raises OSError when it cannot be written."""
    c = _Carry(root, graph)
    chosen = []
    for s in sources:
        had = len(c.rows)
        c.add(s)
        if len(c.rows) > had or s.edits or s.splits:           # (a map that is all in a join carried before it adds nothing)
            chosen.append(s)
    if chosen:
        c.write(chosen)
    sources[:] = chosen
    return unknown_stations(graph, c.posed)
