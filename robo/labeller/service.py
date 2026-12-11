"""The labeller: keyframes in, labelled objects on the map out (docs/labeller.md).

    python -m robo.labeller [--host URL] [--model NAME] [--robot ID]

Follows `<ns>/robot/<id>/map/keyframe` (and `map/tiles`, for the occupancy it checks distances against), and for
each keyframe: fetches the JPEG at `image_url`, asks the local vision model for the objects with boxes, places
each box on the map (placement.py), merges the sightings into objects with stable ids (merge.py) and publishes
the whole list on `<ns>/robot/<id>/map/objects`, on change and every 30 s. It never publishes a command.

One request is in flight at a time. Keyframes that arrive meanwhile wait, at most `queue_max` of them; beyond that
the oldest unlabelled one is dropped and counted (labelling is never urgent). A failure of the model or its
endpoint is not a crash: the keyframe is tried again after 2, 4, 8 ... 60 s, the status says `failing` with the
error, and a `session/note` from `labeller` says so on the bus when it starts and when it ends. A keyframe whose
JPEG cannot be fetched is dropped after three tries; one older than `max_age_s` is dropped rather than labelled.
"""
from __future__ import annotations

import collections
import json
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import slam
from robo.labeller import appearance, history, merge, ollama, placement, reply

NOTE_AUTHOR = "labeller"
STATUS_LOG_S = 60.0
LOS_CLEARANCE_M = placement.LOS_CLEARANCE_M


@dataclass
class Settings:
    host: str = ollama.DEFAULT_HOST
    model: str = ollama.DEFAULT_MODEL
    num_ctx: int | None = ollama.DEFAULT_NUM_CTX
    keep_alive: str = "2m"          # how long Ollama keeps the model on the GPU after the last frame
    queue_max: int = 8
    max_objects: int = reply.MAX_OBJECTS
    max_age_s: float = 900.0
    snapshot_period_s: float = slam.SNAPSHOT_PERIOD_S
    backoff_min_s: float = 2.0
    backoff_max_s: float = 60.0
    image_tries: int = 3
    fetch_timeout_s: float = 10.0
    request_timeout_s: float = 180.0
    robots: frozenset[str] | None = None     # None: every robot that publishes keyframes
    unload_on_stop: bool = True
    appearance: bool = True              # keep crops and compare them; False: position and names only (the old rule)
    pair_check_per_min: int = 0          # yes/no questions to the model about undecided pairs, at most; 0 = off
    consolidate_period_s: float = 60.0   # how often the objects already there are merged by the same rule
    state_dir: Path | None = None        # where each map's sightings and model replies are kept (history.py); None: not kept


class PairChecker:
    """The optional question to the model, with a budget: at most `per_min` answers asked in any 60 s. Asked from the
    worker thread, so it never runs beside a keyframe's own request; returns None when over budget or on a failure."""

    def __init__(self, model: ollama.Ollama, per_min: int) -> None:
        self.model, self.per_min = model, per_min
        self._times: collections.deque[float] = collections.deque()
        self.asked = 0

    def __call__(self, a: appearance.View, b: appearance.View) -> bool | None:
        now = time.monotonic()
        while self._times and now - self._times[0] > 60.0:
            self._times.popleft()
        if len(self._times) >= self.per_min:
            return None
        self._times.append(now)
        self.asked += 1
        try:
            return self.model.same_object(a.crop_jpeg, b.crop_jpeg, timeout_s=30.0)
        except ollama.ModelError:
            return None


class _Robot:
    def __init__(self, pair_check=None) -> None:
        self.store = merge.Store(pair_check=pair_check)
        self.mirror = slam.MapMirror()
        self.occ_rev: tuple[str, int] | None = None
        self.occ: placement.OccupancyView | None = None
        self.revision = 0
        self.history: history.History | None = None

    def occupancy(self) -> placement.OccupancyView | None:
        """The occupancy as placement wants it, rebuilt only when the mirror's revision changed."""
        key = (self.mirror.map_id, self.mirror.revision)
        if key != self.occ_rev:
            self.occ_rev = key
            self.occ = placement.OccupancyView.from_mirror(self.mirror) if self.mirror.revision else None
        return self.occ


class Labeller:
    def __init__(self, bus: robo_bus.Bus, settings: Settings | None = None, *,
                 model: ollama.Ollama | None = None, fetch: Callable[..., bytes] | None = None) -> None:
        self.bus = bus
        self.s = settings or Settings()
        self.model = model or ollama.Ollama(self.s.host, self.s.model, num_ctx=self.s.num_ctx,
                                            keep_alive=self.s.keep_alive, timeout_s=self.s.request_timeout_s)
        self._fetch = fetch or (lambda url: ollama.fetch_image(url, self.s.fetch_timeout_s))
        self._lock = threading.Condition()
        self._queue: collections.deque[tuple[str, pb.Keyframe, float]] = collections.deque()
        self._robots: dict[str, _Robot] = {}
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._busy = False
        self._failing = False
        self._last_error = ""
        self._last_status_log = 0.0
        self._counts: dict[str, int] = collections.Counter()
        self._refused: dict[str, int] = collections.Counter()
        self._seconds: list[float] = []
        self._view_ms: list[float] = []
        self._pair_check = (PairChecker(self.model, self.s.pair_check_per_min)
                            if self.s.appearance and self.s.pair_check_per_min > 0 else None)
        self._last_consolidation = time.monotonic()

    # -- bus ---------------------------------------------------------------------------------------------
    def start(self) -> "Labeller":
        self.bus.subscribe(robo_bus.robot_key("*", "map/keyframe"), self._on_keyframe_msg, pb.Keyframe)
        self.bus.subscribe(robo_bus.robot_key("*", "map/tiles"), self._on_tiles_msg, pb.MapTiles)
        for name, target in (("labeller-worker", self._work_loop), ("labeller-snapshots", self._snapshot_loop)):
            t = threading.Thread(target=target, name=name, daemon=True)
            t.start()
            self._threads.append(t)
        if self.s.appearance:
            self.consolidate()          # a store that already has objects (none, for a service that has just started)
        self.log(f"following {robo_bus.robot_key('*', 'map/keyframe')} with {self.model.model} at {self.model.host}"
                 + ("" if self.s.appearance else " (appearance matching off)"))
        return self

    def stop(self) -> None:
        self._stop.set()
        with self._lock:
            self._lock.notify_all()
        for t in self._threads:
            t.join(timeout=5)
        if self.s.unload_on_stop:
            self.model.unload()

    def _robot_of(self, key: str) -> str | None:
        rid = robo_bus.topic_of(key)[0]
        if not rid or (self.s.robots is not None and rid not in self.s.robots):
            return None
        return rid

    def _on_keyframe_msg(self, key: str, kf: pb.Keyframe) -> None:
        rid = self._robot_of(key)
        if rid:
            self.submit(rid, kf)

    def _on_tiles_msg(self, key: str, msg: pb.MapTiles) -> None:
        rid = self._robot_of(key)
        if rid:
            with self._lock:
                self._robot(rid).mirror.apply(msg)

    def _robot(self, rid: str) -> _Robot:
        rb = self._robots.get(rid)
        if rb is None:
            rb = self._robots[rid] = _Robot(self._pair_check)
        return rb

    # -- the queue ---------------------------------------------------------------------------------------
    def submit(self, rid: str, kf: pb.Keyframe) -> None:
        """Queue a keyframe; past the bound the oldest waiting one is dropped and counted."""
        with self._lock:
            self._counts["received"] += 1
            # Where the robot was when it took this keyframe is known now, labelled or not: it is the line it drove.
            rb = self._robot(rid)
            self._store_of(rb, kf.map_id).note_pose(kf.id, kf.pose.x_m, kf.pose.y_m)
            if rb.history is not None:
                rb.history.pose(kf.id, kf.pose.x_m, kf.pose.y_m)
            self._queue.append((rid, kf, time.monotonic()))
            while len(self._queue) > self.s.queue_max:
                self._queue.popleft()
                self._counts["dropped_queue"] += 1
            self._lock.notify_all()

    def _store_of(self, rb: _Robot, map_id: str) -> merge.Store:
        """The robot's store for this map: a new map id starts a new set of objects. Call with the lock held."""
        if rb.store.map_id != map_id:
            rb.store = merge.Store(map_id, pair_check=self._pair_check)
            rb.history = None
            if self.s.state_dir is not None and map_id:
                try:
                    rb.history = history.History(self.s.state_dir, map_id)
                    n = rb.history.restore(rb.store) if self.s.appearance else 0
                    if n:
                        retired = len(rb.store.consolidate()) if self.s.appearance else 0
                        self.log(f"map {map_id}: restored {n} keyframes ({len(rb.store.tracks)} objects, "
                                 f"{retired} merged by the first pass)")
                except Exception as e:      # a damaged history must not stop the labeller: it starts the map afresh
                    self.log(f"map {map_id}: history not restored: {type(e).__name__}: {e}")
                    rb.store = merge.Store(map_id, pair_check=self._pair_check)
        return rb.store

    def idle(self) -> bool:
        with self._lock:
            return not self._queue and not self._busy

    def _work_loop(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                while not self._queue and not self._stop.is_set():
                    self._lock.wait(timeout=1.0)
                if self._stop.is_set():
                    return
                rid, kf, arrived = self._queue.popleft()
                self._busy = True
            try:
                self._handle(rid, kf, arrived)
            except Exception as e:     # a bug in one keyframe's handling must not end the service
                with self._lock:
                    self._counts["errors"] += 1
                    self._last_error = f"{type(e).__name__}: {e}"
                self.log(f"keyframe {kf.id} of {rid}: unexpected {type(e).__name__}: {e}")
            finally:
                with self._lock:
                    self._busy = False
                    self._lock.notify_all()
            self._maybe_log_status()

    def _handle(self, rid: str, kf: pb.Keyframe, arrived: float) -> None:
        """Label one keyframe, retrying what is worth retrying."""
        delay = self.s.backoff_min_s
        image_fails = 0
        while not self._stop.is_set():
            if time.monotonic() - arrived > self.s.max_age_s:
                with self._lock:
                    self._counts["dropped_stale"] += 1
                return
            try:
                self.label(rid, kf)
                self._recovered()
                return
            except ollama.ImageError as e:
                image_fails += 1
                with self._lock:
                    self._last_error = f"image: {e}"
                if image_fails >= self.s.image_tries:
                    with self._lock:
                        self._counts["dropped_image"] += 1
                    self.log(f"keyframe {kf.id} of {rid} dropped: {e}")
                    return
                self._stop.wait(min(delay, 5.0))
            except ollama.ModelError as e:
                self._failed(str(e))
                self._stop.wait(delay)
                delay = min(delay * 2, self.s.backoff_max_s)

    # -- one keyframe ------------------------------------------------------------------------------------
    def label(self, rid: str, kf: pb.Keyframe) -> list[pb.MapObject]:
        """Fetch, ask, place, merge, publish. The whole path of one keyframe; raises ImageError or ModelError."""
        if not placement.camera_valid(kf.camera) or not kf.image_url:
            with self._lock:
                self._counts["bad_keyframes"] += 1
            self.log(f"keyframe {kf.id} of {rid}: no usable camera or image_url")
            return []
        jpeg = self._fetch(kf.image_url)
        w, h = ollama.jpeg_size(jpeg)
        t0 = time.monotonic()
        answer = self.model.ask(jpeg, w, h)
        took = time.monotonic() - t0
        parsed = reply.parse_reply(answer.content, self.s.max_objects)
        cam = placement.camera_from_pb(kf.camera, w, h)
        t_ns = kf.capture_ns if kf.capture_ns and kf.capture_clock != pb.TIME_BASE_BOOT else time.time_ns()
        pixels = appearance.decode_jpeg(jpeg) if self.s.appearance else None
        with self._lock:
            rb = self._robot(rid)
            store = self._store_of(rb, kf.map_id)
            store.note_pose(kf.id, kf.pose.x_m, kf.pose.y_m)     # (a keyframe not submitted first: a replay)
            occ = rb.occupancy() if rb.mirror.map_id == kf.map_id else None
        # Placement and the crops' features are the keyframe's own work: done outside the lock.
        t_views = 0.0
        sightings = []
        local: collections.Counter = collections.Counter()
        for det in parsed.detections:
            p = placement.place_box(kf.pose, kf.pan_rad, cam, det.box, occ)
            if p is None:
                local["unplaced"] += 1
                continue
            view = None
            if pixels is not None:
                tv = time.monotonic()
                view = appearance.make_view(pixels, placement.box_pixels(det.box, cam), kf.id, p.cam_x_m,
                                            p.cam_y_m, p.bearing_rad)
                t_views += time.monotonic() - tv
                local["views_made" if view is not None else "views_too_small"] += 1
            bpx = tuple(placement.box_pixels(det.box, cam))
            vc = 0.5 * (bpx[1] + bpx[3])
            sightings.append(merge.Sighting(det.label, p.x_m, p.y_m, p.sigma_m, p.width_m, p.depth_m, p.height_m,
                                            p.bearing_rad, kf.id, t_ns,
                                            cam_x=p.cam_x_m if self.s.appearance else None,
                                            cam_y=p.cam_y_m if self.s.appearance else None,
                                            sigma_range_m=p.sigma_range_m, view=view, station=kf.station_id,
                                            box=bpx,
                                            bearing_a=placement.bearing_of(kf.pose, kf.pan_rad, cam, bpx[0], vc),
                                            bearing_b=placement.bearing_of(kf.pose, kf.pan_rad, cam, bpx[2], vc)))
            local["placed_" + p.source] += 1
        with self._lock:
            for k, n in local.items():
                self._counts[k] += n

            visible = placement.visible_fn(kf.pose, kf.pan_rad, cam, occ, answer.done_reason == "length")
            rb.store.add_keyframe(sightings, t_ns, kf.id, visible)
            if rb.history is not None and rb.history.map_id == kf.map_id:
                rb.history.record(kf, cam, sightings, t_ns, occ, answer.done_reason == "length", answer.content,
                                  self.model.model)
            self._view_ms = (self._view_ms + [t_views * 1000.0])[-200:]
            self._counts["labelled"] += 1
            self._counts["objects_seen"] += len(parsed.detections)
            if answer.done_reason == "length":
                self._counts["truncated_replies"] += 1
            if not parsed.well_formed:
                self._counts["malformed_replies"] += 1
            for why, n in parsed.refused.items():
                self._refused[why] += n
            self._seconds = (self._seconds + [took])[-50:]
            revision = rb.mirror.revision if rb.mirror.map_id == kf.map_id and rb.mirror.revision else kf.map_revision
            rb.revision = revision
            objects = rb.store.snapshot()
            changed = rb.store.take_dirty()
        if changed:
            self._publish(rid, kf.map_id, revision, objects)
        return objects

    def _publish(self, rid: str, map_id: str, revision: int, objects: list[pb.MapObject]) -> None:
        for m in slam.object_messages(map_id, revision, objects, labeller=f"{self.model.model} (robo.labeller)"):
            self.bus.publish(robo_bus.map_objects_key(rid), m)

    def _snapshot_loop(self) -> None:
        while not self._stop.wait(self.s.snapshot_period_s):
            if self.s.appearance and time.monotonic() - self._last_consolidation >= self.s.consolidate_period_s:
                self.consolidate()
            with self._lock:
                todo = [(rid, rb.store.map_id, rb.revision, rb.store.snapshot()) for rid, rb in self._robots.items()
                        if rb.store.map_id and rb.store.tracks]
            for rid, map_id, revision, objects in todo:
                self._publish(rid, map_id, revision, objects)
            self._maybe_log_status()

    def consolidate(self) -> int:
        """Merge the objects already held that now match by the rule for sightings (merge.Store.consolidate); the
        older id survives. Returns how many objects were retired. Held for as long as the pass takes (milliseconds)."""
        retired = 0
        with self._lock:
            self._last_consolidation = time.monotonic()
            for rid, rb in self._robots.items():
                retired += len(rb.store.consolidate())
            todo = [(rid, rb.store.map_id, rb.revision, rb.store.snapshot()) for rid, rb in self._robots.items()
                    if rb.store.map_id and rb.store.tracks and rb.store.take_dirty()]
        for rid, map_id, revision, objects in todo:
            self._publish(rid, map_id, revision, objects)
        if retired:
            self.log(f"consolidated: {retired} objects merged into older ids")
        return retired

    # -- status ------------------------------------------------------------------------------------------
    def _failed(self, error: str) -> None:
        with self._lock:
            self._counts["model_failures"] += 1
            first = not self._failing
            self._failing, self._last_error = True, error
        if first:
            self.log(f"model failing: {error}")
            self._note(f"model or endpoint failing, retrying with backoff: {error}")

    def _recovered(self) -> None:
        with self._lock:
            was, self._failing = self._failing, False
        if was:
            self.log("model answering again")
            self._note("model answering again")

    def _note(self, text: str) -> None:
        try:
            self.bus.publish(robo_bus.session_key("note"), pb.Note(author=NOTE_AUTHOR, text=text[:400]))
        except Exception as e:
            self.log(f"note not published: {e}")

    def status(self) -> dict[str, Any]:
        with self._lock:
            stores = [rb.store for rb in self._robots.values()]
            secs = sorted(self._seconds)
            stats: collections.Counter = collections.Counter()
            paths: collections.Counter = collections.Counter()
            cons_paths: collections.Counter = collections.Counter()
            mem: collections.Counter = collections.Counter()
            merge_ms: list[float] = []
            for s in stores:
                stats.update(s.stats)
                paths.update(s.paths)
                cons_paths.update(s.cons_paths)
                mem.update(s.memory())
                merge_ms += s.merge_ms

            def med(xs: list[float]) -> float | None:
                return round(sorted(xs)[len(xs) // 2], 2) if xs else None
            return {**self._status_base(stores, secs), **{
                k: stats.get(k, 0) for k in ("merged_by_appearance", "merged_by_ray", "merged_by_model",
                                             "merged_by_position", "tracks_consolidated", "triangulated",
                                             "kept_apart_by_appearance", "consolidation_passes",
                                             "consolidation_kept_apart_by_appearance", "clutter_joined",
                                             "clutter_capped", "snapped_off_path", "rejected_on_driven_path",
                                             "suppressed_on_driven_path", "restored_off_driven_path")},
                "appearance_paths": dict(paths), "consolidation_paths": dict(cons_paths),
                "pair_checks_asked": self._pair_check.asked if self._pair_check else 0,
                "retired_ids": sum(len(s.retired) for s in stores), **dict(mem),
                "view_ms_median": med(self._view_ms), "merge_ms_median": med(merge_ms)}

    def _status_base(self, stores, secs) -> dict[str, Any]:
        return {"state": "failing" if self._failing else ("working" if self._busy else "idle"),
                "model": self.model.model, "host": self.model.host, "num_ctx": self.model.num_ctx,
                "queued": len(self._queue), "last_error": self._last_error,
                "counts": dict(self._counts), "refused": dict(self._refused),
                "seconds_median": secs[len(secs) // 2] if secs else None,
                "objects": sum(len(s.snapshot()) for s in stores),
                "objects_established": sum(1 for s in stores for o in s.snapshot()
                                           if o.confidence >= merge.ESTABLISHED_MIN_CONF),
                "names_reconciled": sum(s.reconciled for s in stores),
                "names_exact": sum(s.exact for s in stores)}

    def _maybe_log_status(self) -> None:
        now = time.monotonic()
        if now - self._last_status_log >= STATUS_LOG_S:
            self._last_status_log = now
            self.log("status " + json.dumps(self.status(), sort_keys=True))

    @staticmethod
    def log(text: str) -> None:
        print(f"labeller: {text}", file=sys.stderr, flush=True)
