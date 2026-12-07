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
import math
import sys
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import slam
from robo.labeller import merge, ollama, placement, reply

NOTE_AUTHOR = "labeller"
STATUS_LOG_S = 60.0
LOS_CLEARANCE_M = 0.35      # an occupied cell this much nearer than an object hides it from the keyframe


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


class _Robot:
    def __init__(self) -> None:
        self.store = merge.Store()
        self.mirror = slam.MapMirror()
        self.occ_rev: tuple[str, int] | None = None
        self.occ: placement.OccupancyView | None = None
        self.revision = 0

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

    # -- bus ---------------------------------------------------------------------------------------------
    def start(self) -> "Labeller":
        self.bus.subscribe(robo_bus.robot_key("*", "map/keyframe"), self._on_keyframe_msg, pb.Keyframe)
        self.bus.subscribe(robo_bus.robot_key("*", "map/tiles"), self._on_tiles_msg, pb.MapTiles)
        for name, target in (("labeller-worker", self._work_loop), ("labeller-snapshots", self._snapshot_loop)):
            t = threading.Thread(target=target, name=name, daemon=True)
            t.start()
            self._threads.append(t)
        self.log(f"following {robo_bus.robot_key('*', 'map/keyframe')} with {self.model.model} at {self.model.host}")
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
            rb = self._robots[rid] = _Robot()
        return rb

    # -- the queue ---------------------------------------------------------------------------------------
    def submit(self, rid: str, kf: pb.Keyframe) -> None:
        """Queue a keyframe; past the bound the oldest waiting one is dropped and counted."""
        with self._lock:
            self._counts["received"] += 1
            self._queue.append((rid, kf, time.monotonic()))
            while len(self._queue) > self.s.queue_max:
                self._queue.popleft()
                self._counts["dropped_queue"] += 1
            self._lock.notify_all()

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
        with self._lock:
            rb = self._robot(rid)
            if rb.store.map_id != kf.map_id:
                rb.store = merge.Store(kf.map_id)
            occ = rb.occupancy() if rb.mirror.map_id == kf.map_id else None
            sightings = []
            for det in parsed.detections:
                p = placement.place_box(kf.pose, kf.pan_rad, cam, det.box, occ)
                if p is None:
                    self._counts["unplaced"] += 1
                    continue
                sightings.append(merge.Sighting(det.label, p.x_m, p.y_m, p.sigma_m, p.width_m, p.depth_m, p.height_m,
                                                p.bearing_rad, kf.id, t_ns))
                self._counts["placed_" + p.source] += 1

            def visible(t: merge.Track) -> bool:
                """The keyframe should have shown this object, and the model's list was complete."""
                if answer.done_reason == "length" or not placement.in_view(kf.pose, kf.pan_rad, cam, t.x_m, t.y_m):
                    return False
                if occ is None:
                    return True
                cx, cy = placement.camera_position(kf.pose, cam)
                r = math.hypot(t.x_m - cx, t.y_m - cy)
                phi = math.atan2(t.y_m - cy, t.x_m - cx)
                return occ.first_hit(cx, cy, phi, placement.MIN_RAY_M, r - LOS_CLEARANCE_M - t.depth_m / 2) is None

            rb.store.add_keyframe(sightings, t_ns, kf.id, visible)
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
            with self._lock:
                todo = [(rid, rb.store.map_id, rb.revision, rb.store.snapshot()) for rid, rb in self._robots.items()
                        if rb.store.map_id and rb.store.tracks]
            for rid, map_id, revision, objects in todo:
                self._publish(rid, map_id, revision, objects)
            self._maybe_log_status()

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
            return {"state": "failing" if self._failing else ("working" if self._busy else "idle"),
                    "model": self.model.model, "host": self.model.host, "num_ctx": self.model.num_ctx,
                    "queued": len(self._queue), "last_error": self._last_error,
                    "counts": dict(self._counts), "refused": dict(self._refused),
                    "seconds_median": secs[len(secs) // 2] if secs else None,
                    "objects": sum(len(s.snapshot()) for s in stores),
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
