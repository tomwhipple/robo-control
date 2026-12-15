"""The service: bus in, `Archiver` out. Zenoh's callbacks only queue; one worker thread feeds the archiver and ticks it."""
from __future__ import annotations

import collections
import threading
import time

from robo import bus as robo_bus
from robo.maps.archiver import Archiver
from robo.maps.store import log

QUEUE_MAX = 20000
POSE_MIN_GAP_S = 0.5
TICK_S = 1.0
TOPICS = ("map/tiles", "map/stations", "map/objects", "map/object_edits", "map/trail", "map/status", "pose", "info", "map/director",
          "map/keyframe")


class Follower:
    def __init__(self, bus, archiver: Archiver) -> None:
        self.bus, self.archiver = bus, archiver
        self._cv = threading.Condition()
        self._q: collections.deque = collections.deque()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_pose: dict[str, float] = {}
        self.dropped = 0

    def start(self) -> "Follower":
        for t in TOPICS:
            self.bus.subscribe(robo_bus.robot_key("*", t), self._on_msg)
        self.bus.subscribe(robo_bus.session_key("state"), self._on_msg)
        self._thread = threading.Thread(target=self._work, name="maps-archive", daemon=True)
        self._thread.start()
        log(f"following {robo_bus.namespace()}/robot/*/{{{','.join(TOPICS)}}} and session/state")
        return self

    def _on_msg(self, key: str, msg: object) -> None:
        now = time.time()
        if key.endswith("/pose"):
            if now - self._last_pose.get(key, 0.0) < POSE_MIN_GAP_S:
                return
            self._last_pose[key] = now
        with self._cv:
            if len(self._q) >= QUEUE_MAX:
                self._q.popleft()
                self.dropped += 1
            self._q.append((key, msg, time.time_ns()))
            self._cv.notify()

    def _work(self) -> None:
        while True:
            with self._cv:
                if not self._q and not self._stop.is_set():
                    self._cv.wait(TICK_S)
                items = list(self._q)
                self._q.clear()
                stopping = self._stop.is_set()
            for key, msg, t in items:
                self.archiver.feed(key, msg, t)
            self.archiver.tick(time.time_ns())
            if stopping and not items:
                return

    def stop(self) -> None:
        """Let the worker drain what is queued, then archive what is held (shutdown snapshots)."""
        self._stop.set()
        with self._cv:
            self._cv.notify_all()
        if self._thread:
            self._thread.join(timeout=15)
        self.archiver.finish()

    def health(self) -> dict:
        with self._cv:
            waiting = len(self._q)
        return {"waiting": waiting, "dropped": self.dropped, **self.archiver.health()}
