"""The keyframe follower: every keyframe the bus announces gets its JPEG fetched from the rover, once, into the store.

Follows `<ns>/robot/*/map/keyframe`. The rover serves a keyframe's picture when it announces it, so that is the
moment to fetch it (a few tries, 1, 2, 4 s apart, then the keyframe is given up and counted). A keyframe already
held, in the store or in a pulled map, is not fetched again. The address must be the rover's own shape,
`http(s)://host[:port]/keyframes/<digits>.jpg`, and a redirect is not followed: the address comes off the bus.
"""
from __future__ import annotations

import collections
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Callable

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo.keyframes.store import MAX_JPEG_BYTES, Store, is_jpeg, log, valid_names

QUEUE_MAX = 2000
RETRY_DELAYS_S = (1.0, 2.0, 4.0)
FETCH_TIMEOUT_S = 5.0
WORKERS = 2


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


_OPENER = urllib.request.build_opener(_NoRedirect)


class FetchError(Exception):
    pass


def check_url(url: str) -> None:
    u = urllib.parse.urlsplit(url)
    parts = u.path.split("/")
    if (u.scheme not in ("http", "https") or not u.hostname or len(parts) != 3 or parts[0] != "" or
            parts[1] != "keyframes" or not parts[2].endswith(".jpg") or not parts[2][:-4].isascii() or
            not parts[2][:-4].isdigit()):
        raise FetchError(f"{url!r} is not a rover keyframe address")


def fetch_jpeg(url: str, timeout_s: float = FETCH_TIMEOUT_S) -> bytes:
    check_url(url)
    try:
        with _OPENER.open(url, timeout=timeout_s) as r:
            data = r.read(MAX_JPEG_BYTES + 1)
    except (urllib.error.URLError, OSError, ValueError) as e:
        raise FetchError(f"{url}: {e}") from e
    if len(data) > MAX_JPEG_BYTES:
        raise FetchError(f"{url}: more than {MAX_JPEG_BYTES} bytes")
    if not is_jpeg(data):
        raise FetchError(f"{url}: not a whole JPEG")
    return data


class Follower:
    def __init__(self, bus, store: Store, robots: frozenset[str] | None = None,
                 fetch: Callable[[str], bytes] = fetch_jpeg, delays_s: tuple[float, ...] = RETRY_DELAYS_S) -> None:
        self.bus, self.store, self.robots, self._fetch, self.delays_s = bus, store, robots, fetch, delays_s
        self._cv = threading.Condition()
        self._queue: collections.deque[tuple[str, str, int, str]] = collections.deque()
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self.counts: collections.Counter = collections.Counter()

    def start(self) -> "Follower":
        self.bus.subscribe(robo_bus.robot_key("*", "map/keyframe"), self._on_msg, pb.Keyframe)
        for i in range(WORKERS):
            t = threading.Thread(target=self._work, name=f"keyframes-fetch-{i}", daemon=True)
            t.start()
            self._threads.append(t)
        log(f"following {robo_bus.robot_key('*', 'map/keyframe')}")
        return self

    def stop(self) -> None:
        self._stop.set()
        with self._cv:
            self._cv.notify_all()
        for t in self._threads:
            t.join(timeout=5)

    def health(self) -> dict:
        with self._cv:
            waiting = len(self._queue)
        return {"waiting": waiting, **self.counts}

    def _on_msg(self, key: str, kf: pb.Keyframe) -> None:
        rid = robo_bus.topic_of(key)[0]
        if rid and (self.robots is None or rid in self.robots):
            self.submit(rid, kf)

    def submit(self, rid: str, kf: pb.Keyframe) -> None:
        if not kf.image_url or not kf.map_id or not valid_names(rid, kf.map_id, kf.id):
            self.counts["refused"] += 1
            log(f"keyframe {kf.id} of map {kf.map_id!r} ({rid!r}): not a usable name or no image_url, skipped")
            return
        if self.store.has(rid, kf.map_id, kf.id):
            self.counts["already_held"] += 1
            return
        with self._cv:
            if len(self._queue) >= QUEUE_MAX:
                self._queue.popleft()
                self.counts["queue_overflow"] += 1
            self._queue.append((rid, kf.map_id, kf.id, kf.image_url))
            self._cv.notify()

    def _work(self) -> None:
        while not self._stop.is_set():
            with self._cv:
                while not self._queue and not self._stop.is_set():
                    self._cv.wait(1.0)
                if self._stop.is_set():
                    return
                item = self._queue.popleft()
            try:
                self.handle(*item)
            except Exception as e:           # one keyframe's trouble never ends the service
                self.counts["errors"] += 1
                log(f"keyframe {item[2]} of {item[1]}: unexpected {type(e).__name__}: {e}")

    def handle(self, rid: str, map_id: str, kid: int, url: str) -> bool:
        err = ""
        for attempt in range(len(self.delays_s) + 1):
            try:
                data = self._fetch(url)
                if self.store.put(rid, map_id, kid, data):
                    self.counts["stored"] += 1
                else:
                    self.counts["already_held"] += 1
                return True
            except FetchError as e:
                err = str(e)
            if attempt < len(self.delays_s) and self._stop.wait(self.delays_s[attempt]):
                return False
        self.counts["gave_up"] += 1
        log(f"keyframe {kid} of {map_id}: not fetched after {len(self.delays_s) + 1} tries ({err})")
        return False
