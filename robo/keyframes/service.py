"""The keyframe follower: every keyframe the bus announces gets its JPEG fetched from the rover, once, into the store.

Follows `<ns>/robot/*/map/keyframe`. The rover serves a keyframe's picture from the moment it announces it, from its map
store, so that is the moment to fetch it. A fetch that fails is tried again over the rover's ring of 180 s
(docs/recording.md, "Saved maps": 1, 2, 4, 8, 15 s apart, then every 30 s, eleven tries in all), so a Wi-Fi gap shorter
than the ring costs no picture; after that the keyframe is given up and counted. A keyframe waiting for its next try
holds no worker: the waits are a timetable, not sleeps. A keyframe already held, in the store or in a pulled map, or
already waiting, is not fetched again. The address must be the rover's own shape,
`http(s)://host[:port]/keyframes/<digits>.jpg`, and a redirect is not followed: the address comes off the bus.
"""
from __future__ import annotations

import collections
import heapq
import itertools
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
RETRY_DELAYS_S = (1.0, 2.0, 4.0, 8.0, 15.0, 30.0, 30.0, 30.0, 30.0, 30.0)     # 180 s in all: the rover's ring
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
                 fetch: Callable[[str], bytes] = fetch_jpeg, delays_s: tuple[float, ...] = RETRY_DELAYS_S,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.bus, self.store, self.robots, self._fetch, self.delays_s = bus, store, robots, fetch, delays_s
        self.clock = clock
        self._cv = threading.Condition()
        self._queue: collections.deque[tuple[str, str, int, str, int]] = collections.deque()   # ready: (..., tries made)
        self._later: list[tuple[float, int, tuple[str, str, int, str, int]]] = []           # (due, n, item): a heap
        self._n = itertools.count()
        self._held: set[tuple[str, str, int]] = set()      # waiting (ready, being fetched or for a retry)
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self.counts: collections.Counter = collections.Counter()

    def start(self) -> "Follower":
        self.bus.subscribe(robo_bus.robot_key("*", "map/keyframe"), self._on_msg, pb.Keyframe)
        for i in range(WORKERS):
            t = threading.Thread(target=self._work, name=f"keyframes-fetch-{i}", daemon=True)
            t.start()
            self._threads.append(t)
        log(f"following {robo_bus.robot_key('*', 'map/keyframe')}; a failed fetch is tried again over "
            f"{sum(self.delays_s):.0f} s")
        return self

    def stop(self) -> None:
        self._stop.set()
        with self._cv:
            self._cv.notify_all()
        for t in self._threads:
            t.join(timeout=5)

    def health(self) -> dict:
        with self._cv:
            waiting, retrying = len(self._queue), len(self._later)
        return {"waiting": waiting, "retrying": retrying, **self.counts}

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
            if (rid, kf.map_id, kf.id) in self._held:
                self.counts["already_waiting"] += 1
                return
            if len(self._queue) + len(self._later) >= QUEUE_MAX:
                self._drop_oldest()
            self._held.add((rid, kf.map_id, kf.id))
            self._queue.append((rid, kf.map_id, kf.id, kf.image_url, 0))
            self._cv.notify()

    def _drop_oldest(self) -> None:
        """Called with the lock held: make room by dropping the oldest ready keyframe, else the one retried last."""
        if self._queue:
            item = self._queue.popleft()
        else:
            j = max(range(len(self._later)), key=lambda i: self._later[i][0])
            item = self._later.pop(j)[2]
            heapq.heapify(self._later)
        self._held.discard(item[:3])
        self.counts["queue_overflow"] += 1

    def _next(self) -> tuple[str, str, int, str, int] | None:
        """The next keyframe to try (waiting for one, or for a retry to fall due); None once stopped."""
        with self._cv:
            while not self._stop.is_set():
                now = self.clock()
                while self._later and self._later[0][0] <= now:
                    self._queue.append(heapq.heappop(self._later)[2])
                if self._queue:
                    return self._queue.popleft()
                wait = min(1.0, self._later[0][0] - now) if self._later else 1.0
                self._cv.wait(max(0.01, wait))
            return None

    def _work(self) -> None:
        while True:
            item = self._next()
            if item is None:
                return
            try:
                self.try_once(item)
            except Exception as e:           # one keyframe's trouble never ends the service
                self.counts["errors"] += 1
                with self._cv:
                    self._held.discard(item[:3])
                log(f"keyframe {item[2]} of {item[1]}: unexpected {type(e).__name__}: {e}")

    def try_once(self, item: tuple[str, str, int, str, int]) -> bool | None:
        """One try at a keyframe: True stored (or already held), None put back for a later try, False given up."""
        rid, map_id, kid, url, tries = item
        try:
            data = self._fetch(url)
        except FetchError as e:
            tries += 1
            with self._cv:
                if tries <= len(self.delays_s) and not self._stop.is_set():
                    heapq.heappush(self._later, (self.clock() + self.delays_s[tries - 1], next(self._n),
                                                 (rid, map_id, kid, url, tries)))
                    self.counts["retries"] += 1
                    self._cv.notify()
                    return None
                self._held.discard((rid, map_id, kid))
            self.counts["gave_up"] += 1
            log(f"keyframe {kid} of {map_id}: not fetched after {tries} tries over {sum(self.delays_s[:tries - 1]):.0f} s ({e})")
            return False
        try:
            stored = self.store.put(rid, map_id, kid, data)
        finally:
            with self._cv:
                self._held.discard((rid, map_id, kid))
        self.counts["stored" if stored else "already_held"] += 1
        return True

    def handle(self, rid: str, map_id: str, kid: int, url: str) -> bool:
        """Every try at one keyframe, waiting out the delays here (for a caller with one keyframe; the service's workers
        use `try_once` and the timetable instead)."""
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
