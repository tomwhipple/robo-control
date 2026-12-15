"""The keyframe follower: every keyframe the bus announces gets its JPEG fetched from the rover, once, into the store.

Follows `<ns>/robot/*/map/keyframe`. The rover serves a keyframe's picture from the moment it announces it, from its map
store, so that is the moment to fetch it. A fetch that fails is tried again over the rover's ring of 180 s
(docs/recording.md, "Saved maps": 1, 2, 4, 8, 15 s apart, then every 30 s, eleven tries in all), so a Wi-Fi gap shorter
than the ring costs no picture; after that the keyframe is given up and counted. A keyframe waiting for its next try
holds no worker: the waits are a timetable, not sleeps. A keyframe already held, in the store or in a pulled map, or
already waiting, is not fetched again. The address must be the rover's own shape,
`http(s)://host[:port]/keyframes/<digits>.jpg`, and a redirect is not followed: the address comes off the bus.

The rover serves the pictures of the map it is on only (`/keyframes/<id>.jpg` names no map, and the ids of another map
are the same numbers), so the follower also follows `<ns>/robot/*/map/status` and never fetches a keyframe while the
robot's newest status (or announcement) names another map: that picture would be another map's.

**Catch-up** (robo-control#137). A keyframe whose announcement the follower did not hear (lost in a gap and caught up by
the logger, or the follower was not running) is in the map archive (`robo.maps`, which merges each session the logger
records). Every CATCHUP_S the follower asks the archive (`GET /maps/<robot>/<map_id>/keyframes.json`) for the maps it
has heard the robot on, and fetches each keyframe the archive has and the store lacks while the robot's status, no older
than FRESH_S, names that map. For a map the robot has left, the missing pictures wait until it is on that map again
(or the map is pulled with `pull-maps`), and the health and the log say so. A keyframe the rover answers 404 for twice,
while on its map, is gone for good: logged, counted and not asked for again.
"""
from __future__ import annotations

import collections
import heapq
import itertools
import json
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
DEFAULT_ARCHIVE_URL = "http://127.0.0.1:7454"    # the map archive (robo.maps serve) on this machine
CATCHUP_S = 20.0           # how often the archive is compared with the store
FRESH_S = 10.0             # a catch-up fetch needs a status naming the map no older than this (the rover sends one a second)
AWAY_RECHECK_S = 300.0     # a map the robot is not on is compared this often (to report what it lacks)
RECENT_S = 24 * 3600.0     # the maps the robot was heard on this recently are compared
RECENT_MAX = 8             # at most this many maps per robot
REASK_S = 300.0            # a keyframe given up after its tries is asked for again by the catch-up this much later
ARCHIVE_TIMEOUT_S = 10.0
ARCHIVE_MAX_BYTES = 64 << 20


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


_OPENER = urllib.request.build_opener(_NoRedirect)


class FetchError(Exception):
    pass


class NotThere(FetchError):
    """The rover answered: it has no such picture (404)."""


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
    except urllib.error.HTTPError as e:
        raise (NotThere if e.code == 404 else FetchError)(f"{url}: {e}") from e
    except (urllib.error.URLError, OSError, ValueError) as e:
        raise FetchError(f"{url}: {e}") from e
    if len(data) > MAX_JPEG_BYTES:
        raise FetchError(f"{url}: more than {MAX_JPEG_BYTES} bytes")
    if not is_jpeg(data):
        raise FetchError(f"{url}: not a whole JPEG")
    return data


def archive_keyframes(base: str, robot: str, map_id: str, timeout_s: float = ARCHIVE_TIMEOUT_S) -> list[dict] | None:
    """The map archive's keyframe lines of a map (`{"id", "t_ns", "keyframe": {...}}`), or None when it does not keep the
    map. Raises FetchError when the archive cannot be asked."""
    if not valid_names(robot, map_id):
        return None
    url = f"{base.rstrip('/')}/maps/{robot}/{map_id}/keyframes.json"
    try:
        with _OPENER.open(url, timeout=timeout_s) as r:
            data = r.read(ARCHIVE_MAX_BYTES + 1)
    except urllib.error.HTTPError as e:
        if e.code == 404:
            return None
        raise FetchError(f"{url}: {e}") from e
    except (urllib.error.URLError, OSError, ValueError) as e:
        raise FetchError(f"{url}: {e}") from e
    if len(data) > ARCHIVE_MAX_BYTES:
        raise FetchError(f"{url}: more than {ARCHIVE_MAX_BYTES} bytes")
    try:
        lines = json.loads(data)["keyframes"]
    except (ValueError, KeyError, TypeError) as e:
        raise FetchError(f"{url}: not the archive's answer ({e})") from e
    return [x for x in lines if isinstance(x, dict) and isinstance(x.get("keyframe"), dict)]


def line_keyframe(line: dict) -> pb.Keyframe | None:
    """What the follower needs of an archive line (the archive keeps the message in protobuf's JSON mapping)."""
    k = line["keyframe"]
    try:
        return pb.Keyframe(map_id=str(k.get("map_id", "")), id=int(line["id"]), image_url=str(k.get("image_url", "")))
    except (ValueError, TypeError, KeyError):
        return None


class Follower:
    def __init__(self, bus, store: Store, robots: frozenset[str] | None = None,
                 fetch: Callable[[str], bytes] = fetch_jpeg, delays_s: tuple[float, ...] = RETRY_DELAYS_S,
                 clock: Callable[[], float] = time.monotonic, archive_url: str | None = None,
                 archive: Callable[[str, str], list[dict] | None] | None = None, catchup_s: float = CATCHUP_S) -> None:
        self.bus, self.store, self.robots, self._fetch, self.delays_s = bus, store, robots, fetch, delays_s
        self.clock = clock
        self.archive_url = archive_url or None
        self._archive = archive or (
            (lambda rid, map_id: archive_keyframes(self.archive_url, rid, map_id)) if self.archive_url else None)
        self.catchup_s = catchup_s
        self._cv = threading.Condition()
        self._queue: collections.deque[tuple[str, str, int, str, int]] = collections.deque()   # ready: (..., tries made)
        self._later: list[tuple[float, int, tuple[str, str, int, str, int]]] = []           # (due, n, item): a heap
        self._n = itertools.count()
        self._held: set[tuple[str, str, int]] = set()      # waiting (ready, being fetched or for a retry)
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self.counts: collections.Counter = collections.Counter()
        # where each robot is: (map_id, when heard) from its newest status or announcement; the maps heard recently
        self._where: dict[str, tuple[str, float]] = {}
        self._recent: dict[str, dict[str, float]] = {}
        self._gone: dict[tuple[str, str], set[int]] = {}         # the rover answered 404 on that map: gone for good
        self._report: dict[tuple[str, str], dict] = {}          # the last catch-up's account of each map
        self._checked: dict[tuple[str, str], float] = {}
        self._away_logged: set[tuple[str, str, str]] = set()
        self._gave_up_at: dict[tuple[str, str, int], float] = {}   # given up after its tries: asked again REASK_S later
        self._archive_down = False

    def start(self) -> "Follower":
        self.bus.subscribe(robo_bus.robot_key("*", "map/keyframe"), self._on_msg, pb.Keyframe)
        self.bus.subscribe(robo_bus.robot_key("*", "map/status"), self._on_status, pb.MapStatus)
        for i in range(WORKERS):
            t = threading.Thread(target=self._work, name=f"keyframes-fetch-{i}", daemon=True)
            t.start()
            self._threads.append(t)
        if self._archive is not None:
            t = threading.Thread(target=self._catch_up_loop, name="keyframes-catchup", daemon=True)
            t.start()
            self._threads.append(t)
        log(f"following {robo_bus.robot_key('*', 'map/keyframe')} and map/status; a failed fetch is tried again over "
            f"{sum(self.delays_s):.0f} s; " + (f"the pictures of keyframes the map archive ({self.archive_url}) has and "
                                               f"this store lacks are fetched every {self.catchup_s:g} s"
                                               if self._archive else "no catch-up from the map archive"))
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
            where = {rid: m for rid, (m, _) in self._where.items()}
            report = {f"{rid}/{m}": dict(v) for (rid, m), v in self._report.items()}
        return {"waiting": waiting, "retrying": retrying, **self.counts,
                "catchup": {"archive": self.archive_url, "on_map": where, "maps": report}}

    def _on_msg(self, key: str, kf: pb.Keyframe) -> None:
        rid = robo_bus.topic_of(key)[0]
        if rid and (self.robots is None or rid in self.robots):
            if kf.map_id and valid_names(rid, kf.map_id):
                self.note_map(rid, kf.map_id)          # an announcement says which map the robot is on
            self.submit(rid, kf)

    def _on_status(self, key: str, st: pb.MapStatus) -> None:
        rid = robo_bus.topic_of(key)[0]
        if rid and (self.robots is None or rid in self.robots) and st.map_id and valid_names(rid, st.map_id):
            self.note_map(rid, st.map_id)

    # -- which map the robot is on -----------------------------------------------------------------------------------
    def note_map(self, rid: str, map_id: str) -> None:
        now = self.clock()
        with self._cv:
            old = self._where.get(rid)
            self._where[rid] = (map_id, now)
            recent = self._recent.setdefault(rid, {})
            recent[map_id] = now
            if len(recent) > RECENT_MAX:
                del recent[min(recent, key=recent.get)]
        if old is not None and old[0] != map_id:
            self.counts["map_changes"] += 1
            left = self._report.get((rid, old[0]), {})
            log(f"{rid} is on map {map_id} now (was {old[0]})" +
                (f"; {left['missing']} pictures of {old[0]} are not here: they can be fetched only while {rid} is on "
                 f"{old[0]} again (or from a pull-maps copy)" if left.get("missing") else ""))

    def on_map(self, rid: str) -> str | None:
        """The map the robot's newest status or announcement named (None: nothing heard of it)."""
        w = self._where.get(rid)
        return w[0] if w else None

    def fresh_on(self, rid: str, map_id: str) -> bool:
        w = self._where.get(rid)
        return w is not None and w[0] == map_id and self.clock() - w[1] <= FRESH_S

    # -- catch-up from the map archive ------------------------------------------------------------------------------
    def _catch_up_loop(self) -> None:
        while not self._stop.wait(self.catchup_s):
            try:
                self.catch_up()
            except Exception as e:             # the catch-up's trouble never ends the service
                self.counts["errors"] += 1
                log(f"catch-up: unexpected {type(e).__name__}: {e}")

    def catch_up(self) -> dict:
        """One comparison of the archive with the store, for the maps the robot was heard on: the keyframes missing here
        are fetched while the robot is on their map, and each map's account is kept for the health and logged when it
        changes. Returns the accounts."""
        if self._archive is None:
            return {}
        now = self.clock()
        with self._cv:
            maps = [(rid, m, t) for rid, ms in self._recent.items() for m, t in ms.items()]
        self.counts["catchup_passes"] += 1
        out = {}
        for rid, map_id, heard in maps:
            if now - heard > RECENT_S:
                with self._cv:
                    self._recent.get(rid, {}).pop(map_id, None)
                    self._report.pop((rid, map_id), None)
                continue
            here = self.fresh_on(rid, map_id)
            if not here and now - self._checked.get((rid, map_id), -1e18) < AWAY_RECHECK_S:
                continue
            self._checked[(rid, map_id)] = now
            try:
                lines = self._archive(rid, map_id)
            except FetchError as e:
                self.counts["archive_errors"] += 1
                if not self._archive_down:           # said once, not every pass
                    log(f"catch-up: the map archive did not answer ({e}); no catch-up until it does")
                self._archive_down = True
                self._checked.pop((rid, map_id), None)
                continue
            if self._archive_down:
                log("catch-up: the map archive answers again")
            self._archive_down = False
            out[(rid, map_id)] = self._account(rid, map_id, lines or [], here)
        return out

    def _account(self, rid: str, map_id: str, lines: list[dict], here: bool) -> dict:
        held = set(self.store.ids(rid, map_id) or [])
        with self._cv:
            gone = set(self._gone.get((rid, map_id), ()))
        ids = {int(x["id"]) for x in lines}
        missing = [x for x in lines if int(x["id"]) not in held and int(x["id"]) not in gone]
        asked = 0
        if here:
            now = self.clock()
            for x in missing:
                kf = line_keyframe(x)
                if kf is None or kf.map_id != map_id:
                    continue
                with self._cv:
                    waiting = (rid, map_id, kf.id) in self._held
                    recently = now - self._gave_up_at.get((rid, map_id, kf.id), -1e18) < REASK_S
                if not waiting and not recently:
                    self.submit(rid, kf)
                    asked += 1
        self.counts["catchup_asked"] += asked
        on = self.on_map(rid)
        if not missing:
            state = "complete"
        elif here:
            state = "fetching"
        elif on and on != map_id:
            state = f"waiting: {rid} is on map {on}; these come only while it is on {map_id} (or from pull-maps)"
        else:
            state = f"waiting: {rid} not heard for {FRESH_S:g} s"
        rep = {"archive": len(ids), "held": len(ids & held), "missing": len(missing), "gone": len(gone & ids),
               "state": state}
        prev = self._report.get((rid, map_id))
        with self._cv:
            self._report[(rid, map_id)] = rep
        if prev != rep and (missing or (prev and prev.get("missing"))):
            log(f"catch-up {rid}/{map_id}: the archive has {rep['archive']} keyframes, the store {rep['held']} of them; "
                f"{rep['missing']} missing ({state})" + (f", {asked} asked for now" if asked else "") +
                (f"; {rep['gone']} gone for good" if rep["gone"] else ""))
        return rep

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
        on = self.on_map(rid)
        if on is not None and on != map_id:
            # the rover serves only the map it is on, under the same numbers: this picture cannot be had now
            with self._cv:
                self._held.discard((rid, map_id, kid))
            self.counts["not_on_map"] += 1
            if (rid, map_id, on) not in self._away_logged:
                self._away_logged.add((rid, map_id, on))
                log(f"keyframe {kid} of {map_id}: not fetched, {rid} is on map {on} now and serves only its pictures; "
                    f"it is fetched when {rid} is on {map_id} again (the map archive's catch-up)")
            return False
        try:
            data = self._fetch(url)
        except FetchError as e:
            tries += 1
            if isinstance(e, NotThere) and tries >= 2 and self.on_map(rid) == map_id:
                with self._cv:          # asked twice on its own map and the rover has no such picture: gone for good
                    self._held.discard((rid, map_id, kid))
                    self._gone.setdefault((rid, map_id), set()).add(kid)
                self.counts["gone"] += 1
                log(f"keyframe {kid} of {map_id}: gone for good: {rid} is on {map_id} and has no picture of it (404)")
                return False
            with self._cv:
                if tries <= len(self.delays_s) and not self._stop.is_set():
                    heapq.heappush(self._later, (self.clock() + self.delays_s[tries - 1], next(self._n),
                                                 (rid, map_id, kid, url, tries)))
                    self.counts["retries"] += 1
                    self._cv.notify()
                    return None
                self._held.discard((rid, map_id, kid))
                self._gave_up_at[(rid, map_id, kid)] = self.clock()
            self.counts["gave_up"] += 1
            log(f"keyframe {kid} of {map_id}: not fetched after {tries} tries over {sum(self.delays_s[:tries - 1]):.0f} s ({e})"
                + ("; the map archive's catch-up asks again later" if self._archive else ""))
            return False
        try:
            stored = self.store.put(rid, map_id, kid, data)
        finally:
            with self._cv:
                self._held.discard((rid, map_id, kid))
                self._gave_up_at.pop((rid, map_id, kid), None)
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
