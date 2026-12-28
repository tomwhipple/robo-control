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
while on its map, is gone for good: logged, counted and not asked for again. A long catch-up is logged when its state
changes, else at most every PROGRESS_S.

**Asking the rover** (rover-bot#164). The mapper announces a keyframe once, when it is taken, so a map it loaded or joined
has keyframes nobody announced under that map id: the archive has none of them either. The station graph
(`<ns>/robot/*/map/stations`) names them. When it names keyframes this store has no picture of and that are not already
waiting, the follower asks the mapper (a query on `map/keyframe` with a `MapRequest`, answered with every keyframe of the
map it is on; docs/interfaces.md §9), at most every REASK_S for a map. A mapper from before the query answers nothing, and
the follower goes on as it did.

**The pace** (rover-bot#164). A map can hold 600 keyframes, so the catch-up and the asking together put at most
ASKED_PER_PASS of one robot's pictures in the queue a pass, less what is already in flight (queued, being fetched, or due
to be retried within the pass): a slow link does not pile them up. A keyframe waiting longer for a retry, or given up,
takes none of that room, and those given up before come after those never tried. An announced keyframe is queued at once,
whatever the pace.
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
CATCHUP_S = 20.0           # how often the archive is compared with the store
FRESH_S = 10.0             # a catch-up fetch needs a status naming the map no older than this (the rover sends one a second)
AWAY_RECHECK_S = 300.0     # a map the robot is not on is compared this often (to report what it lacks)
RECENT_S = 24 * 3600.0     # the maps the robot was heard on this recently are compared
RECENT_MAX = 8             # at most this many maps per robot
REASK_S = 300.0            # a keyframe given up after its tries is asked for again by the catch-up this much later
ASK_TIMEOUT_S = 10.0       # the mapper's whole answer to a query on map/keyframe (600 keyframes: about 0.4 s of sending)
ASKED_PER_PASS = 40        # a robot's pictures the catch-up and the asking queue a pass: 2 a second, about 60 KB/s of its Wi-Fi
PROGRESS_S = 60.0          # a catch-up whose state has not changed is logged at most this often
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
                 archive: Callable[[str, str], list[dict] | None] | None = None, catchup_s: float = CATCHUP_S,
                 ask: Callable[[str, str], list[pb.Keyframe]] | None = None) -> None:
        self.bus, self.store, self.robots, self._fetch, self.delays_s = bus, store, robots, fetch, delays_s
        self.clock = clock
        self.archive_url = archive_url or None
        self._archive = archive or (
            (lambda rid, map_id: archive_keyframes(self.archive_url, rid, map_id)) if self.archive_url else None)
        self._ask = ask or (self._ask_mapper if bus is not None else None)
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
        self._said: dict[tuple[str, str], tuple[float, dict]] = {}   # the catch-up account last logged, and when
        self._away_logged: set[tuple[str, str, str]] = set()
        self._gave_up_at: dict[tuple[str, str, int], float] = {}   # given up after its tries: asked again REASK_S later
        self._archive_down = False
        # asking the rover: robot -> (map, the keyframe ids its station graph names), and per map what the mapper told of
        self._named: dict[str, tuple[str, set[int]]] = {}
        self._told: dict[tuple[str, str], dict[int, pb.Keyframe]] = {}
        self._asked_at: dict[tuple[str, str], float] = {}
        self._asked_report: dict[tuple[str, str], dict] = {}

    def start(self) -> "Follower":
        self.bus.subscribe(robo_bus.robot_key("*", "map/keyframe"), self._on_msg, pb.Keyframe)
        self.bus.subscribe(robo_bus.robot_key("*", "map/status"), self._on_status, pb.MapStatus)
        self.bus.subscribe(robo_bus.robot_key("*", "map/stations"), self._on_stations, pb.MapStations)
        for i in range(WORKERS):
            t = threading.Thread(target=self._work, name=f"keyframes-fetch-{i}", daemon=True)
            t.start()
            self._threads.append(t)
        if self._archive is not None or self._ask is not None:
            t = threading.Thread(target=self._catch_up_loop, name="keyframes-catchup", daemon=True)
            t.start()
            self._threads.append(t)
        log(f"following {robo_bus.robot_key('*', 'map/keyframe')} and map/status; a failed fetch is tried again over "
            f"{sum(self.delays_s):.0f} s; " + (f"the pictures of keyframes the map archive ({self.archive_url}) has and "
                                               f"this store lacks are fetched every {self.catchup_s:g} s"
                                               if self._archive else "no catch-up from the map archive")
            + "; keyframes the station graph names and this store lacks are asked of the mapper")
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
            asked = {f"{rid}/{m}": dict(v) for (rid, m), v in self._asked_report.items()}
        return {"waiting": waiting, "retrying": retrying, **self.counts,
                "catchup": {"archive": self.archive_url, "on_map": where, "maps": report, "asked_of_rover": asked}}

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

    def _on_stations(self, key: str, g: pb.MapStations) -> None:
        rid = robo_bus.topic_of(key)[0]
        if rid and (self.robots is None or rid in self.robots) and g.map_id and valid_names(rid, g.map_id):
            ids = {k for s in g.stations for k in s.keyframe_ids}
            with self._cv:            # a graph over the message's limit comes in parts: the ids add up; only the newest map's are kept
                old = self._named.get(rid)
                self._named[rid] = (g.map_id, ids | old[1] if old is not None and old[0] == g.map_id else ids)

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

    # -- the pace of what is fetched unannounced ---------------------------------------------------------------------
    def _room(self, rid: str, queued: int) -> int:
        """How many more of a robot's pictures may be queued this pass, `queued` having been already."""
        with self._cv:
            soon = self.clock() + self.catchup_s
            busy = sum(1 for r, _, _ in self._held if r == rid)
            busy -= sum(1 for due, _, item in self._later if item[0] == rid and due > soon)
        return max(0, ASKED_PER_PASS - max(busy, queued))

    def _queue_paced(self, rid: str, kfs: list[pb.Keyframe], queued: collections.Counter) -> int:
        """Queue those of these keyframes (of one map, in order) there is room for; how many were. One waiting already or
        given up lately is passed over, and those given up before go last, so they do not keep the others out."""
        now = self.clock()
        with self._cv:
            gave_up = {kf.id: self._gave_up_at.get((rid, kf.map_id, kf.id), -1e18) for kf in kfs}
            ready = [kf for kf in kfs if (rid, kf.map_id, kf.id) not in self._held and now - gave_up[kf.id] >= REASK_S]
        ready.sort(key=lambda kf: gave_up[kf.id])              # (stable: never given up first, in the order given)
        room, n = self._room(rid, queued[rid]), 0
        for kf in ready:
            if n >= room:
                break
            if self.submit(rid, kf):                           # (an unusable one takes no room)
                n += 1
                queued[rid] += 1
        return n

    # -- catch-up from the map archive ------------------------------------------------------------------------------
    def _catch_up_loop(self) -> None:
        while not self._stop.wait(self.catchup_s):
            queued: collections.Counter = collections.Counter()     # robot -> pictures queued this pass, by both
            try:
                self.catch_up(queued)
            except Exception as e:             # the catch-up's trouble never ends the service
                self.counts["errors"] += 1
                log(f"catch-up: unexpected {type(e).__name__}: {e}")
            try:
                self.ask_rover(queued)
            except Exception as e:
                self.counts["errors"] += 1
                log(f"asking the rover: unexpected {type(e).__name__}: {e}")

    # -- the keyframes of a map nobody announced (rover-bot#164) ------------------------------------------------------
    def _ask_mapper(self, rid: str, map_id: str) -> list[pb.Keyframe]:
        return self.bus.request_all(robo_bus.map_keyframe_key(rid), pb.MapRequest(map_id=map_id), pb.Keyframe, ASK_TIMEOUT_S)

    def ask_rover(self, queued: collections.Counter | None = None) -> None:
        """One pass: for each robot heard now, the keyframes its station graph names and nothing here accounts for are asked
        of its mapper (at most every REASK_S for a map), and those it told of and the store lacks are put in the queue, as
        many as the pace allows (`queued`: what this pass has queued already)."""
        if self._ask is None:
            return
        queued = collections.Counter() if queued is None else queued
        with self._cv:
            named = dict(self._named)
        for rid, (map_id, ids) in named.items():
            if not self.fresh_on(rid, map_id):
                continue
            at = (rid, map_id)
            held = set(self.store.ids(rid, map_id) or [])
            with self._cv:
                for old in [k for k in self._told if k[0] == rid and k != at]:
                    del self._told[old]                # (a map left: its pictures cannot be had, and it is asked again when back)
                    self._asked_at.pop(old, None)
                    self._asked_report.pop(old, None)
                done = held | self._gone.get(at, set())
                waiting = {k for r, m, k in self._held if (r, m) == at}
            told = {k: v for k, v in self._told.get(at, {}).items() if k not in done}
            now = self.clock()
            if ids - done - waiting - told.keys() and now - self._asked_at.get(at, -1e18) >= REASK_S:
                first = at not in self._asked_at
                self._asked_at[at] = now
                self.counts["rover_asked"] += 1
                answer = [k for k in self._ask(rid, map_id) if k.map_id == map_id]
                told = {k.id: k for k in answer if k.id not in done}
                if answer or first:
                    log(f"{rid}'s graph of {map_id} names {len(ids - done)} keyframes not here: " +
                        (f"its mapper told of {len(answer)}, {len(told)} of them to fetch" if answer else
                         "its mapper did not answer the question for them (one from before it, or keeping no keyframes)"))
            missing = ids - done
            with self._cv:
                self._told[at] = told
                self._asked_report[at] = {"named": len(ids), "missing": len(missing), "told": len(told)}
            if self.fresh_on(rid, map_id):             # (the answer took time: the robot may have left the map)
                self.counts["rover_told"] += self._queue_paced(rid, [told[k] for k in sorted(told)], queued)

    def catch_up(self, queued: collections.Counter | None = None) -> dict:
        """One comparison of the archive with the store, for the maps the robot was heard on: the keyframes missing here
        are fetched while the robot is on their map, as many as the pace allows (`queued`: what this pass has queued
        already), and each map's account is kept for the health and logged as it changes. Returns the accounts."""
        if self._archive is None:
            return {}
        queued = collections.Counter() if queued is None else queued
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
                    self._said.pop((rid, map_id), None)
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
            out[(rid, map_id)] = self._account(rid, map_id, lines or [], here, queued)
        return out

    def _account(self, rid: str, map_id: str, lines: list[dict], here: bool, queued: collections.Counter) -> dict:
        held = set(self.store.ids(rid, map_id) or [])
        with self._cv:
            gone = set(self._gone.get((rid, map_id), ()))
        ids = {int(x["id"]) for x in lines}
        missing = [x for x in lines if int(x["id"]) not in held and int(x["id"]) not in gone]
        asked = 0
        if here:
            kfs = [line_keyframe(x) for x in missing]
            asked = self._queue_paced(rid, [k for k in kfs if k is not None and k.map_id == map_id], queued)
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
        with self._cv:
            self._report[(rid, map_id)] = rep
        now = self.clock()
        said_at, said = self._said.get((rid, map_id), (-1e18, None))
        news = said is None or (said["state"], said["gone"]) != (state, rep["gone"]) or now - said_at >= PROGRESS_S
        if said != rep and news and (missing or (said and said["missing"])):
            self._said[(rid, map_id)] = (now, rep)
            log(f"catch-up {rid}/{map_id}: the archive has {rep['archive']} keyframes, the store {rep['held']} of them; "
                f"{rep['missing']} missing ({state})" + (f", {asked} asked for now" if asked else "") +
                (f"; {rep['gone']} gone for good" if rep["gone"] else ""))
        return rep

    def submit(self, rid: str, kf: pb.Keyframe) -> bool:
        """Queue a keyframe's picture to be fetched; False when it is not (unusable, held or waiting already)."""
        if not kf.image_url or not kf.map_id or not valid_names(rid, kf.map_id, kf.id):
            self.counts["refused"] += 1
            log(f"keyframe {kf.id} of map {kf.map_id!r} ({rid!r}): not a usable name or no image_url, skipped")
            return False
        if self.store.has(rid, kf.map_id, kf.id):
            self.counts["already_held"] += 1
            return False
        with self._cv:
            if (rid, kf.map_id, kf.id) in self._held:
                self.counts["already_waiting"] += 1
                return False
            if len(self._queue) + len(self._later) >= QUEUE_MAX:
                self._drop_oldest()
            self._held.add((rid, kf.map_id, kf.id))
            self._queue.append((rid, kf.map_id, kf.id, kf.image_url, 0))
            self._cv.notify()
            return True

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
