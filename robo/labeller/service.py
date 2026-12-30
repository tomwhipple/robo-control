"""The labeller: keyframes in, labelled objects on the map out (docs/labeller.md).

    python -m robo.labeller [--host URL] [--model NAME] [--robot ID]

Follows `<ns>/robot/<id>/map/keyframe` (and `map/tiles`, for the occupancy it checks distances against), and for
each keyframe: fetches the JPEG at `image_url`, asks the local vision model for the objects with boxes, places
each box on the map (placement.py), merges the sightings into objects with stable ids (merge.py) and publishes
the whole list on `<ns>/robot/<id>/map/objects`, on change and every 30 s. It never publishes a command. On a map joined
from saved ones, which it knows by its station graph (`map/stations`), it starts from what it has of those (joined.py).

One request is in flight at a time. Keyframes that arrive meanwhile wait, at most `queue_max` of them; beyond that
the oldest unlabelled one is dropped and counted (labelling is never urgent). A failure of the model or its
endpoint is not a crash: the keyframe is tried again after 2, 4, 8 ... 60 s, the status says `failing` with the
error, and a `session/note` from `labeller` says so on the bus when it starts and when it ends. A keyframe whose
JPEG cannot be fetched is dropped after three tries; one older than `max_age_s` is dropped rather than labelled.

When nothing waits, the keyframes of the robot's map that it has no record of (old.py) are asked of the mapper and labelled.
"""
from __future__ import annotations

import collections
import functools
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
from robo.labeller import appearance, history, joined, merge, ollama, placement, reply
from robo.labeller import edits as edits_mod
from robo.labeller import old as old_mod
from robo.labeller import splits as splits_mod

NOTE_AUTHOR = "labeller"
STATUS_LOG_S = 60.0
LOS_CLEARANCE_M = placement.LOS_CLEARANCE_M
CONFIRM_S = 3.0            # how long the next status is waited for, to know an old keyframe's picture was its own map's
LINE_GAP_NS = 60_000_000_000       # old keyframes further apart in time than this are not joined by the driven line


class LeftMap(RuntimeError):
    """The robot is not (known to be) on an old keyframe's map any more: the picture fetched may be another map's."""


@dataclass
class Settings:
    host: str = ollama.DEFAULT_HOST
    model: str = ollama.DEFAULT_MODEL
    num_ctx: int | None = ollama.DEFAULT_NUM_CTX
    keep_alive: str = "2m"          # how long Ollama keeps the model on the GPU after the last frame
    queue_max: int = 400            # keyframes kept waiting, per service: every one it is told of, in hundreds; past it the oldest go
    max_objects: int = reply.MAX_OBJECTS
    max_age_s: float = 1e9          # a waiting keyframe is labelled however old: its picture stays in the keyframe mirror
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
    history_max_maps: int = history.MAX_MAPS     # maps kept in the state directory (the newest; never the current one)
    history_max_bytes: int = history.MAX_BYTES   # and their size together: the oldest maps go whole until both hold
    ask_rover: bool = True               # label the keyframes of the robot's map there is no record of (old.py; needs the history)
    reask_s: float = 300.0               # the mapper is asked for them at most this often for a map
    ask_timeout_s: float = 10.0          # and has this long for its whole answer
    old_hours: tuple[int, int] | None = (700, 2140)   # and they are labelled between these local times (HHMM) only: the GPU trains at night
    old_retry_s: float = 60.0            # one of them that failed waits this long, then twice as long ...; it has `image_tries` tries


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


@dataclass
class _RebuildInputs:
    """What a store rebuild takes under the lock, so that the long part can run outside it."""
    old: merge.Store
    map_id: str
    marker: tuple
    previous: dict
    nxt: int
    old_retired: dict
    hints: Any
    constraints: tuple
    combines: list


class _Robot:
    def __init__(self, pair_check=None) -> None:
        self.rebuilding = False     # a store rebuild is running outside the lock (the consolidation pass leaves the store alone)
        self.store = merge.Store(pair_check=pair_check)
        self.mirror = slam.MapMirror()
        self.occ_rev: tuple[str, int] | None = None
        self.occ: placement.OccupancyView | None = None
        self.revision = 0
        self.history: history.History | None = None
        self.edits: edits_mod.EditLog | None = None
        self.splits: splits_mod.SplitLog | None = None
        self._ids_kept: tuple | None = None      # the numbering `history.write_ids` last wrote: (map id, next id, owner, retired)
        self._ids_failing = False
        self.line_broken = False                 # the newest pose noted is an old keyframe's: no line from it to the next live one

    def constraints(self) -> tuple[list, list, list]:
        """(must, the operator's cannot, the store's own splits in force): what a store is given before it takes a keyframe."""
        must, cannot = self.edits.constraints()
        return must, cannot, self.splits.cannot(must) if self.splits is not None else []

    def persist_splits(self) -> bool:
        """Keep the splits the store made since the last call (it forgets them with the history off); whether there were any."""
        made = self.store.drain_splits()
        for e in made:
            if self.splits is not None:
                self.splits.record(e)
        return bool(made)

    def save_ids(self) -> None:
        """Keep the numbering of the objects in `ids.json` (history.py) if it is not what was kept last, so that a restart gives
        the objects the ids a console was told of. Call with the lock held, before the objects that carry the ids are published.
        A write that fails (a full disk) is logged once and tried again at the next change: labelling and edits go on."""
        store = self.store
        if self.history is None or self.history.map_id != store.map_id:
            return
        now = (store.map_id, store._next, dict(store._owner), dict(store.retired))
        if now == self._ids_kept:
            return
        try:
            self.history.write_ids(*now[1:])
        except Exception as e:
            if not self._ids_failing:
                Labeller.log(f"map {store.map_id}: ids not kept: {type(e).__name__}: {e}")
            self._ids_failing = True
            return
        self._ids_kept, self._ids_failing = now, False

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
        self._queue: list[tuple[str, pb.Keyframe, float]] = []     # waiting keyframes, in arrival order; _pick chooses
        self._edit_queue: collections.deque[tuple[str, pb.ObjectEdit]] = collections.deque()
        self._graph_parts: dict[str, slam.SnapshotAssembler] = {}   # robot -> its station graph, while its parts come in
        self._graphs: dict[str, pb.MapStations] = {}                # and the newest whole one, for the worker
        self._graphs_tried: dict[str, tuple[str, frozenset[int]]] = {}   # (map id, unknown stations) looked into last
        self._graphs_open: set[str] = set()                         # robots whose graph waits, is looked into, or failed to be: no pruning
        self._prune_due = ""                                        # the map a robot came onto meanwhile: prune for it afterwards
        self._joins_told: set[str] = set()                          # joined maps whose carrying a note has told of
        self._stations_named: set[tuple[str, int]] = set()          # (map id, station) with a keyframe labelled
        self._newest_station: dict[str, int] = {}
        self._latest_map: dict[str, str] = {}                       # robot -> the map id of its newest keyframe
        self._named: collections.Counter = collections.Counter()    # map id -> keyframes labelled
        self._robots: dict[str, _Robot] = {}
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._busy = False
        self._old = old_mod.OldKeyframes(self.s.image_tries, self.s.reask_s, self.s.old_retry_s)
        self._current: tuple[str, str, int] | None = None           # (robot, map id, keyframe) being labelled
        self._old_not_before = 0.0          # the model failed on an old keyframe: none before this (monotonic)
        self._old_delay = self.s.backoff_min_s
        self._mapper_silent: set[str] = set()                       # robots whose mapper did not answer the question
        self._failing = False
        self._pictures_refused = ""         # why pictures are not being sent (robo.egress), "" when they are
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
        self.bus.subscribe(robo_bus.robot_key("*", "map/stations"), self._on_stations_msg, pb.MapStations)
        self.bus.subscribe(robo_bus.robot_key("*", "map/object_edit"), self._on_edit_msg, pb.ObjectEdit)
        self.bus.subscribe(robo_bus.robot_key("*", "map/status"), self._on_status_msg, pb.MapStatus)
        for name, target in (("labeller-worker", self._work_loop), ("labeller-snapshots", self._snapshot_loop)):
            t = threading.Thread(target=target, name=name, daemon=True)
            t.start()
            self._threads.append(t)
        if self.s.appearance:
            self.consolidate()          # a store that already has objects (none, for a service that has just started)
        self.log(f"following {robo_bus.robot_key('*', 'map/keyframe')} with {self.model.model} at {self.model.host}"
                 + ("" if self.s.appearance else " (appearance matching off)"))
        verdict, line = ollama.egress_status(self.model.host, self.model.model)
        self.log(line)
        if verdict == "refused":
            with self._lock:
                self._pictures_refused = line
            self._note(f"pictures are not being sent: {line}")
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
            self._heard(rid, kf.map_id)
            self.submit(rid, kf)

    def _on_status_msg(self, key: str, msg: pb.MapStatus) -> None:
        rid = self._robot_of(key)
        if rid:
            self._heard(rid, msg.map_id)

    def _heard(self, rid: str, map_id: str) -> None:
        """The robot says which map it is on (a status, once a second, or a keyframe just taken)."""
        if not map_id:
            return
        with self._lock:
            dropped = self._old.heard(rid, map_id)
            self._counts["old_dropped_left_map"] += dropped
            self._lock.notify_all()
        if dropped:
            self.log(f"{rid} is on map {map_id} now: {dropped} old keyframes of the map before are not labelled "
                     "(asked for again when it is back there, or in a map that one is joined into)")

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
        """Queue a keyframe; past the bound the oldest waiting one is dropped and counted. One that waits already, or is being
        labelled, is not queued again."""
        with self._lock:
            self._counts["received"] += 1
            # Where the robot was when it took this keyframe is known now, labelled or not: it is the line it drove.
            rb = self._robot(rid)
            store = self._store_of(rb, kf.map_id)
            placed = kf.HasField("pose")                   # (without one it is no point of the line, and `label` refuses it)
            gap = False
            if placed:
                if kf.id not in store.posed:
                    gap, rb.line_broken = rb.line_broken, False
                store.note_pose(kf.id, kf.pose.x_m, kf.pose.y_m, gap)
            if rb.history is not None:
                if placed:
                    rb.history.pose(kf.id, kf.pose.x_m, kf.pose.y_m, gap)
                if kf.id in rb.history.labelled:           # named before a restart: not again
                    self._counts["already_named"] += 1
                    return
            if (rid, kf.map_id, kf.id) == self._current or any((r, k.map_id, k.id) == (rid, kf.map_id, kf.id) for r, k, _ in self._queue):
                self._counts["already_waiting"] += 1
                return
            if self._old.at(rid, kf.map_id):
                self._old.take(rid, kf.id)                 # (told of by the mapper as well: it goes with the live ones)
            self._queue.append((rid, kf, time.monotonic()))
            self._latest_map[rid] = kf.map_id
            if kf.station_id != merge.VIEW_STATION:
                self._newest_station[kf.map_id] = max(self._newest_station.get(kf.map_id, -1), kf.station_id)
            while len(self._queue) > self.s.queue_max:
                self._queue.pop(0)
                self._counts["dropped_queue"] += 1
            self._lock.notify_all()

    def _pick(self) -> int:
        """Which waiting keyframe to label next (lock held, queue not empty): the one that covers the map first. The first
        keyframe of the newest station if nothing of that station is named yet; then, for each station with nothing named
        yet, newest station first, its first keyframe; then the rest, oldest first (a view keyframe, at no
        station, is one of these). Keyframes of an older map come last."""
        def key(i: int):
            rid, kf, _ = self._queue[i]
            fresh = kf.station_id != merge.VIEW_STATION and (kf.map_id, kf.station_id) not in self._stations_named
            if kf.map_id != self._latest_map.get(rid):
                tier = 3
            elif fresh and kf.station_id == self._newest_station.get(kf.map_id):
                tier = 0
            elif fresh:
                tier = 1
            else:
                tier = 2
            return (tier, -kf.station_id if tier == 1 else 0, i)
        return min(range(len(self._queue)), key=key)

    def _waiting(self, map_id: str | None = None) -> int:
        """Keyframes still to be labelled, live and old. Call with the lock held."""
        return sum(map_id is None or kf.map_id == map_id for _, kf, _ in self._queue) + self._old.waiting(map_id)

    def backlog(self, map_id: str | None = None) -> dict[str, float | int | None]:
        """What waits: keyframes told of and not named, those named, the median seconds a keyframe takes and the time the
        waiting ones need at that rate."""
        with self._lock:
            waiting = self._waiting(map_id)
            named = sum(self._named.values()) if map_id is None else self._named[map_id]
            secs = sorted(self._seconds)
            per = secs[len(secs) // 2] if secs else None
        return {"waiting": waiting, "named": named, "seconds_per_keyframe": per,
                "eta_s": round(waiting * per, 1) if per else None}

    def _store_of(self, rb: _Robot, map_id: str) -> merge.Store:
        """The robot's store for this map: a new map id starts a new set of objects. Call with the lock held."""
        if rb.store.map_id != map_id:
            rb.store = merge.Store(map_id, pair_check=self._pair_check)
            rb.history = None
            rb.edits = None
            rb.splits = None
            if self.s.state_dir is not None and map_id:
                self._prune(map_id)
                try:
                    rb.history = history.History(self.s.state_dir, map_id)
                    rb.edits = edits_mod.EditLog(rb.history.dir)
                    rb.splits = splits_mod.SplitLog(rb.history.dir)
                    rb.store.set_constraints(*rb.constraints())
                    n = rb.history.restore(rb.store) if self.s.appearance else 0
                    if n:
                        retired = len(rb.store.consolidate()) if self.s.appearance else 0
                        rb.persist_splits()
                        rb.store.mark_edited()
                        self._adopt_kept_ids(rb)
                        rb.save_ids()
                        self._named[map_id] = n
                        self._stations_named |= {(map_id, st) for st in rb.store.seen_stations}
                        self.log(f"map {map_id}: restored {n} keyframes ({len(rb.store.tracks)} objects, "
                                 f"{retired} merged by the first pass)")
                except Exception as e:      # a damaged history must not stop the labeller: it starts the map afresh
                    self.log(f"map {map_id}: history not restored: {type(e).__name__}: {e}")
                    rb.store = merge.Store(map_id, pair_check=self._pair_check)
        return rb.store

    def _prune(self, map_id: str) -> None:
        """Bound the state directory, now that the robot is on `map_id`; but not while a station graph is still to be looked into: the
        oldest map may be one it was joined from (`_handle_graph` does it then). Call with the lock held."""
        if self._graphs_open:
            self._prune_due = map_id
            return
        try:
            history.prune(self.s.state_dir, keep=map_id, max_maps=self.s.history_max_maps, max_bytes=self.s.history_max_bytes)
        except Exception as e:
            self.log(f"history not pruned: {type(e).__name__}: {e}")

    def _adopt_kept_ids(self, rb: _Robot) -> None:
        """After a restore: the objects take the ids they were published with (history.read_ids), which the replay does not
        know. The kept numbering is the exact state, so no hints; the retired ids it kept that the store lacks stay, and the next
        id is the kept one (past every id ever used), so a new object never takes an id that was. Call with the lock held."""
        kept = rb.history.read_ids()
        if kept is None:
            return
        nxt, owner, retired = kept
        rb.store.adopt_ids(owner, nxt, None)
        rb.store.retired.update({k: v for k, v in retired.items() if k not in rb.store.retired})
        for t in rb.store.tracks.values():
            t.dirty = True
        rb._ids_kept = (rb.store.map_id, nxt, dict(owner), dict(retired))

    # -- a map joined from saved ones (joined.py) --------------------------------------------------------
    def _on_stations_msg(self, key: str, msg: pb.MapStations) -> None:
        rid = self._robot_of(key)
        if rid and self.s.state_dir is not None and self.s.appearance:
            with self._lock:
                graph = self._graph_parts.setdefault(rid, slam.SnapshotAssembler("stations", "edges")).add(msg)
                if graph is not None and graph.map_id:
                    self._graphs[rid] = graph              # (the worker looks at the newest: the whole graph comes every time)
                    self._graphs_open.add(rid)
                    self._lock.notify_all()

    def _handle_graph(self, rid: str, graph: pb.MapStations) -> None:
        """`_carry_into` for one graph, then the pruning that waited for it. When it raises (a full disk) the robot stays in
        `_graphs_open`, so that what is still to be carried is not pruned, and the next graph (30 s later) tries again. Only after
        it may old keyframes of the map be labelled: that notes their poses, and the carrying goes by which stations have none."""
        with self._lock:
            self._old.named.pop(rid, None)
        self._carry_into(rid, graph)
        if self.s.ask_rover:
            self._name_old(rid, graph)
        with self._lock:
            if rid not in self._graphs:
                self._graphs_open.discard(rid)
            if self._prune_due and not self._graphs_open:
                due, self._prune_due = self._prune_due, ""
                self._prune(due)

    def _carry_into(self, rid: str, graph: pb.MapStations) -> None:
        """The station graph of the map the robot is on. When it holds stations this labeller was told no keyframe of, they may be
        those of maps it knows: it then carries what it has of them into this map and rebuilds the objects. The worker
        thread only. A set of unknown stations is looked into once, unless that failed."""
        root = self.s.state_dir
        known = {int(p["id"]) for p in joined.read_rows(root / graph.map_id, "poses.jsonl")}
        unknown = joined.unknown_stations(graph, known)
        tried = (graph.map_id, frozenset(unknown))
        if not unknown or self._graphs_tried.get(rid) == tried:
            return
        waiting: dict[str, list[pb.Keyframe]] = {}
        with self._lock:
            for r, kf, _ in self._queue:
                if r == rid:
                    waiting.setdefault(kf.map_id, []).append(kf)
        sources, problems = joined.find_sources(root, graph, waiting)
        carried = list(sources)
        left = unknown
        if sources:
            with self._lock:
                try:
                    left = joined.carry(root, graph, carried, waiting)
                    if carried:
                        self._take_carried(rid, graph)
                finally:                                # (carried or not, the old ids fetch other pictures now)
                    self._requeue(rid, graph, sources)
            if carried:
                self._rebuild_carried(rid, graph)
        self._graphs_tried[rid] = tried
        before = graph.map_id in self._joins_told or (not carried and (root / graph.map_id / "joined.json").exists())
        if carried or (not before and (sources or problems or graph.map_id.startswith("join-"))):
            self._joins_told.add(graph.map_id)
            self._say_carried(graph, carried, problems, left)

    def _take_carried(self, rid: str, graph: pb.MapStations) -> None:
        """The robot's store is the joined map's from here on: empty, with the numbering and the keyframes that were carried, for
        `_rebuild` to fill. Call with the lock held."""
        rb = self._robot(rid)
        rb.store = merge.Store(graph.map_id, pair_check=self._pair_check)
        rb.history = history.History(self.s.state_dir, graph.map_id)
        rb.history.reload()
        rb.edits = edits_mod.EditLog(rb.history.dir)
        rb.splits = splits_mod.SplitLog(rb.history.dir)
        kept = rb.history.read_ids()
        if kept is not None:
            rb.store._next, rb.store._owner, rb.store.retired = kept
        rb.revision = graph.revision
        self._latest_map[rid] = graph.map_id
        self._named[graph.map_id] = len(rb.history.labelled)
        self._prune(graph.map_id)                   # (after the carrying: what it took from may be the oldest)

    def _rebuild_carried(self, rid: str, graph: pb.MapStations) -> None:
        rb = self._robot(rid)
        try:
            self._rebuild(rb)
        except Exception as e:                  # (keyframes kept coming, or a damaged line: as a restart would take it)
            self.log(f"map {graph.map_id}: rebuilt again under the lock: {type(e).__name__}: {e}")
            with self._lock:
                rb.store = merge.Store()
                self._store_of(rb, graph.map_id)
        with self._lock:
            map_id, objects, revision = rb.store.map_id, rb.store.snapshot(), rb.revision
            self._stations_named |= {(map_id, st) for st in rb.store.seen_stations}
            rb.store.take_dirty()
        self._publish(rid, map_id, revision, objects)
        self._publish_edits(rid)

    def _requeue(self, rid: str, graph: pb.MapStations, sources: list[joined.Source]) -> None:
        """The keyframes of the joined maps that still wait are the joined map's now, under their ids there: the robot serves the
        pictures of the map it is on, by keyframe id, so the old id would fetch another picture. One the joined map does not hold
        has no picture any more and is dropped (`dropped_not_in_join`). Call with the lock held."""
        placers = {s.map_id: joined.Placer(s, graph) for s in sources}
        rb = self._robot(rid)
        on_it = rb.history is not None and rb.history.map_id == graph.map_id
        done = set(rb.history.labelled) if on_it else set()
        done |= {kf.id for r, kf, _ in self._queue if r == rid and kf.map_id == graph.map_id}
        queue = []
        for r, kf, arrived in self._queue:
            if r == rid and kf.map_id in placers:
                moved = placers[kf.map_id].moved(kf)
                if moved is None or moved.id in done:
                    self._counts["dropped_not_in_join" if moved is None else "already_named"] += 1
                    continue
                done.add(moved.id)
                kf = moved
            queue.append((r, kf, arrived))
        self._queue[:] = queue

    def _say_carried(self, graph: pb.MapStations, carried: list[joined.Source], problems: list[str], left: list[int]) -> None:
        """What became of the objects on a joined map, in the log and as a note on the bus."""
        def of(s: joined.Source) -> str:
            text = f"{s.map_id} ({s.keyframes} labelled keyframes, {s.edits} edits"
            text += f", {s.left_out} keyframes not in the joined map" if s.left_out else ""
            text += f", edits that lost some of their sightings: {', '.join(map(str, s.edits_cut))}" if s.edits_cut else ""
            return text + ")"
        text = f"map {graph.map_id}: " + ("objects carried from " + " and ".join(of(s) for s in carried) if carried
                                          else "no objects were carried into it")
        if left:
            text += (f"; {len(left)} of its {len(graph.stations)} stations ({joined.in_words(left)}) have no keyframe the labeller "
                     "knows: what was seen there is not on this map until it is seen again")
        if problems:
            text += "; not placed: " + "; ".join(problems)
        self.log(text)
        self._note(text)

    # -- the keyframes nobody announced (old.py) ----------------------------------------------------------
    def _name_old(self, rid: str, graph: pb.MapStations) -> None:
        """Which keyframes the map has, by its graph, and which of them the history has, if the store is not on that map yet."""
        with self._lock:
            history_ = self._robot(rid).history
            on_it = history_ is not None and history_.map_id == graph.map_id
        kept = frozenset() if on_it else frozenset(
            int(r["id"]) for r in joined.read_rows(self.s.state_dir / graph.map_id, "keyframes.jsonl"))
        with self._lock:
            self._old.named[rid] = (graph.map_id, frozenset(k for s in graph.stations for k in s.keyframe_ids), kept)

    def _accounted(self, rid: str, map_id: str) -> set[int]:
        """The keyframes of the map that are labelled, wait in the queue or are being labelled. Call with the lock held."""
        rb = self._robot(rid)
        ids = {kf.id for r, kf, _ in self._queue if (r, kf.map_id) == (rid, map_id)}
        if self._current is not None and self._current[:2] == (rid, map_id):
            ids.add(self._current[2])
        return ids | rb.history.labelled if rb.history is not None and rb.history.map_id == map_id else ids

    @staticmethod
    def _hhmm() -> int:
        return int(time.strftime("%H%M"))

    def _old_work(self) -> tuple[str, str, old_mod.Old | None] | None:
        """What can be done now about old keyframes: (robot, map id, the one to label, or None: ask the mapper). For when nothing
        else waits, so that they never hold back a live one but for the one in hand. Call with the lock held."""
        if self._pictures_refused or not self._old.named or time.monotonic() < self._old_not_before:
            return None
        if self.s.old_hours is not None and not self.s.old_hours[0] <= self._hhmm() < self.s.old_hours[1]:
            return None
        for rid, (map_id, _, _) in self._old.named.items():
            if not self._old.fresh(rid, map_id):
                continue
            if self._old.ask_due(rid, self._accounted(rid, map_id)):
                return rid, map_id, None
            o = self._old.next(rid, self._stations_named)
            if o is not None:
                return rid, map_id, o
        return None

    def _ask_mapper(self, rid: str, map_id: str) -> None:
        """Ask the robot's mapper for the keyframes of its map and keep those there is no record of. The worker thread only,
        without the lock; the question takes `ask_timeout_s` at most."""
        with self._lock:
            first = self._old.asked(rid, map_id)
            self._counts["rover_asked"] += 1
        try:
            answer = self.bus.request_all(robo_bus.map_keyframe_key(rid), pb.MapRequest(map_id=map_id), pb.Keyframe, self.s.ask_timeout_s)
            why = "one from before the question, or keeping no keyframes"
        except Exception as e:
            answer, why = [], f"{type(e).__name__}: {e}"
        answer = sorted((kf for kf in answer if kf.map_id == map_id), key=lambda kf: kf.id)
        with self._lock:
            silent = rid in self._mapper_silent
            (self._mapper_silent.discard if answer else self._mapper_silent.add)(rid)
            named = self._old.named.get(rid)
            if answer and named is not None and named[0] == map_id and self._old.at(rid, map_id):
                rb = self._robot(rid)
                self._store_of(rb, map_id)            # (the robot is on it: what is kept of the map comes back now, if it had not)
                if rb.history is None:
                    return                            # (a damaged history, logged: there is no telling what is labelled)
                self._note_line(rb, answer)
                took, gave_up = self._old.told(rid, answer, self._accounted(rid, map_id))
                self._counts["old_told"] += took
            else:
                took = gave_up = 0
        if not answer:
            if not silent:
                self.log(f"{rid}'s mapper did not answer the question for the keyframes of {map_id} ({why}): those there is no "
                         "record of stay unlabelled")
        elif first or took or gave_up:
            self.log(f"map {map_id}: the mapper told of {len(answer)} keyframes; {took} without a record are labelled when no new one waits"
                     + (f", {gave_up} cannot be (no camera, picture or pose, or not told of)" if gave_up else ""))

    @staticmethod
    def _note_line(rb: _Robot, answer: list[pb.Keyframe]) -> None:
        """The robot was where it took these (in the order of their ids), labelled or not: `submit` does it for a live one. Call
        with the lock held."""
        before = None
        for kf in answer:
            if not kf.HasField("pose"):
                continue
            if kf.id not in rb.store.posed:
                gap = before is None or not 0 <= kf.capture_ns - before <= LINE_GAP_NS
                rb.store.note_pose(kf.id, kf.pose.x_m, kf.pose.y_m, gap)
                rb.history.pose(kf.id, kf.pose.x_m, kf.pose.y_m, gap)
                rb.line_broken = True
                before = kf.capture_ns
            else:
                before = None

    def _handle_old(self, rid: str, o: old_mod.Old) -> None:
        """One try at an old keyframe; what fails goes back behind the others, so that a live one never waits for its retries."""
        kf, failed = o.kf, None
        try:
            self.label(rid, kf, old=True)
        except LeftMap:
            with self._lock:
                self._counts["old_not_sure_of_map"] += 1
        except ollama.PicturesRefused as e:           # (none is tried again before a live one's picture was sent)
            self._not_sent(e)
        except ollama.ModelError as e:
            self._failed(str(e))
            with self._lock:
                self._old_not_before = time.monotonic() + self._old_delay
                self._old_delay = min(self._old_delay * 2, self.s.backoff_max_s)
                labelled = self._counts["labelled"]
                if o.labelled_then is not None and labelled > o.labelled_then:
                    failed = str(e)                   # (others were answered since it last failed: it is this picture)
                o.labelled_then = labelled
                self._old.put_back(rid, o, failed is not None)
        except Exception as e:                        # (the picture, or a bug in this keyframe's handling)
            failed = str(e) if isinstance(e, ollama.ImageError) else f"unexpected {type(e).__name__}: {e}"
            with self._lock:
                self._last_error = f"image: {e}" if isinstance(e, ollama.ImageError) else failed
                self._old.put_back(rid, o, True)
        else:
            self._recovered()
            with self._lock:
                self._old.settle(rid, o)
                self._old_delay = self.s.backoff_min_s
                self._counts["old_labelled"] += 1
            return
        with self._lock:
            if failed is None and kf.id not in self._old.todo.get(rid, {}):
                self._old.put_back(rid, o, False)
            gone = kf.id in self._old.settled[rid, kf.map_id]
        if gone:
            self.log(f"old keyframe {kf.id} of {kf.map_id} given up after {o.tries} tries: {failed}")

    def _confirm_on_map(self, rid: str, map_id: str, since: float) -> None:
        """Raise LeftMap unless the robot says, after `since` (when the picture was fetched), that it is still on this map."""
        end = time.monotonic() + CONFIRM_S
        with self._lock:
            while self._old.at(rid, map_id) and not self._stop.is_set():
                if self._old.where[rid][1] > since:
                    return
                if time.monotonic() >= end:
                    break
                self._lock.wait(timeout=0.2)
        raise LeftMap(map_id)

    # -- the operator's edits ----------------------------------------------------------------------------
    def _on_edit_msg(self, key: str, msg: pb.ObjectEdit) -> None:
        rid = self._robot_of(key)
        if rid:
            with self._lock:
                self._edit_queue.append((rid, msg))
                self._lock.notify_all()

    def _ack(self, rid: str, ack: pb.ObjectEditAck) -> None:
        self.bus.publish(robo_bus.map_object_edit_ack_key(rid), ack)

    def _publish_edits(self, rid: str) -> None:
        with self._lock:
            rb = self._robots.get(rid)
            if rb is None or rb.edits is None or not rb.store.map_id:
                return
            log = rb.edits.to_pb(rb.store.map_id)
            if rb.splits is not None:
                log.splits.extend(rb.splits.to_pb(rb.edits.constraints()[0], rb.store._owner))
        self.bus.publish(robo_bus.map_object_edits_key(rid), log)

    def _handle_edit(self, rid: str, msg: pb.ObjectEdit) -> None:
        """One edit: plan it against the objects as they are, keep it, rebuild the store from the history with the
        constraints in force, keep the ids, publish, answer. The worker thread only: no keyframe is labelled meanwhile."""
        R = pb.ObjectEditRefusal
        ack = pb.ObjectEditAck(map_id=msg.map_id, sender=msg.sender, edit_id=msg.edit_id)

        def refuse(code: int, detail: str) -> None:
            ack.accepted, ack.refusal, ack.detail = False, code, detail
            self._counts["edits_refused"] += 1

        committed = None
        with self._lock:
            rb = self._robot(rid)
            store = rb.store
            ack.revision = rb.revision
            if rb.history is None or rb.edits is None:
                refuse(R.OBJECT_EDIT_REFUSAL_BAD_REQUEST, "no history is kept (--no-history): edits cannot be replayed")
            elif msg.map_id and msg.map_id != store.map_id:
                refuse(R.OBJECT_EDIT_REFUSAL_OTHER_MAP, f"the labeller is on {store.map_id}")
            else:
                ack.map_id = store.map_id
                known = rb.edits.find(msg.sender, msg.edit_id)
                if known is not None:                      # a repeat: the same answer
                    ack.accepted, ack.object_ids[:] = True, known.result_ids
                    ack.detail = "already applied"
                else:
                    plan = rb.edits.plan(store, msg, rb.splits)
                    if isinstance(plan, edits_mod.Refusal):
                        refuse(plan.code, plan.detail)
                    else:
                        try:
                            rb.edits.commit(plan)
                            committed = plan
                        except Exception as e:
                            self.log(f"edit {msg.sender}/{msg.edit_id} failed: {type(e).__name__}: {e}")
                            refuse(R.OBJECT_EDIT_REFUSAL_BAD_REQUEST, f"{type(e).__name__}: {e}")
        if committed is not None:
            try:
                before = self._rebuild(rb, plan)      # the lock is not held while the crops are read and matched
                with self._lock:
                    rb.edits.set_result(plan, self._result_ids(rb, plan), before, rb.store._owner)
                    rb.edits.persist(plan)
                    rb.edits.verdicts(plan, rb.store.map_id)
                    ack.accepted = True
                    ack.object_ids[:] = plan.result_ids
                    ack.detail = {pb.OBJECT_EDIT_COMBINE: "combined", pb.OBJECT_EDIT_SEPARATE: "separated",
                                  pb.OBJECT_EDIT_UNDO: "undone",
                                  pb.OBJECT_EDIT_UNDO_SPLIT: "the split is undone"}.get(msg.kind, "done")
                    self._counts["edits_applied"] += 1
            except Exception as e:
                self.log(f"edit {msg.sender}/{msg.edit_id} failed: {type(e).__name__}: {e}")
                with self._lock:
                    rb.edits.discard(plan)
                    rb.save_ids()               # (what is kept is the store in use: the swap, if it happened, kept its numbering)
                    refuse(R.OBJECT_EDIT_REFUSAL_BAD_REQUEST, f"{type(e).__name__}: {e}")
        with self._lock:
            objects = rb.store.snapshot()
            rb.store.take_dirty()
            revision = rb.revision
            map_id = rb.store.map_id
        ack.revision = revision
        if ack.accepted and map_id:
            self._publish(rid, map_id, revision, objects)
        self._ack(rid, ack)
        self._publish_edits(rid)

    REBUILD_TRIES = 3
    REBUILD_PASSES = 8          # consolidation passes of a rebuild, at most

    def _rebuild(self, rb: _Robot, edit: edits_mod.Edit | None = None) -> dict:
        """The store again from the history, under the constraints now in force, with the ids it had. Call it WITHOUT the
        service lock: it takes the lock for what it needs and for the swap, and does the long part (reading every crop
        again, matching, consolidating: 5 s for 150 keyframes) outside it, so the tiles callback, `status()` and the
        publication of the objects go on. A keyframe labelled meanwhile (the history grew) or a store replaced meanwhile
        is not lost: the build is then done again from the longer history, up to REBUILD_TRIES times. `edit`: the one it is
        for. Returns the objects' sightings as they were (ref -> object id)."""
        for _ in range(self.REBUILD_TRIES):
            with self._lock:
                old = rb.store
                before = dict(old._owner)
                inp = _RebuildInputs(
                    old=old, map_id=old.map_id, marker=rb.history.marker(),
                    previous=rb.edits.ids_before(edit, before) if edit is not None else before, nxt=old._next,
                    old_retired=dict(old.retired), hints=rb.edits.id_hints(),
                    constraints=rb.constraints(),
                    combines=[(e.must[0], set(e.object_ids)) for e in rb.edits.in_force()
                              if e.kind in edits_mod.JOINS and e.must])
                rb.rebuilding = True
            try:
                new = self._build_store(rb, inp)
            except BaseException:
                with self._lock:
                    rb.rebuilding = False
                raise
            with self._lock:
                if rb.store is old and rb.history.marker() == inp.marker:
                    new.retired.update({k: v for k, v in old.retired.items() if k not in new.retired})
                    rb.store = new
                    rb.rebuilding = False
                    rb.persist_splits()
                    rb.save_ids()
                    return before
        with self._lock:
            rb.rebuilding = False
        raise RuntimeError("the history kept growing while the store was rebuilt")

    def _build_store(self, rb: _Robot, inp: "_RebuildInputs") -> merge.Store:
        """The new store, from what `_rebuild` took under the lock. Touches no state the other threads use."""
        new = merge.Store(inp.map_id, pair_check=self._pair_check)
        new.set_constraints(*inp.constraints)
        rb.history.restore(new)
        for _ in range(self.REBUILD_PASSES):          # (a pass scores a bounded number of pairs: until none waits for the next)
            if not new.consolidate() and not new.last_pass["deferred"]:
                break
        new.adopt_ids(inp.previous, inp.nxt, inp.hints)
        new.retired.update({k: v for k, v in inp.old_retired.items() if k not in new.retired})
        new.mark_edited()
        for must0, object_ids in inp.combines:
            owner = next((new._owner[r] for r in must0 if r in new._owner), None)
            if owner in new.tracks:
                new.tracks[owner].merged_from = sorted(set(new.tracks[owner].merged_from) | (object_ids - {owner}))
        for t in new.tracks.values():
            t.dirty = True
        return new

    @staticmethod
    def _result_ids(rb: _Robot, e) -> list[int]:
        """The objects an edit made or changed, as they are now: for each set of sightings it names, the object that holds
        most of them."""
        t = rb.edits.find_id(e.undo_edit_id) if e.kind == pb.OBJECT_EDIT_UNDO else e
        sets = [set(g) for g in (t.must if t else [])]
        for a, b in (t.cannot if t else []):
            sets += [set(a), set(b)]
        out = set()
        for refs in sets:
            share = collections.Counter(rb.store._owner[r] for r in refs if r in rb.store._owner)
            if share:
                out.add(share.most_common(1)[0][0])
        return sorted(out)

    def idle(self) -> bool:
        with self._lock:
            return not self._waits() and not self._busy

    def _waits(self) -> bool:
        """Whether there is something to do now. Call with the lock held."""
        return bool(self._queue or self._edit_queue or self._graphs or self._old_work())

    def _work_loop(self) -> None:
        while not self._stop.is_set():
            what, first = "", None        # what goes before the next keyframe
            with self._lock:
                while not self._waits() and not self._stop.is_set():
                    self._lock.wait(timeout=1.0)
                if self._stop.is_set():
                    return
                if self._edit_queue:                       # an operator's edit; before a graph, which may take the robot to another map
                    what, first = "edit", functools.partial(self._handle_edit, *self._edit_queue.popleft())
                elif self._graphs:                         # which map the robot is on, and what is known of it
                    what, first = "stations", functools.partial(self._handle_graph, *self._graphs.popitem())
                elif self._queue:
                    rid, kf, arrived = self._queue.pop(self._pick())
                    self._current = (rid, kf.map_id, kf.id)
                else:                                      # a keyframe nobody announced, or the question for them
                    work = self._old_work()
                    if work is None:
                        continue                           # (it was due a moment ago)
                    rid, map_id, o = work
                    if o is None:
                        what, first = "asking the mapper", functools.partial(self._ask_mapper, rid, map_id)
                    else:
                        self._old.take(rid, o.kf.id)
                        self._current = (rid, map_id, o.kf.id)
                        what, first = "old keyframe", functools.partial(self._handle_old, rid, o)
                self._busy = True
            if first is not None:
                try:
                    first()
                except Exception as e:
                    self.log(f"{what}: unexpected {type(e).__name__}: {e}")
                finally:
                    with self._lock:
                        self._busy, self._current = False, None
                        self._lock.notify_all()
                self._maybe_log_status()
                continue
            try:
                self._handle(rid, kf, arrived)
            except Exception as e:     # a bug in one keyframe's handling must not end the service
                with self._lock:
                    self._counts["errors"] += 1
                    self._last_error = f"{type(e).__name__}: {e}"
                self.log(f"keyframe {kf.id} of {rid}: unexpected {type(e).__name__}: {e}")
            finally:
                with self._lock:
                    self._busy, self._current = False, None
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
                with self._lock:
                    self._pictures_refused = ""
                return
            except ollama.PicturesRefused as e:     # the keyframe is dropped, not retried: the service goes on without sending
                with self._lock:
                    self._counts["dropped_pictures_not_sent"] += 1
                self._not_sent(e)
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

    def _not_sent(self, e: ollama.PicturesRefused) -> None:
        with self._lock:
            first = not self._pictures_refused
            self._pictures_refused = self._last_error = str(e)
        if first:
            self.log(f"pictures are not being sent: {e}")
            self._note(f"pictures are not being sent: {e}")

    # -- one keyframe ------------------------------------------------------------------------------------
    def label(self, rid: str, kf: pb.Keyframe, old: bool = False) -> list[pb.MapObject]:
        """Fetch, ask, place, merge, publish. The whole path of one keyframe; raises ImageError or ModelError. `old`: one the
        mapper told of when asked; LeftMap when the picture may be another map's, and nothing is kept of it then."""
        if not placement.camera_valid(kf.camera) or not kf.image_url or not kf.HasField("pose"):
            with self._lock:
                self._counts["bad_keyframes"] += 1
            self.log(f"keyframe {kf.id} of {rid}: no usable camera, image_url or pose")
            return []
        jpeg = self._fetch(kf.image_url)
        fetched = time.monotonic()
        w, h = ollama.jpeg_size(jpeg)
        t0 = time.monotonic()
        answer = self.model.ask(jpeg, w, h)
        took = time.monotonic() - t0
        parsed = reply.parse_reply(answer.content, self.s.max_objects)
        cam = placement.camera_from_pb(kf.camera, w, h)
        t_ns = kf.capture_ns if kf.capture_ns and kf.capture_clock != pb.TIME_BASE_BOOT else time.time_ns()
        pixels = appearance.decode_jpeg(jpeg) if self.s.appearance else None
        if old:
            self._confirm_on_map(rid, kf.map_id, fetched)
        with self._lock:
            if old and not self._old.at(rid, kf.map_id):
                raise LeftMap(kf.map_id)
            rb = self._robot(rid)
            store = self._store_of(rb, kf.map_id)
            store.note_pose(kf.id, kf.pose.x_m, kf.pose.y_m)     # (a keyframe not submitted first: a replay, or `_requeue`)
            if rb.history is not None:
                rb.history.pose(kf.id, kf.pose.x_m, kf.pose.y_m)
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
            if old and (rb.store.map_id != kf.map_id or not self._old.at(rid, kf.map_id)):
                raise LeftMap(kf.map_id)
            for k, n in local.items():
                self._counts[k] += n

            visible = placement.visible_fn(kf.pose, kf.pan_rad, cam, occ, answer.done_reason == "length")
            rb.store.add_keyframe(sightings, t_ns, kf.id, visible)
            if rb.history is not None and rb.history.map_id == kf.map_id:
                rb.history.record(kf, cam, sightings, t_ns, occ, answer.done_reason == "length", answer.content,
                                  self.model.model)
            rb.save_ids()                   # before the objects that carry these ids are published
            self._view_ms = (self._view_ms + [t_views * 1000.0])[-200:]
            self._counts["labelled"] += 1
            self._named[kf.map_id] += 1
            self._stations_named.add((kf.map_id, kf.station_id))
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
        with self._lock:
            waiting, named = self._waiting(map_id), self._named[map_id]
        for m in slam.object_messages(map_id, revision, objects, labeller=f"{self.model.model} (robo.labeller)"):
            m.keyframes_waiting, m.keyframes_named = waiting, named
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
                self._publish_edits(rid)
            self._maybe_log_status()

    def consolidate(self) -> int:
        """Merge the objects already held that now match by the rule for sightings (merge.Store.consolidate); the
        older id survives. Returns how many objects were retired. Held for as long as the pass takes (milliseconds)."""
        retired = 0
        split = []
        with self._lock:
            self._last_consolidation = time.monotonic()
            for rid, rb in self._robots.items():
                if not rb.rebuilding:               # the store is being replaced: its pass would be thrown away
                    retired += len(rb.store.consolidate())
                    if rb.persist_splits():
                        split.append(rid)
                    rb.save_ids()
            todo = [(rid, rb.store.map_id, rb.revision, rb.store.snapshot()) for rid, rb in self._robots.items()
                    if rb.store.map_id and rb.store.tracks and rb.store.take_dirty()]
        for rid, map_id, revision, objects in todo:
            self._publish(rid, map_id, revision, objects)
        for rid in split:                           # a console can undo a split once it is told of it
            self._publish_edits(rid)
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
        return {"state": "pictures_not_sent" if self._pictures_refused else
                         "failing" if self._failing else ("rebuilding" if any(rb.rebuilding for rb in self._robots.values()) else
                                                          ("working" if self._busy else "idle")),
                "pictures_not_sent_because": self._pictures_refused,
                "model": self.model.model, "host": self.model.host, "num_ctx": self.model.num_ctx,
                "queued": len(self._queue), "last_error": self._last_error,
                "rebuilding": any(rb.rebuilding for rb in self._robots.values()),     # an operator's edit is being replayed
                "old_keyframes": {"waiting": self._old.waiting(), "given_up": self._old.given_up},     # those nobody announced
                "backlog": {"waiting": self._waiting(), "named": sum(self._named.values()),
                            "seconds_per_keyframe": secs[len(secs) // 2] if secs else None,
                            "eta_s": round(self._waiting() * secs[len(secs) // 2], 1) if secs else None},
                "counts": dict(self._counts), "refused": dict(self._refused),
                "seconds_median": secs[len(secs) // 2] if secs else None,
                "objects": sum(len(s.snapshot()) for s in stores),
                "objects_established": sum(slam.established(o) for s in stores for o in s.snapshot()),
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
