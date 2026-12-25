"""The keyframes of the map a robot is on that this labeller has no record of (docs/labeller.md, "Keyframes nobody announced";
rover-bot#164): taken before a restart, or in a map this one was joined from, and never labelled.

The station graph names them, and the mapper tells of them when asked (a query on `map/keyframe`, docs/interfaces.md §9). This
is the account of them, apart from the queue of live keyframes: what is missing, when the mapper may be asked again, what it
told of and is still to be labelled, and what is not worth another try. It has no thread, no lock and no bus: the service
calls it with its own lock held.
"""
from __future__ import annotations

import collections
import time
from dataclasses import dataclass
from typing import Callable, Iterable

import robo_v1_pb2 as pb
from robo.labeller import placement

FRESH_S = 10.0             # a picture is fetched only while a status no older than this names its map (the rover sends one a second)
RETRY_MAX = 60             # the wait before another try doubles from `retry_s`, up to this many times it
UNTOLD_MAX = 3             # answers that leave out a keyframe the graph names, before it is given up (an answer can be cut short)


@dataclass
class Old:
    kf: pb.Keyframe
    tries: int = 0                  # failures that were this keyframe's own
    fails: int = 0                  # times it was put back, whatever the reason: it goes behind those with fewer
    due: float = 0.0                # not before (monotonic)
    labelled_then: int | None = None       # keyframes labelled when the model last failed on it


class OldKeyframes:
    def __init__(self, tries: int, reask_s: float, retry_s: float, clock: Callable[[], float] = time.monotonic) -> None:
        self.tries, self.reask_s, self.retry_s, self.clock = tries, reask_s, retry_s, clock
        self.where: dict[str, tuple[str, float]] = {}            # robot -> (the map it is on, when that was last heard)
        self.named: dict[str, tuple[str, frozenset[int], frozenset[int]]] = {}   # robot -> (map, its graph's ids, those in the history then)
        self.todo: dict[str, dict[int, Old]] = {}                # robot -> what the mapper told of, all of the map it is on
        self.settled: dict[tuple[str, str], set[int]] = collections.defaultdict(set)   # (robot, map) -> labelled or given up
        self.given_up = 0
        self._untold: collections.Counter = collections.Counter()
        self._asked_at: dict[tuple[str, str], float] = {}

    # -- where the robot is ------------------------------------------------------------------------------
    def heard(self, rid: str, map_id: str) -> int:
        """The robot is on `map_id` now. What waits of another map is dropped: the robot serves its map's pictures only, by id.
        Returns how many that were."""
        before = self.where.get(rid)
        self.where[rid] = (map_id, self.clock())
        return len(self.todo.pop(rid, {})) if before is not None and before[0] != map_id else 0

    def at(self, rid: str, map_id: str) -> bool:
        return self.where.get(rid, ("", 0.0))[0] == map_id

    def fresh(self, rid: str, map_id: str) -> bool:
        return self.at(rid, map_id) and self.clock() - self.where[rid][1] <= FRESH_S

    # -- what is missing ---------------------------------------------------------------------------------
    def missing(self, rid: str, accounted: set[int]) -> set[int]:
        """The ids the graph names that are neither accounted for (labelled, queued, being labelled), settled, nor told of."""
        map_id, ids, kept = self.named[rid]
        return ids - kept - accounted - self.settled[rid, map_id] - self.todo.get(rid, {}).keys()

    def ask_due(self, rid: str, accounted: set[int]) -> bool:
        map_id = self.named[rid][0]
        return (self.clock() - self._asked_at.get((rid, map_id), float("-inf")) >= self.reask_s
                and bool(self.missing(rid, accounted)))

    def asked(self, rid: str, map_id: str) -> bool:
        """The mapper is asked now; whether it is the first time for this map."""
        first = (rid, map_id) not in self._asked_at
        self._asked_at[rid, map_id] = self.clock()
        return first

    def told(self, rid: str, answer: Iterable[pb.Keyframe], accounted: set[int]) -> tuple[int, int]:
        """Take the missing ones of an answer; returns (to be labelled, given up)."""
        map_id = self.named[rid][0]
        by_id = {kf.id: kf for kf in answer if kf.map_id == map_id}
        if not by_id:
            return 0, 0
        took = gave_up = 0
        for i in self.missing(rid, accounted):
            kf = by_id.get(i)
            if kf is None:
                self._untold[rid, map_id, i] += 1
                if self._untold[rid, map_id, i] < UNTOLD_MAX:
                    continue
            elif placement.camera_valid(kf.camera) and kf.image_url and kf.HasField("pose"):
                self.todo.setdefault(rid, {})[i] = Old(kf)
                took += 1
                continue
            self.settled[rid, map_id].add(i)
            gave_up += 1
        self.given_up += gave_up
        return took, gave_up

    # -- one after the other -----------------------------------------------------------------------------
    def next(self, rid: str, stations_named: set[tuple[str, int]]) -> Old | None:
        """The one to label next: one that has failed least; of those, one of a station with nothing named yet; else the first."""
        now = self.clock()
        return min((o for o in self.todo.get(rid, {}).values() if o.due <= now), default=None,
                   key=lambda o: (o.fails, (o.kf.map_id, o.kf.station_id) in stations_named, o.kf.id))

    def take(self, rid: str, kf_id: int) -> None:
        self.todo.get(rid, {}).pop(kf_id, None)

    def settle(self, rid: str, o: Old) -> None:
        self.settled[rid, o.kf.map_id].add(o.kf.id)

    def put_back(self, rid: str, o: Old, failed: bool) -> bool:
        """`o` was not labelled: it waits again, after the others, unless the robot has left its map or (`failed`: the
        keyframe's own failure) it has had its tries. False when it was given up for good."""
        if failed:
            o.tries += 1
            if o.tries >= self.tries:
                self.settle(rid, o)
                self.given_up += 1
                return False
        if self.at(rid, o.kf.map_id):
            o.due = self.clock() + self.retry_s * min(2 ** min(o.fails, 30), RETRY_MAX)
            o.fails += 1
            self.todo.setdefault(rid, {})[o.kf.id] = o
        return True

    def waiting(self, map_id: str | None = None) -> int:
        return sum(map_id is None or o.kf.map_id == map_id for t in self.todo.values() for o in t.values())
