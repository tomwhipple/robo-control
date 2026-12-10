"""A run's history as the director keeps it: each decision with what was offered, what was chosen and by whom, and what
became of the leg as far as the next `ExploreCandidates` and `MapStatus` show it (a candidate's tries and stops rising).

Pure data and a little bookkeeping; the service feeds it. One `History` is one robot's current run: a new run (the
decision id not rising, another map, the run's clock going back) starts it afresh.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import robo_v1_pb2 as pb
from robo import mapcontrol
from robo.director.brief import Past

KEEP = 50                       # decisions kept; the brief shows the last few


@dataclass
class Offered:
    path_m: float
    tries: int
    stops: int


@dataclass
class Decision:
    decision_id: int
    t: float                                 # monotonic time the offer arrived
    explore_time_s: float
    offered: dict[int, Offered]              # every candidate of the offer by id (reachable or not)
    reachable: list[int]
    chosen: int = 0                          # what the director sent (candidate id; 0 = nothing, or the run's end)
    end: bool = False
    sent: bool = False
    reason: str = ""
    took_s: float = 0.0
    failure: str = ""                        # why no choice was sent: "late", "model: ...", "invalid: ...", ...
    taken: int = 0                           # the candidate the mapper says it took (MapStatus), 0 = not known
    source: int = pb.CHOICE_SOURCE_UNSPECIFIED   # who the mapper says chose (MapStatus.last_choice_source)
    outcome: str = ""                        # what the next offer shows of the leg; "" until it came


@dataclass
class History:
    map_id: str = ""
    decisions: list[Decision] = field(default_factory=list)

    @property
    def last_id(self) -> int:
        return self.decisions[-1].decision_id if self.decisions else 0

    def offer(self, msg: pb.ExploreCandidates, now: float) -> bool:
        """A new `ExploreCandidates`: settle the outcome of the decision before it, start a new run when this is not the
        next decision of the old one, then record this offer. Returns True when a new run began."""
        fresh = bool(self.decisions) and (msg.map_id != self.map_id or msg.decision_id <= self.last_id
                                          or msg.explore_time_s + 1.0 < self.decisions[-1].explore_time_s)
        if fresh:
            self.decisions = []
        self.map_id = msg.map_id
        if self.decisions:
            self._settle(self.decisions[-1], msg)
        self.decisions.append(Decision(
            msg.decision_id, now, msg.explore_time_s,
            {c.id: Offered(c.path_m, c.tries, c.stops) for c in msg.candidates},
            [c.id for c in msg.candidates if c.reachable]))
        del self.decisions[:-KEEP]
        return fresh

    @staticmethod
    def _settle(d: Decision, nxt: pb.ExploreCandidates) -> None:
        """What became of decision `d`'s leg, from the offer after it: the candidate the mapper took, its tries and stops."""
        target = d.taken or d.chosen
        if not target:
            d.outcome = "no leg to a candidate"
            return
        old = d.offered.get(target)
        new = next((c for c in nxt.candidates if c.id == target), None)
        if old is None:
            d.outcome = "not known"
        elif new is None:
            d.outcome = f"#{target} is no longer a frontier (reached, or seen over)"
        elif new.stops > old.stops:
            d.outcome = f"#{target} stopped the rover short (tried {old.tries} -> {new.tries}, stopped {old.stops} -> {new.stops})"
        elif new.tries > old.tries:
            d.outcome = f"#{target} driven, no stop, but still a frontier (tried {old.tries} -> {new.tries})"
        else:
            d.outcome = f"#{target} was not driven (tried still {old.tries})"

    def record_sent(self, decision_id: int, candidate: int, end: bool, reason: str, took_s: float) -> None:
        d = self._get(decision_id)
        if d:
            d.chosen, d.end, d.sent, d.reason, d.took_s = candidate, end, True, reason, took_s

    def record_failed(self, decision_id: int, why: str) -> None:
        d = self._get(decision_id)
        if d:
            d.failure = why

    def status(self, st: pb.MapStatus) -> None:
        """What the mapper says it did for the newest choice: the candidate and who chose."""
        d = self._get(st.last_choice_decision_id) if st.last_choice_decision_id else None
        if d:
            d.taken, d.source = st.last_choice_candidate_id, st.last_choice_source

    def _get(self, decision_id: int) -> Decision | None:
        return next((d for d in reversed(self.decisions) if d.decision_id == decision_id), None)

    def past(self, now: float, n: int) -> list[Past]:
        """The last `n` settled decisions for the brief (the offer being decided is the newest and is left out)."""
        out = []
        for d in self.decisions[:-1][-n:] if n else []:
            if d.source not in (pb.CHOICE_SOURCE_UNSPECIFIED,):
                by = mapcontrol.CHOICE_TEXT.get(d.source, "?")
            else:
                by = "director" if d.sent else ("the robot's own, no choice from the director" if d.failure else "not known")
            out.append(Past(d.decision_id, now - d.t, d.taken or d.chosen, by, d.reason if d.sent else "", d.outcome))
        return out
