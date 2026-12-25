"""The frontiers an exploring robot offered, as a console or an agent remembers them (robo-control#124). No Qt, no bus.

A frontier is a stretch of the edge between known free floor and unknown. The robot's mapper numbers them (a frontier
within 0.5 m of a known one keeps its id; ids rise and are never reused within a run; they restart with each run) and
offers up to 12 of them before each choice (`ExploreCandidates`, docs/interfaces.md section 11); the director answers with
an `ExploreChoice` and says why, in words that name frontiers by number ("Frontier #12 is the furthest ..."). The
`FrontierBoard` is what lets a person (the Map tab draws it) or an agent (`maprun status --frontiers` prints it) find
"#12" again.

What it keeps, and the rules:

* The newest offer is the picture: its frontiers are "current". An offer with a higher decision id replaces the set; one
  with the same id (sent again) refreshes it.
* A frontier offered at an earlier decision and not in the newest offer is remembered by id with the decision that last
  offered it ("earlier"): a frontier mentioned five decisions ago can still be found. At most `MAX_KEPT` are kept (the
  longest unseen go first). A frontier offered again becomes current again.
* Everything is dropped when the run is not the same one: a decision id lower than the newest (ids restart with a run), the
  run's clock running backwards, a new map (a different `map_id` in an offer or in the status), or the status going to
  EXPLORING from another state (a new run began).
* When the run ends (status ENDED or IDLE) nothing is cleared, but `run_over` is set: a view fades what it draws.
* The chosen frontier of the current decision is the one the robot took, from the status when it names this decision,
  else the director's `ExploreChoice` for it, else (an offer for information: the on-board rule chooses) the robot's own pick.
"""
from __future__ import annotations

from dataclasses import dataclass

import robo_v1_pb2 as pb

MAX_KEPT = 80          # frontiers remembered at once (current and earlier)
MAX_CHOICES = 60       # ExploreChoices kept, by decision id

# The state of a frontier on the board.
CURRENT, EARLIER = "current", "earlier"


@dataclass
class Frontier:
    cand: pb.ExploreCandidate     # as last offered
    first_seen: int               # the decision that first offered it (in this console's memory)
    last_seen: int                # the decision that last offered it
    offers: int = 1               # how many decisions offered it

    @property
    def id(self) -> int:
        return self.cand.id


class FrontierBoard:
    def __init__(self) -> None:
        self.reset("")

    def reset(self, map_id: str) -> None:
        """Forget everything (a new run or a new map)."""
        self.map_id = map_id
        self.decision = 0                         # the newest decision id heard in this run
        self.informational = False                # the newest offer was for information (the robot did not wait)
        self.wait_s = 0.0
        self.pose: pb.Pose2D | None = None        # the robot when it made the newest offer; None: not said
        self.explore_time_s = 0.0
        self.seen: dict[int, Frontier] = {}
        self.choices: dict[int, pb.ExploreChoice] = {}
        self.run_over = False
        self.state = pb.EXPLORE_STATE_UNSPECIFIED     # the last status's state
        self.status: pb.MapStatus | None = None

    # -- messages in -------------------------------------------------------------------------------------
    def apply_candidates(self, msg: pb.ExploreCandidates) -> bool:
        """An offer. True when it changed what the board holds (False for a decision older than the newest heard
        in a run that is the same, which cannot happen on an ordered bus: it is ignored)."""
        new_run = (msg.decision_id < self.decision or (self.decision and msg.explore_time_s + 1.0 < self.explore_time_s))
        if (msg.map_id and self.map_id and msg.map_id != self.map_id) or new_run:
            self.reset(msg.map_id or self.map_id)
        elif msg.map_id and not self.map_id:
            self.map_id = msg.map_id
        self.decision = msg.decision_id
        self.informational = bool(getattr(msg, "for_information", False)) or msg.wait_s <= 0
        self.wait_s = msg.wait_s
        self.pose = None
        if msg.HasField("pose"):
            self.pose = pb.Pose2D()
            self.pose.CopyFrom(msg.pose)
        self.explore_time_s = msg.explore_time_s
        self.run_over = False
        for c in msg.candidates:
            old = self.seen.get(c.id)
            f = Frontier(pb.ExploreCandidate(), old.first_seen if old else msg.decision_id, msg.decision_id,
                         (old.offers + 1 if old and old.last_seen != msg.decision_id else old.offers if old else 1))
            f.cand.CopyFrom(c)
            self.seen[c.id] = f
        while len(self.seen) > MAX_KEPT:         # the longest unseen, lowest id first
            drop = min(self.seen.values(), key=lambda f: (f.last_seen, f.id))
            if drop.last_seen == self.decision:
                break
            del self.seen[drop.id]
        return True

    def apply_choice(self, msg: pb.ExploreChoice) -> None:
        if msg.map_id and self.map_id and msg.map_id != self.map_id:
            return
        self.choices[msg.decision_id] = msg
        while len(self.choices) > MAX_CHOICES:
            del self.choices[min(self.choices)]

    def apply_status(self, msg: pb.MapStatus) -> None:
        """The mapper's status: a new run or map clears the board, the end of a run sets `run_over`."""
        if msg.map_id and self.map_id and msg.map_id != self.map_id:
            self.reset(msg.map_id)
        elif msg.map_id and not self.map_id:
            self.map_id = msg.map_id
        was = self.state
        if msg.explore_state == pb.EXPLORE_EXPLORING and was not in (pb.EXPLORE_EXPLORING, pb.EXPLORE_STATE_UNSPECIFIED):
            self.reset(self.map_id)                    # a run began after one ended: its ids start again
        self.state = msg.explore_state
        self.status = msg
        if msg.explore_state in (pb.EXPLORE_ENDED, pb.EXPLORE_IDLE):
            self.run_over = True
        elif msg.explore_state == pb.EXPLORE_EXPLORING:
            self.run_over = False

    # -- what is held ------------------------------------------------------------------------------------
    def __len__(self) -> int:
        return len(self.seen)

    def current(self) -> list[Frontier]:
        """The frontiers of the newest offer, by id."""
        return sorted((f for f in self.seen.values() if f.last_seen == self.decision), key=lambda f: f.id)

    def earlier(self) -> list[Frontier]:
        """Offered before and not in the newest offer: the newest-seen first."""
        return sorted((f for f in self.seen.values() if f.last_seen != self.decision), key=lambda f: (-f.last_seen, f.id))

    def get(self, fid: int) -> Frontier | None:
        return self.seen.get(fid)

    def is_current(self, f: Frontier) -> bool:
        return f.last_seen == self.decision

    def choice(self) -> pb.ExploreChoice | None:
        """The director's ExploreChoice for the newest decision, if it has come."""
        return self.choices.get(self.decision) if self.decision else None

    def chosen_id(self) -> int:
        """The frontier the robot took (or, before it has said, the director named) at the newest decision; 0 for none."""
        cur = {f.id for f in self.current()}
        s = self.status
        if s is not None and self.decision and s.last_choice_decision_id == self.decision and not self.informational:
            return s.last_choice_candidate_id if s.last_choice_candidate_id in cur else 0
        ch = self.choice()
        if ch is not None and not ch.end and ch.candidate_id in cur:
            return ch.candidate_id
        if self.informational:                       # the robot's own rule chose, and the offer says which
            for f in self.current():
                if f.cand.own_choice:
                    return f.id
        return 0

    def own_id(self) -> int:
        """The frontier the robot's own rule would take at the newest decision (0: none marked)."""
        for f in self.current():
            if f.cand.own_choice:
                return f.id
        return 0

    def who(self) -> str:
        """Who made the newest decision's choice, in words ('' when not known yet)."""
        s = self.status
        if self.informational:
            return "the robot's own rule"
        if s is not None and self.decision and s.last_choice_decision_id == self.decision:
            ch = self.choice()
            if s.last_choice_source == pb.CHOICE_DIRECTOR and ch is not None and ch.director:
                return "director " + ch.director
            return {pb.CHOICE_DIRECTOR: "the director", pb.CHOICE_ONBOARD: "the robot's own rule",
                    pb.CHOICE_ONBOARD_LATE: "the robot's own rule (the director was late)",
                    pb.CHOICE_ONBOARD_INVALID: "the robot's own rule (the director's choice was not usable)",
                    pb.CHOICE_ONBOARD_NONE_HEARD: "the robot's own rule (no director heard)"}.get(s.last_choice_source, "")
        ch = self.choice()
        return ("director " + ch.director) if ch is not None and ch.director else ("the director" if ch is not None else "")

    def reason(self, fid: int) -> str:
        """The words the choice of this frontier came with: at the newest decision, else at an earlier decision that took it."""
        ch = self.choice()
        s = self.status
        if fid and fid == self.chosen_id():
            if ch is not None and ch.candidate_id == fid and ch.reason:
                return ch.reason
            if s is not None and s.last_choice_candidate_id == fid and s.last_choice_reason and \
                    (self.informational or s.last_choice_decision_id == self.decision):
                return s.last_choice_reason
            return ""
        f = self.seen.get(fid)
        if f is not None:                           # taken at an earlier decision: the director's own words
            for d in sorted(self.choices, reverse=True):
                c = self.choices[d]
                if c.candidate_id == fid and not c.end and c.reason and d != self.decision:
                    return f"chosen at decision {d}: {c.reason}"
        return ""

    # -- words -------------------------------------------------------------------------------------------
    def describe(self, fid: int) -> str:
        """Everything about one frontier, in lines (the Map tab's tooltip, `maprun status --frontiers`'s hint)."""
        f = self.seen.get(fid)
        if f is None:
            return f"frontier #{fid}: not known"
        c = f.cand
        if self.is_current(f):
            when = f"offered at decision {self.decision}" + (" (for information)" if self.informational else "")
        else:
            when = f"offered at decision {f.last_seen}, not since ({self.decision - f.last_seen} decisions ago)"
        if self.run_over:
            when += "; the run is over"
        lines = [f"Frontier #{c.id}: {when}",
                 "way " + (f"{c.path_m:.1f} m" if c.reachable and c.path_m > 0 else "none found (not reachable)")
                 + f", edge {c.size_m:.1f} m, unseen floor " + (f"{c.unknown_m2:.1f} m2" if c.unknown_m2 > 0 else "not estimated"),
                 f"tried {c.tries}, stopped short {c.stops}; at x {c.x_m:.2f} y {c.y_m:.2f}"]
        if self.is_current(f):
            if fid == self.chosen_id():
                who = self.who()
                lines.append("chosen for this leg" + (f" by {who}" if who else ""))
                why = self.reason(fid)
                if why:
                    lines.append(why)
            elif c.own_choice:
                lines.append("the robot's own pick (not the one taken)" if self.chosen_id() else "the robot's own pick")
        else:
            why = self.reason(fid)
            if why:
                lines.append(why)
        return "\n".join(lines)

    def lines(self) -> list[str]:
        """The board as text, for agents: a header, one line for each current frontier, then the earlier ones."""
        if not self.decision:
            return ["frontiers: none offered yet in this run (the mapper offers them at each decision: a run with an external "
                    "director always, an on-board one when it publishes them for information)"]
        cur, earlier = self.current(), self.earlier()
        mode = "for information" if self.informational else f"waits {self.wait_s:g} s for a choice"
        head = f"frontiers at decision {self.decision} ({mode}), {len(cur)} offered"
        if self.pose is not None:
            head += f", robot at x {self.pose.x_m:.2f} y {self.pose.y_m:.2f}"
        if self.run_over:
            head += ", the run is over"
        out = [head]
        taken, own = self.chosen_id(), self.own_id()
        for f in cur:
            c = f.cand
            tags = []
            if f.id == taken:
                tags.append("CHOSEN")
            if c.own_choice:
                tags.append("own pick")
            if not c.reachable:
                tags.append("no way")
            out.append(f"  #{c.id:<4} x {c.x_m:6.2f} y {c.y_m:6.2f}  way {c.path_m:5.1f} m  edge {c.size_m:4.1f} m  "
                       f"unseen {c.unknown_m2:4.1f} m2  tried {c.tries} stopped {c.stops}" + ("  " + ", ".join(tags) if tags else ""))
        if taken:
            who, why = self.who(), self.reason(taken)
            out.append(f"  chosen #{taken}" + (f" by {who}" if who else "") + (f": {why}" if why else "")
                       + (f" (the robot's own pick was #{own})" if own and own != taken else ""))
        elif self.decision and not self.informational:
            out.append("  no choice yet for this decision")
        if earlier:
            out.append("  offered earlier, not now: " + ", ".join(f"#{f.id} (decision {f.last_seen})" for f in earlier))
        return out
