"""Instructing the explore director: the sender's side of `DirectorInstruction` and `DirectorState` (docs/interfaces.md §11,
docs/director.md).

No Qt in here, so the Map tab, `robo.maprun` and the tests share it. `DirectorControl` builds the instructions, keeps the
newest `DirectorState` of a robot's director and says whether one is heard, and the words for what it holds.
"""
from __future__ import annotations

import time
from typing import Callable

import robo_v1_pb2 as pb
from robo.director import goal as goal_rules
from robo.director.instructions import GOAL_MAX, HINT_MAX, HINTS_MAX    # the bounds the director applies

STATE_STALE_S = 15.0           # the director publishes its state at least every 5 s: nothing for this long = no director heard

SOURCE_TEXT = {pb.GOAL_SOURCE_NONE: "none", pb.GOAL_SOURCE_CONSOLE: "console", pb.GOAL_SOURCE_FILE: "file",
               pb.GOAL_SOURCE_ARGUMENT: "argument"}


def limit_for(kind: int) -> int:
    return GOAL_MAX if kind == pb.INSTRUCTION_GOAL else HINT_MAX


def normalised(text: str) -> str:
    """What the director will use of a text: whitespace and control characters collapsed (the director does the same)."""
    return goal_rules.clean(text, None, 1 << 30)


def length_note(text: str, kind: int) -> str:
    """'' when the text fits, else what the director will do with it ("the first 400 of 612 characters will be used")."""
    n, cap = len(normalised(text)), limit_for(kind)
    return f"the first {cap} of {n} characters will be used" if n > cap else ""


def cut_note(text: str) -> str:
    """'' when the text fits both a hint and a goal, else what the director will keep of it in each."""
    n = len(normalised(text))
    if n <= HINT_MAX:
        return ""
    return f"a hint keeps the first {HINT_MAX} of {n} characters" + (f", a goal the first {GOAL_MAX}" if n > GOAL_MAX else "")


class DirectorControl:
    """One robot's director as the sender knows it. `publish(instruction)` puts a `DirectorInstruction` on the bus."""

    def __init__(self, publish: Callable[[pb.DirectorInstruction], None], sender: str = "console",
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._publish = publish
        self.sender = sender
        self._clock = clock
        self.state: pb.DirectorState | None = None
        self._rx: float | None = None
        # Rising across runs of the tool, in microseconds: two tools started in the same second never repeat an id, which
        # the director would take for a repeat and ignore.
        self._next_id = time.time_ns() // 1000

    # -- what the director says ----------------------------------------------------------------------
    def apply_state(self, msg: pb.DirectorState) -> None:
        self.state = msg
        self._rx = self._clock()

    def heard(self) -> bool:
        """A director has published its state lately."""
        return self._rx is not None and self._clock() - self._rx <= STATE_STALE_S

    # -- what is sent --------------------------------------------------------------------------------
    def _send(self, kind: int, text: str = "") -> pb.DirectorInstruction:
        self._next_id = max(self._next_id + 1, time.time_ns() // 1000)
        msg = pb.DirectorInstruction(sender=self.sender, instruction_id=self._next_id, kind=kind, text=text)
        self._publish(msg)
        return msg

    def set_goal(self, text: str) -> pb.DirectorInstruction | None:
        """The goal is now `text`. None (nothing sent) when there is no text."""
        text = normalised(text)
        return self._send(pb.INSTRUCTION_GOAL, text) if text else None

    def add_hint(self, text: str) -> pb.DirectorInstruction | None:
        text = normalised(text)
        return self._send(pb.INSTRUCTION_HINT, text) if text else None

    def clear(self) -> pb.DirectorInstruction:
        return self._send(pb.INSTRUCTION_CLEAR)

    def enter_kind(self) -> int:
        """What Enter in the text field does: set the goal when the director holds none (from any source), else add a hint
        (the less surprising of the two: the text is never lost to a goal that was already there)."""
        return pb.INSTRUCTION_HINT if self.state is not None and self.state.goal else pb.INSTRUCTION_GOAL

    # -- words ---------------------------------------------------------------------------------------
    def goal_text(self) -> str:
        return goal_line(self.state) if self.heard() and self.state is not None else "no director heard"

    def hints_text(self) -> str:
        return hints_line(self.state) if self.heard() and self.state is not None else ""


def goal_line(s: pb.DirectorState) -> str:
    """"goal (console, tw@mac): Find the bedroom" / "goal (file): ..." / "no goal"; after a console goal, what a Clear returns to."""
    if not s.goal:
        return "no goal"
    src = SOURCE_TEXT.get(s.goal_source, "?")
    who = f", {s.goal_sender}" if s.goal_source == pb.GOAL_SOURCE_CONSOLE and s.goal_sender else ""
    text = f"goal ({src}{who}): {s.goal}"
    if s.goal_source == pb.GOAL_SOURCE_CONSOLE and s.fallback_goal:
        text += f"  [Clear returns to the {SOURCE_TEXT.get(s.fallback_source, '?')} goal: {s.fallback_goal}]"
    return text


def hints_line(s: pb.DirectorState) -> str:
    if not s.hints:
        return ""
    return f"hints ({len(s.hints)}), newest last: " + "; ".join(
        f"({i}) {h.text}" + (f" [{h.sender}]" if h.sender else "") for i, h in enumerate(s.hints, 1))


def state_lines(s: pb.DirectorState) -> list[str]:
    """Every line of what the director holds, for `maprun status`: who, the goal, the hints, the newest instruction."""
    lines = [f"director: {s.director or '?'}" + (f", map {s.map_id}" if s.map_id else ""), goal_line(s)]
    if s.hints:
        lines += [hints_line(s)]
    if s.last_instruction:
        lines.append(f"last instruction: {s.last_instruction}")
    if s.last_error:
        lines.append(f"last error: {s.last_error}")
    return lines
