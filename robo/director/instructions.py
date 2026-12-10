"""What an operator has told the director from a console or the command line (docs/director.md, "Instructions").

A `DirectorInstruction` is a goal (replaces the console's goal), a hint (one more, to the goal in force) or a clear (drops
the console's goal and the hints). They are per robot. The book here is pure: no bus, no model, so the rules (bounds,
precedence, what a new map does, what survives a restart) are tested on their own.

Precedence of the goal: the console's goal, else the goal file, else the `--goal` argument, else none (goal.py has the last
two). The console's goal and the hints are kept in a state file, written whenever they change, so a restart of the
service in the middle of a session loses nothing. A new map keeps the goal (what the operator wants from the session)
and drops the hints (they were about the place the old map described).
"""
from __future__ import annotations

import collections
import json
import os
import sys
import tempfile
import threading
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Callable

import robo_v1_pb2 as pb
from robo.director import goal as goal_mod

GOAL_MAX = goal_mod.GOAL_MAX         # 400 characters
HINT_MAX = 200
HINTS_MAX = 6
SENDER_MAX = 80
SEEN_MAX = 256                        # (sender, id) pairs remembered, to recognise a repeat
STATE_VERSION = 1

KIND_TEXT = {pb.INSTRUCTION_GOAL: "goal", pb.INSTRUCTION_HINT: "hint", pb.INSTRUCTION_CLEAR: "clear"}


def default_file(ns: str | None = None) -> str:
    """`$XDG_STATE_HOME/robo-control/director-<ns>.json` (default `~/.local/state/...`), one file for all robots of a namespace."""
    ns = ns or os.environ.get("ROBO_NS") or "robo"
    base = os.environ.get("XDG_STATE_HOME") or str(Path.home() / ".local" / "state")
    return str(Path(base) / "robo-control" / f"director-{ns}.json")


@dataclass
class Hint:
    text: str
    sender: str = ""
    time_ns: int = 0


@dataclass
class Held:
    """What one robot's operator has told the director."""
    goal: str = ""                    # the console's goal; "" = none (the file's or the argument's applies)
    goal_sender: str = ""
    hints: list[Hint] = field(default_factory=list)
    map_id: str = ""                  # the map the hints belong to ("" until one has been seen)
    last: str = ""                    # the newest instruction taken, in words

    def copy(self) -> "Held":
        return Held(self.goal, self.goal_sender, [Hint(h.text, h.sender, h.time_ns) for h in self.hints], self.map_id,
                    self.last)


class InstructionBook:
    """The instructions of every robot, with the state file. Thread safe (bus callbacks and the worker share it)."""

    def __init__(self, path: str | None = None, log: Callable[[str], None] | None = None,
                 clock_ns: Callable[[], int] = time.time_ns) -> None:
        self.path = path or None
        self.log = log or (lambda t: print(f"director: {t}", file=sys.stderr, flush=True))
        self._clock_ns = clock_ns
        self._lock = threading.Lock()
        self._held: dict[str, Held] = {}
        self._seen: collections.OrderedDict[tuple[str, int], None] = collections.OrderedDict()
        self._save_error = ""
        self._load()

    # -- the state file ----------------------------------------------------------------------------------
    def _load(self) -> None:
        if not self.path:
            return
        try:
            with open(self.path, "r", encoding="utf-8") as f:
                data = json.load(f)
        except FileNotFoundError:
            return
        except (OSError, ValueError) as e:
            self.log(f"state file {self.path} not usable, starting without it: {e}")
            return
        robots = data.get("robots") if isinstance(data, dict) and data.get("version") == STATE_VERSION else None
        if not isinstance(robots, dict):
            self.log(f"state file {self.path} is not a version {STATE_VERSION} state file, ignored")
            return
        for rid, raw in robots.items():
            try:
                hints = [Hint(goal_mod.clean(h["text"], None, HINT_MAX), clean_sender(h.get("sender", "")), int(h.get("time_ns", 0)))
                         for h in raw.get("hints", []) if isinstance(h, dict) and isinstance(h.get("text"), str)]
                held = Held(goal_mod.clean(raw.get("goal", ""), None, GOAL_MAX), clean_sender(raw.get("goal_sender", "")),
                            [h for h in hints if h.text][-HINTS_MAX:], str(raw.get("map_id", ""))[:128],
                            goal_mod.clean(raw.get("last", ""), None, 200))
            except (AttributeError, TypeError, ValueError, KeyError):
                self.log(f"state file: the entry for {str(rid)[:40]!r} is not usable, dropped")
                continue
            if held.goal or held.hints or held.map_id:
                self._held[str(rid)] = held
                self.log(f"restored for {rid}: goal {held.goal!r}, {len(held.hints)} hint(s), map {held.map_id!r}")

    def _save(self) -> None:
        """Written whole to a temporary file and renamed over the old one: a crash never leaves half a file."""
        if not self.path:
            return
        data = {"version": STATE_VERSION, "robots": {rid: asdict(h) for rid, h in self._held.items() if h.goal or h.hints or h.map_id}}
        tmp = None
        try:
            directory = os.path.dirname(self.path) or "."
            os.makedirs(directory, exist_ok=True)
            fd, tmp = tempfile.mkstemp(prefix=".director-", suffix=".tmp", dir=directory)
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=1, sort_keys=True)
            os.replace(tmp, self.path)
            tmp = None
            self._save_error = ""
        except OSError as e:
            if str(e) != self._save_error:        # said once, not at every change
                self.log(f"state file {self.path} not written (instructions are held in memory only): {e}")
            self._save_error = str(e)
        finally:
            if tmp:
                try:
                    os.unlink(tmp)
                except OSError:
                    pass

    # -- reading -----------------------------------------------------------------------------------------
    def held(self, rid: str) -> Held:
        """A copy of what is held for the robot (empty when nothing)."""
        with self._lock:
            return self._held.get(rid, Held()).copy()

    # -- taking an instruction ---------------------------------------------------------------------------
    def apply(self, rid: str, msg: pb.DirectorInstruction) -> str:
        """Takes one instruction for robot `rid`. Returns "" when it was taken, else why not (a repeat, an empty text, an
        unknown kind); either way the log says what came and from whom."""
        sender = clean_sender(msg.sender) or "unknown"
        kind = KIND_TEXT.get(msg.kind)
        with self._lock:
            if msg.instruction_id:
                key = (sender, msg.instruction_id)
                if key in self._seen:
                    self.log(f"instruction {msg.instruction_id} from {sender} for {rid} repeated, ignored")
                    return "repeat"
                self._seen[key] = None
                while len(self._seen) > SEEN_MAX:
                    self._seen.popitem(last=False)
            if kind is None:
                self.log(f"instruction from {sender} for {rid}: kind {msg.kind} is not known, ignored")
                return "unknown kind"
            now = self._clock_ns()
            held = self._held.setdefault(rid, Held())
            stamp = time.strftime("%H:%M:%S", time.localtime(now / 1e9))
            if msg.kind == pb.INSTRUCTION_CLEAR:
                held.goal, held.goal_sender, held.hints = "", "", []
                held.last = f"clear from {sender}, {stamp}"
                self.log(f"instruction CLEAR from {sender} for {rid}: goal and hints dropped")
            else:
                limit, what = (GOAL_MAX, "goal") if msg.kind == pb.INSTRUCTION_GOAL else (HINT_MAX, "hint")
                text = goal_mod.clean(msg.text, self.log, limit, what)
                if not text:
                    self.log(f"instruction {what.upper()} from {sender} for {rid}: no text, ignored")
                    return "no text"
                self.log(f"instruction {what.upper()} from {sender} for {rid}: {text!r}")
                if msg.kind == pb.INSTRUCTION_GOAL:
                    held.goal, held.goal_sender = text, sender
                else:
                    held.hints.append(Hint(text, sender, now))
                    while len(held.hints) > HINTS_MAX:
                        dropped = held.hints.pop(0)
                        self.log(f"more than {HINTS_MAX} hints for {rid}: the oldest dropped: {dropped.text!r}")
                held.last = f"{what} from {sender}, {stamp}"
            self._save()
            return ""

    def note_map(self, rid: str, map_id: str) -> bool:
        """The robot's mapper says it is on `map_id`. The first one seen is adopted (hints given before it belong to it); a
        different one drops the hints and keeps the goal. True when hints were dropped."""
        if not map_id:
            return False
        with self._lock:
            held = self._held.get(rid)
            if held is None:
                self._held[rid] = Held(map_id=map_id)       # remembered, so a restart does not take the same map for a new one
                self._save()
                return False
            if held.map_id == map_id:
                return False
            old, held.map_id = held.map_id, map_id
            dropped = bool(held.hints) and bool(old)
            if dropped:
                self.log(f"{rid} is on map {map_id!r} (was {old!r}): {len(held.hints)} hint(s) dropped, goal kept")
                held.hints = []
                held.last = f"hints dropped for a new map, {time.strftime('%H:%M:%S', time.localtime(self._clock_ns() / 1e9))}"
            self._save()
            return dropped


def clean_sender(text: str | None) -> str:
    return goal_mod.clean(text, None, SENDER_MAX)
