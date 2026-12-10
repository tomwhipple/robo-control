"""The operator's goal for a run: free text the brief gives the model as a preference among the offered candidates.

Sources, in order of precedence: a goal file (re-read whenever its size or modification time changes, so the goal can
be changed during a run without a restart; an empty or missing file means no goal from the file), then the `--goal` /
`$ROBO_DIRECTOR_GOAL` text, then none (the brief is then exactly what it is without this feature). docs/director.md.
"""
from __future__ import annotations

import os
import re
import sys
import threading
from dataclasses import dataclass
from pathlib import Path

GOAL_MAX = 400
_CONTROL = re.compile(r"[\x00-\x1f\x7f-\x9f  ]+")


def clean(text: str | None, log=None, limit: int = GOAL_MAX, what: str = "goal") -> str:
    """Control characters and newlines collapsed to single spaces, stripped, cut at `limit` characters (GOAL_MAX for a goal;
    with a note to `log`). Also what a hint, a sender's name and the like go through (instructions.py)."""
    out = " ".join(_CONTROL.sub(" ", text or "").split())
    if len(out) > limit:
        if log:
            log(f"{what} is {len(out)} characters; using the first {limit}")
        out = out[:limit].rstrip()
    return out


def default_file(ns: str | None = None) -> str:
    ns = ns or os.environ.get("ROBO_NS") or "robo"
    return str(Path.home() / ".config" / "robo-control" / f"director-goal-{ns}.txt")


@dataclass
class Goal:
    text: str = ""
    source: str = "none"          # "file", "argument" or "none"


class GoalSource:
    """What the operator wants, now. `current()` is cheap (one stat) and is called for every decision."""

    def __init__(self, path: str | None = None, arg: str | None = None, log=None) -> None:
        self.path = path
        self.log = log or (lambda t: print(f"director: {t}", file=sys.stderr, flush=True))
        self.arg = clean(arg, self.log)
        self._lock = threading.Lock()
        self._sig: tuple[int, int] | None = None
        self._file_text = ""
        self._last = Goal()

    def _read(self) -> str:
        if not self.path:
            return ""
        try:
            st = os.stat(self.path)
            sig = (st.st_mtime_ns, st.st_size)
        except OSError:
            sig = None
        if sig == self._sig:
            return self._file_text
        self._sig = sig
        text = ""
        if sig is not None:
            try:
                with open(self.path, "r", encoding="utf-8", errors="replace") as f:
                    text = clean(f.read(64 * 1024), self.log)
            except OSError as e:
                self.log(f"goal file {self.path}: {e}")
        self._file_text = text
        return text

    def current(self) -> Goal:
        with self._lock:
            file_text = self._read()
            if file_text:
                g = Goal(file_text, "file")
            elif self.arg:
                g = Goal(self.arg, "argument")
            else:
                g = Goal()
            if g != self._last:
                self.log(f"goal now ({g.source}): {g.text!r}" if g.text else "goal now: none")
                self._last = g
            return g
