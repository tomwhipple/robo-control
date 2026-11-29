"""How regular the console's command tick is: the intervals between ticks over the last few seconds.

The 20 Hz Intent loop runs on a GUI timer, and an operating system may slow the timers of a window that
is hidden, minimised or covered (macOS App Nap). `TickStats` keeps the recent intervals so the window can
show them; `TickLog` writes one line a second for a measurement (`ROBO_TICK_LOG=<file>`).
"""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass
from typing import TextIO


@dataclass
class TickSummary:
    count: int = 0
    mean_ms: float = 0.0
    worst_ms: float = 0.0
    late: int = 0          # intervals longer than 1.5 nominal periods


class TickStats:
    def __init__(self, nominal_s: float, window_s: float = 5.0) -> None:
        self.nominal_s, self.window_s = nominal_s, window_s
        self._intervals: deque[tuple[float, float]] = deque()   # (when it ended, how long it was)
        self._last: float | None = None

    def note(self, now: float) -> float | None:
        """A tick at `now` (monotonic seconds); returns the interval since the previous one."""
        interval = None if self._last is None else now - self._last
        self._last = now
        if interval is not None:
            self._intervals.append((now, interval))
        self._trim(now)
        return interval

    def _trim(self, now: float) -> None:
        while self._intervals and now - self._intervals[0][0] > self.window_s:
            self._intervals.popleft()

    def summary(self, now: float) -> TickSummary:
        """The window ending at `now`. A tick that is overdue right now counts as an interval so far, so a
        stalled loop shows as its worst case growing rather than as old, good numbers."""
        self._trim(now)
        values = [i for _, i in self._intervals]
        if self._last is not None and now - self._last > 1.5 * self.nominal_s:
            values.append(now - self._last)
        if not values:
            return TickSummary()
        return TickSummary(len(values), 1000 * sum(values) / len(values), 1000 * max(values),
                           sum(1 for v in values if v > 1.5 * self.nominal_s))


class TickLog:
    """One CSV line per second of ticks: UTC time, window state, holding control, pad bound, ticks, mean
    and worst interval in ms, and a free note. Written from the tick itself, so a stall shows as one line
    with a large worst interval once the loop runs again."""

    HEADER = "utc,window,holding,pad,ticks,mean_ms,worst_ms,note\n"

    def __init__(self, out: TextIO, period_s: float = 1.0) -> None:
        self.out, self.period_s = out, period_s
        self._start: float | None = None
        self._n, self._sum, self._worst = 0, 0.0, 0.0
        if out.tell() == 0:
            out.write(self.HEADER)

    def note(self, now: float, interval: float | None, window: str, holding: bool, pad: bool, note: str = "") -> None:
        if self._start is None:
            self._start = now
        if interval is not None:
            self._n, self._sum, self._worst = self._n + 1, self._sum + interval, max(self._worst, interval)
        if now - self._start >= self.period_s and self._n:
            stamp = time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime())
            self.out.write(f"{stamp},{window},{int(holding)},{int(pad)},{self._n},"
                           f"{1000 * self._sum / self._n:.2f},{1000 * self._worst:.2f},{note}\n")
            self.out.flush()
            self._start, self._n, self._sum, self._worst = now, 0, 0.0, 0.0

    def close(self) -> None:
        self.out.close()
