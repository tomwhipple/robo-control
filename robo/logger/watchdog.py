"""The logger's watchdog for a deaf link (docs/recording.md, "A link that routes nothing"; robo-control#192).

Zenoh 1.10.2 can keep a transport that routes nothing after a reconnect race: both peers go on listing each other,
nothing more arrives, and every later reconnect is turned away. A robot with a ring announces `rec/status` every
second, so a robot that is still a peer of the logger's session but from which nothing of its record (`rec/*`) has
come for DEAF_AFTER_S is behind such a link; the recorder then reopens its bus session (robo/bus Bus.reopen), and its
catch-up fills the hole from the robot's ring.

Which peers are the robot's: Zenoh does not say which peer published a message, so a robot's peers are the ones the
session listed at every tick it was heard in the last WINDOW_S before it fell silent (its own sessions, and any that
happened to stay linked the whole time). The link is deaf only while every one of them is still listed. A robot that
is off or out of Wi-Fi leaves the list when its lease runs out (10 s) or its link closes, so it is "absent", not deaf,
and nothing is reset. A robot heard only through a router (no peers in common) is never reset for.

A reset that did not bring the robot back doubles the wait before the next (DEAF_AFTER_S, 60, 120, 240, then every
BACKOFF_MAX_S); hearing the robot again starts over. This module is the bookkeeping only, with no bus and no thread,
like catchup.py: the recorder tells it what it heard and the peers it sees, and reopens the session when told.
"""
from __future__ import annotations

import threading
from collections import deque
from dataclasses import dataclass, field

from robo import record

STATUS_PERIOD_S = 1.0       # a robot with a ring announces rec/status this often (interfaces.md §15)
LEASE_S = 10.0              # Zenoh's link lease: a robot that is gone is still listed as a peer for up to this long
DEAF_AFTER_S = 30.0         # a robot listed as a peer with nothing of its record for this long: the link is deaf.
                            # Well above the status period and the lease, so a robot that is simply gone has left the
                            # peers first; the hole it leaves (this, plus a few seconds to link again) is a sixth of
                            # the ring's record.RING_S, so the catch-up fills it with room to spare.
WINDOW_S = 20.0             # a robot's peers: those listed at every tick it was heard in its last this many seconds
BACKOFF_MAX_S = 300.0       # resets that do not help come at most this often
assert DEAF_AFTER_S + 2 * LEASE_S < record.RING_S


@dataclass
class _Robot:
    heard: float = 0.0                       # monotonic time of its last record message
    ticked: float = 0.0                      # the heard time the last tick saw
    seen: deque[tuple[float, frozenset[str]]] = field(default_factory=deque)   # (tick time, peers) while heard
    resets: int = 0                          # resets since it was last heard
    reset_at: float = 0.0                    # the last reset while it was silent


@dataclass
class Deaf:
    """A robot behind a deaf link: reset the session."""
    robot: str
    silent_s: float                          # since it was last heard (or the last reset)
    peers: frozenset[str]                    # its peers, all still listed
    resets: int                              # resets for it before this one

    def line(self) -> str:
        again = f", reset {self.resets + 1} (the earlier did not bring it back)" if self.resets else ""
        return (f"{self.robot} is still a Zenoh peer ({', '.join(sorted(p[:8] for p in self.peers))}) but nothing of "
                f"its record has arrived for {self.silent_s:.0f} s: the link routes nothing (robo-control#192); "
                f"reopening the bus session{again}")


class Watchdog:
    def __init__(self, deaf_after_s: float = DEAF_AFTER_S, window_s: float = WINDOW_S,
                 backoff_max_s: float = BACKOFF_MAX_S) -> None:
        self.deaf_after_s = deaf_after_s
        self.window_s = window_s
        self.backoff_max_s = backoff_max_s
        self.robots: dict[str, _Robot] = {}
        self.resets = 0                      # sessions reopened
        self._lock = threading.Lock()

    def heard(self, robot: str, now: float) -> None:
        """A message of robot's record arrived (any thread)."""
        with self._lock:
            r = self.robots.get(robot)
            if r is None:
                r = self.robots[robot] = _Robot()
            r.heard = now

    def bound(self, robot: str) -> float:
        r = self.robots.get(robot)
        n = r.resets if r else 0
        return min(self.deaf_after_s * 2 ** n, self.backoff_max_s)

    def peers_of(self, robot: str) -> frozenset[str]:
        r = self.robots.get(robot)
        if r is None or not r.seen:
            return frozenset()
        return frozenset.intersection(*(p for _, p in r.seen))

    def tick(self, now: float, peers: set[str]) -> tuple[list[Deaf], list[tuple[str, float]]]:
        """Once a second with the peers listed now. Returns the robots behind a deaf link (reset the session when
        there are any, and call `reset`) and the robots heard again after a reset: (robot, seconds since it)."""
        listed = frozenset(peers)
        deaf: list[Deaf] = []
        back: list[tuple[str, float]] = []
        with self._lock:
            for rid, r in self.robots.items():
                if r.heard > r.ticked:                       # heard since the last tick
                    r.ticked = r.heard
                    r.seen.append((now, listed))
                    if r.resets:
                        back.append((rid, now - r.reset_at))
                        r.resets, r.reset_at = 0, 0.0
                while r.seen and r.seen[0][0] < r.heard - self.window_s:
                    r.seen.popleft()
                silent = now - max(r.heard, r.reset_at)
                if silent < self.bound(rid):
                    continue
                own = self.peers_of(rid)
                if own and own <= listed:
                    deaf.append(Deaf(rid, silent, own, r.resets))
        return deaf, back

    def reset(self, deaf: list[Deaf], now: float) -> None:
        """The session is being reopened for `deaf`: each waits longer before the next, and no robot is judged on
        the silence the reset itself causes."""
        with self._lock:
            self.resets += 1
            names = {d.robot for d in deaf}
            for rid, r in self.robots.items():
                if rid in names:
                    r.resets += 1
                if r.heard < now:
                    r.reset_at = now
