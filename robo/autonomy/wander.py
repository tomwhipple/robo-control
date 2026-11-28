"""Wander: drive around a room without hitting things, closed-loop on the pan-mounted range sensor.

    python -m robo.autonomy.wander --robot rover [--for SECONDS] [--speed 0.35] [--turn 0.45]

States (docs/autonomy.md): SCAN (stopped, the head steps across its range) -> TURN (pivot until the
forward range is as open as the chosen opening, then check either side) -> CRUISE (straight ahead, the
head sweeping +-30 deg) -> SCAN when something in the forward arc comes within the stop distance;
ESCAPE (back up a little) when boxed in, when the firmware's stand-off refuses forward motion, or when
the ranges stop changing while driving (stuck on something the sensor does not see).

The rover has no odometry: nothing here assumes how far a command drives or turns. Every transition is
decided on range readings; the only timed moves are the short ESCAPE reverse and the limits that end a
state that is getting nowhere. The head's range comes from the robot description (it need not be
symmetric): what the head cannot look at, the body turns to see.
"""
from __future__ import annotations

import math
import statistics
import sys
from collections import Counter, deque
from dataclasses import dataclass, fields
from typing import Any

from robo.autonomy.behaviour import Behaviour, Observation, Setpoint

CRUISE, SCAN, TURN, ESCAPE = "CRUISE", "SCAN", "TURN", "ESCAPE"


@dataclass
class WanderConfig:
    speed: float = 0.35          # cruise and reverse command (linear, -1..1)
    turn: float = 0.45           # pivot command (angular), raised toward turn_max when no rotation shows
    turn_max: float = 0.55
    # Distances are cm. A return is "in the way" when it lies inside the corridor the body sweeps
    # driving straight on (corridor_cm either side of the centre line); its distance along the heading
    # is what counts then. Any return the swept head sees nearer than backstop_cm counts too: the
    # firmware refuses forward motion below 80 cm whatever direction the head points.
    corridor_cm: float = 30.0    # body radius 10 + margin (it does not drive dead straight)
    backstop_cm: float = 95.0
    stop_cm: float = 110.0       # CRUISE ends when something in the way is nearer than this
    slow_cm: float = 180.0       # ... and slows from here down to stop_cm
    slow_floor: float = 0.85     # the slowest cruise, as a fraction of speed (below it the motors stall)
    clear_cm: float = 150.0      # a heading is open when nothing in its way is nearer than this
    far_cm: float = 400.0        # what a consistent no-echo counts as (the sensor's reach)
    cruise_arc_deg: float = 20.0  # CRUISE sweeps this either side, within the head's range
    scan_step_deg: float = 24.0
    settle_s: float = 0.2        # after the pan reports arrival: the report is open-loop, the servo lags
    sample_s: float = 0.2        # then the median of the readings over this long (about 5)
    reading_ttl_s: float = 2.5   # a CRUISE reading older than this is forgotten
    bin_samples: float = 3       # CRUISE: the median of a bin's last readings
    confirm_s: float = 0.2       # TURN: the forward range must stay open this long
    pivot_max_s: float = 8.0     # TURN: give up and rescan
    spin_check_s: float = 2.0    # TURN: forward reading unchanged this long = not rotating: more effort
    stuck_s: float = 5.0         # CRUISE: no return got nearer in this long while driving = stuck
    stuck_cm: float = 8.0
    escape_s: float = 1.5        # ESCAPE: how long to reverse (blind: there is no rear sensor)
    reverse_gap_s: float = 15.0  # ... and not again within this long
    dropout_s: float = 0.15      # a no-echo counts as "far" only after it has lasted this long
    tie_cm: float = 20.0         # SCAN: openings this close in size are a tie
    blind_deg: float = 45.0      # a side the head reaches less than this far is the blind side


class RangeFilter:
    """Lone dropouts are ignored; a no-echo that persists means nothing within reach (far_cm)."""

    def __init__(self, dropout_s: float, far_cm: float) -> None:
        self.dropout_s, self.far_cm = dropout_s, far_cm
        self._none_since: float | None = None
        self.dropouts = 0

    def update(self, t: float, raw: float | None) -> float | None:
        """The reading to use, or None to ignore this one."""
        if raw is not None:
            self._none_since = None
            return raw
        if self._none_since is None:
            self._none_since = t
            self.dropouts += 1
        return self.far_cm if t - self._none_since >= self.dropout_s else None


class StepSweep:
    """Point the pan at each angle in turn and take a settled reading there: the median of the samples
    taken sample_s after the reported pan arrived and settle_s passed."""

    ARRIVE_TOL_DEG = 1.5
    ARRIVE_TIMEOUT_S = 3.0

    def __init__(self, angles: list[float], cfg: WanderConfig, t: float) -> None:
        self.angles, self.cfg = list(angles), cfg
        self.i = 0
        self.results: list[tuple[float, float]] = []
        self._phase_t = t
        self._arrived: float | None = None
        self._samples: list[float] = []

    @property
    def done(self) -> bool:
        return self.i >= len(self.angles)

    def step(self, t: float, pan: float | None, reading: float | None) -> float:
        """Feed one observation; returns the pan target."""
        if self.done:
            return self.angles[-1]
        target = self.angles[self.i]
        if self._arrived is None:
            if (pan is not None and abs(pan - target) <= self.ARRIVE_TOL_DEG) or \
                    t - self._phase_t > self.ARRIVE_TIMEOUT_S:
                self._arrived = t
        elif t - self._arrived >= self.cfg.settle_s:
            if reading is not None:
                self._samples.append(reading)
            waited = t - self._arrived - self.cfg.settle_s
            if (waited >= self.cfg.sample_s and self._samples) or waited >= 1.0:
                value = statistics.median(self._samples) if self._samples else self.cfg.far_cm
                self.results.append((target, value))
                self.i += 1
                self._arrived, self._samples, self._phase_t = None, [], t
        return self.angles[min(self.i, len(self.angles) - 1)]


def sign(x: float) -> int:
    return (x > 0) - (x < 0)


class Wander(Behaviour):
    name = "wander"

    def __init__(self, cfg: WanderConfig | None = None) -> None:
        self.cfg = cfg or WanderConfig()
        self.pan_lo, self.pan_hi = -70.0, 70.0
        self.filter = RangeFilter(self.cfg.dropout_s, self.cfg.far_cm)
        self.state = SCAN
        self.status = ""
        self.entries: Counter[str] = Counter()
        self.escapes: Counter[str] = Counter()
        self.blocked_seen = 0
        self._was_blocked = False
        self.last_turn = 0          # -1 right, +1 left, 0 none yet
        self._prev_state = ""
        self._t_state = 0.0
        self._last_t: float | None = None
        self._sweep: StepSweep | None = None
        # TURN
        self._side = 0
        self._phase = ""
        self._clear_since: float | None = None
        self._pivot_s = 0.0
        self._effort = self.cfg.turn
        self._spin_ref: tuple[float, float] | None = None
        self._target_cm = self.cfg.clear_cm
        self._pan_ok_since: float | None = None
        self._dip_needed = False
        self._reverse = False
        self._last_reverse = -1e9
        self._avoid_ahead = False   # after a stuck ESCAPE: something unseen is straight ahead
        # CRUISE
        self._bins: dict[int, deque[tuple[float, float]]] = {}
        self._history: list[tuple[float, tuple[int, int], float]] = []
        self._sweep_target = 0.0
        self._end_since = None
        self._prev_pan: float | None = None
        self._pan_dir = 1

    def attach(self, pan_range: tuple[float, float] | None) -> None:
        if pan_range is not None:
            self.pan_lo, self.pan_hi = pan_range

    # -- geometry of the head -------------------------------------------------------------------
    def _clamp_pan(self, a: float) -> float:
        return max(self.pan_lo, min(self.pan_hi, a))

    @property
    def cruise_arc(self) -> tuple[float, float]:
        return self._clamp_pan(-self.cfg.cruise_arc_deg), self._clamp_pan(self.cfg.cruise_arc_deg)

    @property
    def blind_side(self) -> int:
        """+1 when the head cannot look far left, -1 right, 0 when it reaches far enough both ways."""
        left, right = self.pan_hi < self.cfg.blind_deg, -self.pan_lo < self.cfg.blind_deg
        if left == right:
            return 0
        return 1 if left else -1

    def scan_angles(self, pan: float | None) -> list[float]:
        n = max(1, math.ceil((self.pan_hi - self.pan_lo) / self.cfg.scan_step_deg))
        angles = [self.pan_lo + i * (self.pan_hi - self.pan_lo) / n for i in range(n + 1)]
        if pan is not None and abs(pan - angles[-1]) < abs(pan - angles[0]):
            angles.reverse()
        return angles

    # -- transitions ----------------------------------------------------------------------------
    def _enter(self, state: str, t: float, status: str) -> None:
        self._prev_state, self.state, self._t_state = self.state, state, t
        self.status = status
        self.entries[state] += 1

    def start(self, t: float) -> None:
        self._start_scan(t, "SCAN: looking around before moving")

    def resume(self, t: float) -> None:
        self._start_scan(t, "SCAN: resuming, looking around again")

    def _start_scan(self, t: float, status: str, pan: float | None = None) -> None:
        self._sweep = StepSweep(self.scan_angles(pan), self.cfg, t)
        self._enter(SCAN, t, status)

    def _start_turn(self, t: float, side: int, status: str, target_cm: float | None = None,
                    dip: bool = False) -> None:
        self._side = side
        self._phase = "center"
        self._target_cm = max(self.cfg.clear_cm, target_cm or 0.0)
        # After a stuck ESCAPE the way ahead looks open but is not: the turn must first look away (the
        # watched side passing something near) before an open reading can end it.
        self._dip_needed = dip
        self._watch = (self._clamp_pan(-side * self.cfg.cruise_arc_deg), self.cfg.backstop_cm)
        self._clear_since = None
        self._pivot_s = 0.0
        self._effort = self.cfg.turn
        self._spin_ref = None
        self._pan_ok_since = None
        self.last_turn = side
        self._enter(TURN, t, status)

    def _start_cruise(self, t: float, seed: list[tuple[float, float]], status: str) -> None:
        self._bins = {}
        for a, r in seed:
            self._bins.setdefault(self._bin(a), deque(maxlen=int(self.cfg.bin_samples))).append((t, r))
        self._history = []
        lo, hi = self.cruise_arc
        self._sweep_target = hi if (self._prev_pan or 0) <= (lo + hi) / 2 else lo
        self._end_since: float | None = None
        self._enter(CRUISE, t, status)

    def _start_escape(self, t: float, reason: str, status: str) -> None:
        # Reversing is blind (no rear sensor): at most one reverse in reverse_gap_s. A second escape soon
        # after skips it, and the rescan that follows pivots instead (turning in place is safe for a
        # round body).
        self._reverse = t - self._last_reverse >= self.cfg.reverse_gap_s
        if self._reverse:
            self._last_reverse = t
        else:
            status = status.rsplit("backing up", 1)[0] + "not backing up again so soon"
        self.escapes[reason] += 1
        self._enter(ESCAPE, t, status)

    # -- the tick -------------------------------------------------------------------------------
    def step(self, obs: Observation) -> Setpoint:
        t = obs.t
        reading = self.filter.update(t, obs.range_cm)
        blocked = obs.blocked
        if blocked and not self._was_blocked:
            self.blocked_seen += 1
        self._was_blocked = blocked
        pan = obs.pan_deg
        if pan is not None and self._prev_pan is not None and abs(pan - self._prev_pan) >= 0.5:
            self._pan_dir = sign(pan - self._prev_pan)
        dt = 0.0 if self._last_t is None else min(0.25, t - self._last_t)
        self._last_t = t
        if self.state == SCAN:
            sp = self._scan(t, pan, reading)
        elif self.state == TURN:
            sp = self._turn(t, pan, reading, dt)
        elif self.state == CRUISE:
            sp = self._cruise(t, pan, reading, blocked)
        else:
            sp = self._escape(t)
        self._prev_pan = pan
        sp.status = self.status
        return sp

    # SCAN: stopped, step the head across its range, then choose.
    def _scan(self, t: float, pan: float | None, reading: float | None) -> Setpoint:
        assert self._sweep is not None
        target = self._sweep.step(t, pan, reading)
        if not self._sweep.done:
            return Setpoint(pan=target)
        results = self._sweep.results
        best = self.choose(results)
        avoid, self._avoid_ahead = self._avoid_ahead, False
        if best is None:
            widest = max(self.window(results), key=lambda x: x[1])
            blind = self.blind_side
            if blind:
                # Nothing open where the head can look: turn the body to look where it cannot.
                self._start_turn(t, blind, f"TURN: nothing open from {self.pan_lo:+.0f} to {self.pan_hi:+.0f} deg "
                                           f"(widest {widest[1]:.0f} cm); turning {self._side_name(blind)}, "
                                           "the side the head cannot see, until clear")
            elif self._prev_state == ESCAPE:
                # Backing up did not open anything: pivot (a round body turning in place sweeps no new
                # floor) toward the side with more room until the forward range is clear.
                left = sum(r for a, r in results if a > 0)
                right = sum(r for a, r in results if a < 0)
                side = 1 if left >= right else -1
                self._start_turn(t, side, f"TURN: boxed in (widest opening {widest[1]:.0f} cm), "
                                          f"pivoting {self._side_name(side)} until clear")
            else:
                self._start_escape(t, "boxed", f"ESCAPE: boxed in, widest opening {widest[1]:.0f} cm at "
                                               f"{widest[0]:+.0f} deg; backing up")
            return Setpoint(pan=target)
        angle, opening = best
        if abs(angle) < self.cfg.scan_step_deg / 2:
            lo, hi = self.cruise_arc
            self._start_cruise(t, [(a, r) for a, r in results if lo - 1 <= a <= hi + 1],
                               f"CRUISE: open ahead ({opening:.0f} cm)")
        else:
            side = sign(angle)
            self._start_turn(t, side, f"TURN: {self._side_name(side)} toward {angle:+.0f} deg "
                                      f"(opening {opening:.0f} cm)", target_cm=0.9 * opening, dip=avoid)
        return Setpoint(pan=target)

    @staticmethod
    def _side_name(side: int) -> str:
        return "left" if side > 0 else "right"

    def blocking(self, offset_deg: float, r: float) -> float | None:
        """How far ahead a return at offset_deg from a heading stops the rover driving along that
        heading: its distance along the heading if it is in the way, 0 if it is inside the backstop
        within the arc CRUISE sweeps, None if it does not matter."""
        c = self.cfg
        d = math.radians(offset_deg)
        if r * abs(math.sin(d)) < c.corridor_cm:
            return r * math.cos(d)
        if abs(offset_deg) <= c.cruise_arc_deg + 1 and r < c.backstop_cm:
            return 0.0
        return None

    def window(self, results: list[tuple[float, float]]) -> list[tuple[float, float]]:
        """Each scanned heading with how far the rover could drive along it: the nearest of the returns
        around it that would stop CRUISE (in the corridor, or inside the backstop where the head will
        sweep). A heading next to a near return is not open, so a wide opening beats a single long ray."""
        reach = self.cfg.cruise_arc_deg + 10
        out = []
        for a, _ in results:
            stops = [self.blocking(a2 - a, r2) for a2, r2 in results if abs(a2 - a) <= reach]
            out.append((a, min(x for x in stops if x is not None)))
        return out

    def choose(self, results: list[tuple[float, float]]) -> tuple[float, float] | None:
        """The heading with the most clearance, (angle, how far it is open), or None when nothing is
        open. A heading whose scanned neighbours are not open counts half (a wide opening beats a single
        long ray); near-ties go to the side the last turn went (turning back the way it came is how a
        wanderer dithers), then to the smaller turn."""
        c = self.cfg
        win = self.window(results)
        is_open = [r > c.clear_cm and not (self._avoid_ahead and abs(a) < c.cruise_arc_deg) for a, r in win]
        ranked = []
        for i, (a, r) in enumerate(win):
            if not is_open[i]:
                continue
            nbrs = [is_open[j] for j in (i - 1, i + 1) if 0 <= j < len(win)]
            width = sum(nbrs) / len(nbrs) if nbrs else 1.0
            ranked.append((a, min(r, 300.0), min(r, 300.0) * (0.5 + 0.5 * width)))
        if not ranked:
            return None
        top = max(x[2] for x in ranked)
        ties = [x for x in ranked if x[2] >= top - c.tie_cm]
        a, r, _ = min(ties, key=lambda x: (self.last_turn != 0 and sign(round(x[0])) == -self.last_turn, abs(x[0])))
        return a, r

    # TURN: pivot while the head watches one direction, until the reading there is good enough; then,
    # stopped, check the arc CRUISE will sweep (trailing side, straight ahead, leading side). The first
    # watch is the trailing side: turning left, an opening enters the arc at its leading (left) edge
    # and fills it last at the trailing (right) edge, so the arc can be open only once the trailing side
    # is. A failed check watches the direction that failed: straight ahead (until as open as the
    # opening the scan chose) or the leading side (until clear of the backstop).
    def _turn(self, t: float, pan: float | None, reading: float | None, dt: float) -> Setpoint:
        c = self.cfg
        trail = self._clamp_pan(-self._side * c.cruise_arc_deg)
        lead = self._clamp_pan(self._side * c.cruise_arc_deg)
        watch, need = self._watch
        if self._phase == "check":
            assert self._sweep is not None
            target = self._sweep.step(t, pan, reading)
            if not self._sweep.done:
                return Setpoint(pan=target)
            got = dict(self._sweep.results)
            ahead = got.get(0.0, 0.0)
            if self._pivot_s > c.pivot_max_s / 2:
                self._target_cm = c.clear_cm      # the chosen opening was not found again: any clear one
            if ahead > self._target_cm and all(r > c.backstop_cm for a, r in got.items() if a != 0.0):
                self._start_cruise(t, self._sweep.results, f"CRUISE: clear ahead ({ahead:.0f} cm)")
                return Setpoint(pan=target)
            if got.get(lead, c.far_cm) <= c.backstop_cm:
                self._watch = (lead, c.backstop_cm)
            elif ahead <= self._target_cm:
                self._watch = (0.0, self._target_cm)
            else:
                self._watch = (trail, c.backstop_cm)
            self._phase = "center"
            self._clear_since = None
            self._pan_ok_since = None
            return Setpoint(pan=self._watch[0])
        if self._phase == "center":
            # A reading means nothing until the head is where it was sent and the servo has caught up
            # with the reported angle; turning meanwhile would overshoot unseen.
            if pan is not None and abs(pan - watch) <= 1.5:
                self._pan_ok_since = self._pan_ok_since or t
            if self._pan_ok_since is not None and t - self._pan_ok_since >= c.settle_s:
                self._phase = "pivot"
            return Setpoint(pan=watch)
        # pivot
        self._pivot_s += dt
        if self._pivot_s > c.pivot_max_s:
            self._start_scan(t, f"SCAN: no opening after {c.pivot_max_s:.0f} s of turning; rescanning", pan)
            return Setpoint(pan=watch)
        if reading is not None:
            if self._dip_needed and reading < c.backstop_cm:
                self._dip_needed = False
            if reading > need and not self._dip_needed:
                self._clear_since = self._clear_since or t
                if t - self._clear_since >= c.confirm_s:
                    self._phase = "check"
                    near = sorted([trail, 0.0, lead], key=lambda a: abs(a - watch))
                    self._sweep = StepSweep(list(dict.fromkeys(near)), c, t)
                    return Setpoint(pan=watch)
            else:
                self._clear_since = None
            # Not rotating (the reading does not change): the motors may be below their breakaway on
            # this floor. Raise the effort a step at a time, up to turn_max.
            if reading < c.far_cm:
                if self._spin_ref is None or abs(reading - self._spin_ref[1]) > 3:
                    self._spin_ref = (t, reading)
                elif t - self._spin_ref[0] > c.spin_check_s and self._effort < c.turn_max:
                    self._effort = min(c.turn_max, self._effort + 0.05)
                    self._spin_ref = (t, reading)
        return Setpoint(angular=self._side * self._effort, pan=watch)

    # CRUISE: straight ahead, the head sweeping the arc in front.
    @staticmethod
    def _bin(angle: float) -> int:
        return int(round(angle / 5.0))

    def _cruise(self, t: float, pan: float | None, reading: float | None, blocked: bool) -> Setpoint:
        c = self.cfg
        if blocked:
            self._start_escape(t, "blocked", "ESCAPE: the firmware's stand-off refused forward; backing up")
            return Setpoint(pan=pan)
        lo, hi = self.cruise_arc
        if pan is None or not lo - 2 <= pan <= hi + 2:
            # The head is still coming back from a scan: what it sees is not what is ahead, and the
            # firmware's stand-off would act on it. Wait for it before driving.
            target = lo if pan is not None and pan < lo else hi
            self._sweep_target = target
            self._t_state = t       # the stuck clock starts once driving does
            return Setpoint(pan=target)
        if pan is not None:
            # Turn back only after dwelling settle_s at each end: the servo lags the reported angle, and
            # without the dwell the beam never reaches the ends of the arc.
            if abs(pan - self._sweep_target) <= 1:
                self._end_since = self._end_since or t
                if t - self._end_since >= c.settle_s:
                    self._sweep_target = lo if self._sweep_target == hi else hi
                    self._end_since = None
            if reading is not None:
                key = self._bin(pan)
                self._bins.setdefault(key, deque(maxlen=int(c.bin_samples))).append((t, reading))
                self._history.append((t, (key, self._pan_dir), reading))
        fresh = []
        for k, readings in self._bins.items():
            recent = [r for tr, r in readings if t - tr <= c.reading_ttl_s]
            if recent and lo - 5 <= k * 5.0 <= hi + 5:
                fresh.append((k * 5.0, statistics.median(recent)))
        nearest = c.far_cm
        stops = [(a, r, self.blocking(a, r)) for a, r in fresh]
        stops = [(a, r, f) for a, r, f in stops if f is not None]
        if stops:
            angle, r, nearest = min(stops, key=lambda x: x[2])
            if nearest < c.stop_cm:
                why = "in the way" if nearest > 0 else "inside the stand-off margin"
                self._start_scan(t, f"SCAN: {r:.0f} cm at {angle:+.0f} deg, {why}", pan)
                return Setpoint(pan=pan)
        if self._stuck(t):
            self._avoid_ahead = True
            self._start_escape(t, "stuck", f"ESCAPE: no return got nearer in {c.stuck_s:.0f} s of driving; "
                                           "stuck on something the sensor misses? backing up")
            return Setpoint(pan=pan)
        frac = min(1.0, max(0.0, (nearest - c.stop_cm) / (c.slow_cm - c.stop_cm)))
        return Setpoint(linear=c.speed * (c.slow_floor + (1 - c.slow_floor) * frac), pan=self._sweep_target)

    def _stuck(self, t: float) -> bool:
        """Driving forward for stuck_s and what is in the way has not come nearer by stuck_cm.

        Only returns inside the corridor count (a wall alongside does not get nearer however far the
        rover drives). They are compared per pan bin and sweep direction (the servo lags the reported
        angle by an amount that depends on which way it is moving), and progress is the median change:
        sliding or slewing on something unseen brings some returns nearer and others farther. With
        nothing in the way within reach there is no evidence either way; only 3 x stuck_s of that
        counts (pushing on something below the beam with the room open beyond it)."""
        c = self.cfg
        self._history = [h for h in self._history if t - h[0] <= 3 * c.stuck_s]
        driving = t - self._t_state
        if driving < c.stuck_s:
            return False

        def ahead(key: tuple[int, int], r: float) -> bool:
            return r < c.far_cm and r * abs(math.sin(math.radians(key[0] * 5.0))) < c.corridor_cm

        old: dict[tuple[int, int], list[float]] = {}
        new: dict[tuple[int, int], list[float]] = {}
        for tr, key, r in self._history:
            if t - c.stuck_s <= tr <= t - c.stuck_s + 2.0:
                old.setdefault(key, []).append(r)
            elif tr >= t - 2.0:
                new.setdefault(key, []).append(r)
        # Both ends must be real returns: a reading that flickers to no-echo at the edge of the sensor's
        # reach is not evidence of anything.
        common = [k for k in old if k in new
                  and ahead(k, statistics.median(old[k])) and ahead(k, statistics.median(new[k]))]
        if common:
            changes = [statistics.median(old[k]) - statistics.median(new[k]) for k in common]
            return statistics.median(changes) < c.stuck_cm
        return driving >= 3 * c.stuck_s and not any(ahead(key, r) for _, key, r in self._history)

    # ESCAPE: back up a little, then look again.
    def _escape(self, t: float) -> Setpoint:
        if not self._reverse or t - self._t_state >= self.cfg.escape_s:
            self._start_scan(t, "SCAN: backed up, looking around", None)
            return Setpoint()
        return Setpoint(linear=-self.cfg.speed, pan=0.0)

    def debug(self) -> dict[str, Any]:
        out: dict[str, Any] = {"state": self.state}
        if self.state == TURN:
            out.update(phase=self._phase, effort=self._effort, target_cm=self._target_cm, dip=self._dip_needed)
        return out

    def summary(self) -> dict[str, Any]:
        return {"states": dict(self.entries), "escapes": dict(self.escapes), "blocked_seen": self.blocked_seen,
                "dropouts": self.filter.dropouts, "pan_range": [self.pan_lo, self.pan_hi]}


def config_args(ap) -> None:
    g = ap.add_argument_group("wander thresholds (cm, seconds; docs/autonomy.md)")
    for f in fields(WanderConfig):
        if f.name in ("speed", "turn", "turn_max"):
            continue
        g.add_argument("--" + f.name.replace("_", "-"), type=float, default=f.default, metavar="N")


def parse(argv: list[str] | None = None):
    """(the behaviour, the parsed arguments, speed cap, turn cap) from the command line."""
    from robo.autonomy import runner

    ap = runner.argument_parser("wander", __doc__)
    config_args(ap)
    args = ap.parse_args(argv)
    speed, turn, turn_max = runner.caps(args)
    values = {f.name: getattr(args, f.name) for f in fields(WanderConfig) if hasattr(args, f.name)}
    values.update(speed=speed, turn=turn, turn_max=turn_max)
    return Wander(WanderConfig(**values)), args, speed, turn_max


def main(argv: list[str] | None = None) -> int:
    from robo.autonomy import runner

    behaviour, args, speed, turn_max = parse(argv)
    return runner.main(behaviour, args, speed=speed, turn_max=turn_max)


if __name__ == "__main__":
    sys.exit(main())
