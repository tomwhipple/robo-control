"""Wander: drive around a room without hitting things, closed-loop on the pan-mounted range sensor.

    python -m robo.autonomy.wander --robot rover [--for SECONDS] [--speed 0.35] [--turn 0.45]

States (docs/autonomy.md): SCAN (stopped, the head steps across its range) -> TURN (pivot until the
forward range is as open as the chosen opening, then check either side) -> CRUISE (straight ahead, the
head sweeping +-20 deg) -> SCAN when something in the forward arc comes within the stop distance;
ESCAPE (back up a little) when boxed in, when something in the way comes within the stop distance, or
when the ranges stop changing while driving (stuck on something the sensor does not see).

The rover has no odometry: nothing here assumes how far a command drives or turns. Every transition is
decided on range readings; the only timed moves are the short ESCAPE reverse, the least pivot after
pushing on something unseen, and the limits that end a state that is getting nowhere. The head's range comes from the robot description (it need not be
symmetric): what the head cannot look at, the body turns to see.
"""
from __future__ import annotations

import math
import statistics
import sys
from collections import Counter, deque
from dataclasses import dataclass, fields, replace
from typing import Any

from robo.autonomy.behaviour import Behaviour, Observation, Setpoint

CRUISE, SCAN, TURN, ESCAPE = "CRUISE", "SCAN", "TURN", "ESCAPE"

# The range sensor's beam as measured on the rover (rover-bot docs/2026-12-04-slam-measurements.md, the
# head sweep at a calibration board): it held a 30 cm board 0.87 m off across 82 degrees of pan, so it
# reaches about 30 degrees to each side of its axis, and the axis points 8 degrees left of the pan's
# (positive = left, like the pan). The robot description may say otherwise (geometry
# "range_beam_half_deg", "range_beam_axis_deg"), and so may the command line.
BEAM_HALF_DEG = 30.0
BEAM_AXIS_DEG = 8.0


@dataclass
class WanderConfig:
    speed: float = 0.35          # cruise and reverse command (linear, -1..1)
    turn: float = 0.45           # pivot command (angular), raised toward turn_max when no rotation shows
    turn_max: float = 0.55
    # Distances are cm. A return is "in the way" when it lies inside the corridor the body sweeps
    # driving straight on (corridor_cm either side of the centre line); its distance along the heading
    # is what counts then. Any return the swept head sees nearer than backstop_cm counts too: at the
    # edge of the sweep that is only just outside the corridor, and the body does not drive dead
    # straight. These margins are the wander's own. The firmware caps forward speed by range and never
    # refuses motion, so where it acts (its slow zone, from Info.limits) is nothing any rule here needs.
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
    closing_max_cm_s: float = 30.0   # CRUISE: the measured closing speed is capped here, about twice the fastest cruise
                                 # tried (15 cm/s; the twin's 0.35 is 8.5): a wild measurement must not erase readings
    discount_floor_cm: float = 1.0   # CRUISE: a discounted reading counts as at least this (0 or less would drop
                                 # its bearing from cleared(), as if unseen, instead of blocking it)
    bin_samples: float = 3       # CRUISE: the median of a bin's last readings
    pass_gap_s: float = 0.4      # CRUISE: readings of one bin this far apart are different passes of the head
                                 # (a pass over a 5 deg bin takes 0.1 s, an end's dwell 0.3 s; a sweep 0.85 s)
    confirm_s: float = 0.1       # TURN: the watched range must stay open this long (a pivot passes a lane's
                                 # few degrees of open heading in under 0.2 s)
    pivot_max_s: float = 8.0     # TURN: give up and rescan
    spin_check_s: float = 2.0    # TURN: forward reading unchanged this long = not rotating: more effort
    stuck_s: float = 5.0         # CRUISE: no return got nearer in this long while driving = stuck
    stuck_cm: float = 8.0
    stuck_range_cm: float = 200.0  # ... counting only returns in the way nearer than this
    escape_s: float = 1.5        # ESCAPE: how long to reverse (blind: there is no rear sensor)
    reverse_gap_s: float = 15.0  # ... and not again within this long
    dropout_s: float = 0.15      # a no-echo counts as "far" only after it has lasted this long
    tie_cm: float = 20.0         # SCAN: openings this close in size are a tie
    blind_deg: float = 45.0      # a side the head reaches less than this far is the blind side
    hysteresis_cm: float = 15.0  # SCAN and TURN want this much more room than CRUISE needs to go on
    flank_deg: float = 40.0      # a heading's blind-side flank this wide must have been seen ...
    flank_cm: float = 50.0       # ... and clear of returns this close to its centre line
    cruise_max_s: float = 10.0   # CRUISE looks around again after this long: no drive is dead straight,
                                 # and an obstacle off to the side drifts into the path unseen
    short_cruise_s: float = 3.0  # a CRUISE that drove less than this made no progress ...
    stall_cycles: float = 3      # ... this many in a row: turn the body to look elsewhere ...
    stall_turns: float = 3       # ... and after this many of those, give up
    no_progress_s: float = 45.0  # the same when no CRUISE has driven short_cruise_s for this long
    unseen_pivot_s: float = 1.0  # TURN after a stuck ESCAPE pivots at least this long before it checks:
                                 # the sensor cannot see where the thing it pushed on ends
    # The sensor's beam. A reading r at pan p says nothing is nearer than r anywhere within beam_half_deg
    # of the beam's axis (p + beam_axis_deg), not that something is r away at p. None: the robot
    # description's value (geometry range_beam_half_deg / range_beam_axis_deg), else the measured one.
    beam_half_deg: float | None = None
    beam_axis_deg: float | None = None
    # The narrowest lane the rover drives along, as the distance from its centre line to the wall (the
    # body's radius 10 + the corridor's margin 30 would be 40): see Wander.set_beam().
    recheck_s: float = 0.25      # TURN, wide beam: pivot at least this long (some 13 degrees) after a failed check
    lane_cm: float = 45.0
    # The lane the rover may be left in by a start beside a wall, 41 cm off its centre line (the body's
    # radius and the corridor's margin). A wall there reads 40 / sin(half-width) at most. Straight ahead
    # that is not enough to stop on (the stop must stay outside the firmware's slow zone), but a short
    # reading far off the heading is that wall: such returns count this much farther (see blocking()).
    narrow_lane_cm: float = 41.0
    lane_slack_cm: float = 15.0   # the corridor stays this far from the wall of that lane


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
        self.configured = cfg or WanderConfig()
        self.cfg = self.configured                  # with the distances the beam allows: set_beam()
        self.pan_lo, self.pan_hi = -70.0, 70.0
        c = self.configured
        self.set_beam(BEAM_HALF_DEG if c.beam_half_deg is None else c.beam_half_deg,
                      BEAM_AXIS_DEG if c.beam_axis_deg is None else c.beam_axis_deg)
        self.filter = RangeFilter(self.cfg.dropout_s, self.cfg.far_cm)
        self.state = SCAN
        self.status = ""
        self.entries: Counter[str] = Counter()
        self.escapes: Counter[str] = Counter()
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
        self._turn_side = 0         # the side this TURN set out to turn (it may turn back once, below)
        self._back_s: float | None = None  # turning back: how long it may pivot that way
        self._seg_s = 0.0           # pivot time since the last check
        self._reverse_s = 0.0       # ESCAPE: how long to reverse
        self._last_reverse = -1e9
        self._drive_start: float | None = None
        self._cruise_counted = False
        self._short = 0             # CRUISEs in a row that drove less than short_cruise_s
        self._stall_turns = 0
        self._progress_t: float | None = None
        self.good_cruises = 0
        self.stall_escalations = 0
        self.finished: str | None = None
        self._avoid_ahead = ""      # after a stuck or time-limit ESCAPE ("stuck", "time limit"): something
                                    # unseen may be straight ahead
        self._min_pivot_s = 0.0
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

    def attach_description(self, geometry: dict[str, Any]) -> None:
        """The sensor's beam, where the robot description gives it (an explicit option wins)."""
        c = self.configured
        half = c.beam_half_deg if c.beam_half_deg is not None else float(geometry.get("range_beam_half_deg", BEAM_HALF_DEG))
        axis = c.beam_axis_deg if c.beam_axis_deg is not None else float(geometry.get("range_beam_axis_deg", BEAM_AXIS_DEG))
        self.set_beam(half, axis)

    def set_beam(self, half_deg: float, axis_deg: float) -> None:
        """Set the sensor's beam (half-width, and the axis's offset from the pan, degrees; positive left)
        and the distances the wander works to with it.

        A reading from a wide cone beside a wall is held down by the wall at the cone's edge: a wall
        lane_cm off the centre line reads at most lane_cm / sin(half-width), however long the lane runs.
        Distances that ask for more than that (stop, backstop, clear) are cut to what the narrowest lane
        the rover will drive along can show, the hysteresis with them, and the corridor is narrowed to
        leave lane_slack_cm to that wall. A beam narrower than that changes nothing."""
        self._beam_half_deg, self._beam_axis_deg = half_deg, axis_deg
        c = self.configured
        self._relief_cm = 0.0
        if 0 < half_deg < 90 and c.lane_cm > c.narrow_lane_cm > 0:
            self._relief_cm = (c.lane_cm - c.narrow_lane_cm) / math.sin(math.radians(half_deg))
        cap = c.lane_cm / math.sin(math.radians(half_deg)) if 0 < half_deg < 90 else math.inf
        if cap >= c.stop_cm:
            self.cfg = c
            return
        s = cap / c.stop_cm
        self.cfg = replace(c, stop_cm=cap, backstop_cm=c.backstop_cm * s, clear_cm=min(c.clear_cm, cap),
                           hysteresis_cm=c.hysteresis_cm * s, corridor_cm=min(c.corridor_cm, c.lane_cm - c.lane_slack_cm))

    # -- geometry of the head -------------------------------------------------------------------
    @property
    def beam(self) -> tuple[float, float]:
        """(half-width, axis offset from the pan) of the range sensor's beam, degrees."""
        return self._beam_half_deg, self._beam_axis_deg

    def cleared(self, readings: list[tuple[float, float]]) -> list[tuple[float, float]]:
        """Readings (pan, range) as what they say about each bearing from the body's heading: (bearing,
        the range within which nothing is), one per degree.

        A reading r at pan p says nothing is nearer than r anywhere within the beam's half-width of its
        axis. It does not say what is at p. Where several beams cover a bearing the farthest reading
        counts: a near thing seen by one is not in the bearings another beam covered at a longer range,
        so it lies in the rest of the first one's cone. The worst case for a bearing is then something
        at exactly that range along it, which is what blocking() judges. A bearing no reading covers
        says nothing, as the bearings between readings never did."""
        half, axis = self.beam
        if half <= 0:                  # a ray: the reading is what is at that bearing
            return sorted((pan + axis, r) for pan, r in readings)
        out: dict[int, float] = {}
        for pan, r in readings:
            for k in range(math.ceil(pan + axis - half), math.floor(pan + axis + half) + 1):
                if r > out.get(k, 0.0):
                    out[k] = r
        return sorted(out.items())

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
        """Across the head's range, at most scan_step_deg apart, always including straight ahead (the
        heading CRUISE would drive without turning is judged on readings taken along it)."""
        angles: list[float] = []
        for lo, hi in ((self.pan_lo, 0.0), (0.0, self.pan_hi)):
            n = max(1, math.ceil((hi - lo) / self.cfg.scan_step_deg)) if hi > lo else 0
            angles += [lo + i * (hi - lo) / n for i in range(n + 1)] if n else [0.0]
        angles = sorted(dict.fromkeys(round(a, 1) for a in angles))
        if pan is not None and abs(pan - angles[-1]) < abs(pan - angles[0]):
            angles.reverse()
        return angles

    # -- transitions ----------------------------------------------------------------------------
    def _leave_cruise(self, t: float) -> None:
        """Count the CRUISE that is ending as progress or not (once)."""
        if self.state != CRUISE or self._cruise_counted:
            return
        self._cruise_counted = True
        driven = 0.0 if self._drive_start is None else t - self._drive_start
        if driven >= self.cfg.short_cruise_s:
            self.good_cruises += 1
            self._short, self._stall_turns, self._progress_t = 0, 0, t
        else:
            self._short += 1

    def _enter(self, state: str, t: float, status: str) -> None:
        self._leave_cruise(t)
        self._prev_state, self.state, self._t_state = self.state, state, t
        self.status = status
        self.entries[state] += 1

    def start(self, t: float) -> None:
        self._start_scan(t, "SCAN: looking around before moving")

    def resume(self, t: float) -> None:
        self._start_scan(t, "SCAN: resuming, looking around again")

    def _start_scan(self, t: float, status: str, pan: float | None = None) -> None:
        c = self.cfg
        self._leave_cruise(t)
        if self._progress_t is None:
            self._progress_t = t
        stalled = self._short >= c.stall_cycles or t - self._progress_t >= c.no_progress_s
        if stalled and self.state != SCAN:
            # No progress: the same picture keeps giving the same answer. Turn the body until what the
            # head sees has changed (it must pass something near, then find an opening), toward the
            # side the head sees, which brings a blind side into view; after stall_turns of those
            # without a real CRUISE, give up rather than loop for the rest of the run.
            why = (f"{self._short} cruises in a row ended within {c.short_cruise_s:.0f} s" if self._short >= c.stall_cycles
                   else f"no cruise of {c.short_cruise_s:.0f} s for {t - self._progress_t:.0f} s")
            self._short, self._progress_t = 0, t
            self._stall_turns += 1
            if self._stall_turns > c.stall_turns:
                self.finished = f"no way out found: {why}, after {int(c.stall_turns)} turns to look elsewhere"
                self._enter(SCAN, t, f"STUCK: {self.finished}")
                self._sweep = StepSweep([0.0], c, t)
                return
            side = -self.blind_side or (self.last_turn or 1)
            self._start_turn(t, side, f"TURN: no progress ({why}); turning {self._side_name(side)} until the "
                                      f"view changes ({self._stall_turns} of {int(c.stall_turns)})", dip=True)
            self.stall_escalations += 1
            return
        self._sweep = StepSweep(self.scan_angles(pan), c, t)
        self._enter(SCAN, t, status)

    def _start_turn(self, t: float, side: int, status: str, target_cm: float | None = None,
                    dip: bool = False, min_pivot_s: float = 0.0) -> None:
        self._side = side
        self._phase = "center"
        self._target_cm = max(self.cfg.clear_cm, target_cm or 0.0)
        # A no-progress turn must first look away (the watched side passing something near) before an
        # open reading can end it, or it would end where it started.
        self._dip_needed = dip
        self._min_pivot_s = min_pivot_s
        self._turn_side, self._back_s, self._seg_s = side, None, 0.0
        self._watch = (self._first_watch(side), self._watch_need)
        self._clear_since = None
        self._pivot_s = 0.0
        self._effort = self.cfg.turn
        self._spin_ref = None
        self._pan_ok_since = None
        self.last_turn = side
        self._enter(TURN, t, status)

    @property
    def wide_beam(self) -> bool:
        """The beam, pointed straight ahead, covers the whole arc CRUISE sweeps."""
        half, axis = self.beam
        return axis - half <= -self.cfg.cruise_arc_deg and axis + half >= self.cfg.cruise_arc_deg

    @property
    def _watch_need(self) -> float:
        """The reading that makes a pivot stop and check. backstop_cm plus the hysteresis, for a narrow
        beam. A wide one, near a wall, reads little more than the backstop in the lane that is open (the
        wall at the cone's edge), for a few degrees of pivot: the check decides, with every bearing."""
        c = self.cfg
        return c.backstop_cm if self.wide_beam else c.backstop_cm + c.hysteresis_cm

    def _first_watch(self, side: int) -> float:
        """Where the head looks while the body pivots toward `side`. The trailing side of the arc: an
        opening fills the arc last there. A wide beam is watched straight ahead: the reading then speaks
        for the whole arc, and it is open across more of the pivot than the trailing side's, which near a
        wall is held down by the wall at the cone's far edge."""
        return self._clamp_pan(0.0 if self.wide_beam else -side * self.cfg.cruise_arc_deg)

    def _start_cruise(self, t: float, seed: list[tuple[float, float]], status: str) -> None:
        self._bins = {}
        for a, r in seed:
            self._bins.setdefault(self._bin(a), deque(maxlen=int(self.cfg.bin_samples))).append((t, r))
        self._history = []
        lo, hi = self.cruise_arc
        self._sweep_target = hi if (self._prev_pan or 0) <= (lo + hi) / 2 else lo
        self._end_since: float | None = None
        self._drive_start: float | None = None
        self._cruise_counted = False
        self._enter(CRUISE, t, status)

    def _start_escape(self, t: float, reason: str, status: str) -> None:
        # Reversing is blind (no rear sensor): at most one reverse in reverse_gap_s. A second escape soon
        # after skips it, and the rescan that follows pivots instead (turning in place is safe for a
        # round body).
        if t - self._last_reverse >= self.cfg.reverse_gap_s:
            self._reverse_s, self._last_reverse = self.cfg.escape_s, t
        else:
            self._reverse_s = 0.0
            status = status.rsplit("backing up", 1)[0] + "not backing up again so soon"
        self.escapes[reason] += 1
        self._enter(ESCAPE, t, status)

    def _back_off(self, t: float, reason: str, status: str) -> None:
        """A CRUISE ends: reverse over the floor it has just driven (so not blind), for escape_s and no
        longer than it drove. Something below the beam it ran onto is left behind before the scan and
        the pivot, which would otherwise rub on it for as long as they take."""
        driven = 0.0 if self._drive_start is None else t - self._drive_start
        self.escapes[reason] += 1
        self._enter(ESCAPE, t, status)
        self._reverse_s = min(self.cfg.escape_s, driven)

    # -- the tick -------------------------------------------------------------------------------
    def step(self, obs: Observation) -> Setpoint:
        t = obs.t
        reading = self.filter.update(t, obs.range_cm)
        pan = obs.pan_deg
        if pan is not None and self._prev_pan is not None and abs(pan - self._prev_pan) >= 0.5:
            self._pan_dir = sign(pan - self._prev_pan)
        dt = 0.0 if self._last_t is None else min(0.25, t - self._last_t)
        self._last_t = t
        if self.finished:
            sp = Setpoint(finished=self.finished)
        elif self.state == SCAN:
            sp = self._scan(t, pan, reading)
        elif self.state == TURN:
            sp = self._turn(t, pan, reading, dt)
        elif self.state == CRUISE:
            sp = self._cruise(t, pan, reading)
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
        # After pushing on something unseen, the readings cannot tell where it ends: turn a little first.
        min_pivot = self.cfg.unseen_pivot_s if self._avoid_ahead == "stuck" else 0.0
        self._avoid_ahead = ""
        if best is None:
            widest = max(self.window(results), key=lambda x: x[1])
            blind = self.blind_side
            if blind:
                # Nothing open where the head can look. Turn toward the side it sees: the body brings
                # what was on the blind side into view, and the blind flank of every heading it stops
                # at has been looked at on the way. (Turning toward the blind side would drive into
                # what nothing has seen.)
                self._start_turn(t, -blind, f"TURN: nothing open from {self.pan_lo:+.0f} to {self.pan_hi:+.0f} deg "
                                            f"(widest {widest[1]:.0f} cm); turning {self._side_name(-blind)}, "
                                            "so the body brings the blind side into view, until clear")
            elif self._prev_state == ESCAPE:
                # Backing up did not open anything: pivot (a round body turning in place sweeps no new
                # floor) toward the side with more room until the forward range is clear.
                left = sum(r for a, r in results if a > 0)
                right = sum(r for a, r in results if a < 0)
                side = 1 if left >= right else -1
                self._start_turn(t, side, f"TURN: boxed in (widest opening {widest[1]:.0f} cm), "
                                          f"pivoting {self._side_name(side)} until clear", min_pivot_s=min_pivot)
            else:
                self._start_escape(t, "boxed", f"ESCAPE: boxed in, widest opening {widest[1]:.0f} cm at "
                                               f"{widest[0]:+.0f} deg; backing up")
            return Setpoint(pan=target)
        angle, opening = best
        if angle == 0.0:
            lo, hi = self.cruise_arc
            self._start_cruise(t, [(a, r) for a, r in results if lo - 1 <= a <= hi + 1],
                               f"CRUISE: open ahead ({opening:.0f} cm)")
        else:
            side = sign(angle)
            self._start_turn(t, side, f"TURN: {self._side_name(side)} toward {angle:+.0f} deg "
                                      f"(opening {opening:.0f} cm)", target_cm=min(0.9 * opening, opening - 50),
                             min_pivot_s=min_pivot)
        return Setpoint(pan=target)

    @staticmethod
    def _side_name(side: int) -> str:
        return "left" if side > 0 else "right"

    def blocking(self, offset_deg: float, r: float, margin: float = 0.0) -> float | None:
        """The one rule for "can drive this way", used by SCAN, TURN and CRUISE alike: how far ahead a
        return at offset_deg from a heading lets the rover drive along it. Its distance along the
        heading if it is in the corridor; 0 if it is inside the backstop where CRUISE sweeps the head
        (the wander's own margin: nothing that near in the sweep is driven at); None if it does not
        matter. SCAN and TURN pass margin = hysteresis_cm, so they never choose what CRUISE would
        stop on at once."""
        c = self.cfg
        d = math.radians(offset_deg)
        if r * abs(math.sin(d)) < c.corridor_cm:
            # Off the heading, by 5 degrees up to 15, more and more of a short reading is the wall beside.
            relief = self._relief_cm * min(1.0, max(0.0, (abs(offset_deg) - 5.0) / 10.0))
            return r * math.cos(d) - margin + relief
        lo, hi = self.cruise_arc
        if lo - 1 <= offset_deg <= hi + 1 and r < c.backstop_cm + margin:
            return 0.0
        return None

    def window(self, results: list[tuple[float, float]]) -> list[tuple[float, float]]:
        """Each scanned heading with how far the rover could drive along it (blocking(), with the
        hysteresis margin): a heading next to a near return is not open. On a blind side the flank
        flank_deg beyond the heading must have been scanned, and be clear of returns within flank_cm of
        the centre line: once the rover drives off, nothing will look there, and it drifts."""
        c = self.cfg
        lo, hi = self.cruise_arc
        blind = self.blind_side
        out = []
        seen = self.cleared(results)
        for a, _ in results:
            if blind and (a + blind * c.flank_deg > self.pan_hi if blind > 0 else a - c.flank_deg < self.pan_lo):
                out.append((a, 0.0))          # its blind flank has not been seen
                continue
            stops = []
            for a2, r2 in seen:
                off = a2 - a
                if lo - 10 <= off <= hi + 10:
                    stops.append(self.blocking(off, r2, c.hysteresis_cm))
                elif blind and 0 < blind * off <= c.flank_deg and r2 * abs(math.sin(math.radians(off))) < c.flank_cm:
                    stops.append(max(0.0, r2 * math.cos(math.radians(off)) - c.hysteresis_cm))
            out.append((a, min((x for x in stops if x is not None), default=c.far_cm)))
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
            # The same rule CRUISE stops on (blocking()), with the hysteresis margin, applied to what the
            # three readings say of each bearing (cleared()). The bearings it fails on tell which side of
            # the arc to watch: ahead (within 3 degrees of straight on), or one side.
            failing = []
            for k, r in self.cleared(list(got.items())):
                f = self.blocking(k, r, c.hysteresis_cm)
                if f is not None and f <= (self._target_cm if k == 0 else c.stop_cm):
                    failing.append(k)

            def ok(a: float) -> bool:
                """Nothing fails on the side of the arc the head looks at at pan a (ahead: pan 0)."""
                return not any((abs(k) <= 3) if a == 0.0 else (sign(a) * k > 3) for k in failing)

            if not failing:
                self._start_cruise(t, self._sweep.results, f"CRUISE: clear ahead ({ahead:.0f} cm)")
                return Setpoint(pan=target)
            side_need = self._watch_need
            ahead_ok = ok(0.0)
            if self.wide_beam:
                # The watch straight ahead speaks for the whole arc, so there is no side to watch or to
                # turn back from: pivot on and check again when it is open (the check came a little
                # early, or what failed it is real and the pivot carries the heading past it).
                self._watch = (self._clamp_pan(0.0), side_need)
                self._min_pivot_s = self._pivot_s + c.recheck_s
            else:
                lead_ok = ok(lead)
                if self._side != self._turn_side:
                    # Turning back did not find the arc clear: on the way it set out, as before.
                    self._side = self._turn_side
                    trail, lead = lead, trail
                    lead_ok = ok(lead)
                elif not lead_ok and ahead_ok and ok(trail) and self._back_s is None \
                        and -self._side != self.blind_side:
                    # Only the leading side is in the way: the pivot has just reached something, and the
                    # headings it passed were clear. Pivoting on would sweep the heading across it; turn
                    # back instead (once per TURN, and no longer than the pivot that got here: headings
                    # the head has watched go by) until the leading side clears. Never toward a blind
                    # side: the trailing watch did not see that side's flank of the headings it passed.
                    self._back_s = self._seg_s
                    self._side = -self._side
                if self._side != self._turn_side:
                    self._watch = (lead, side_need)
                elif not lead_ok:
                    self._watch = (lead, side_need)
                elif not ahead_ok:
                    self._watch = (0.0, self._target_cm + c.hysteresis_cm)
                else:
                    self._watch = (trail, side_need)
            self._phase = "center"
            self._clear_since = None
            self._pan_ok_since = None
            self._spin_ref = None
            self._seg_s = 0.0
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
        self._seg_s += dt
        if self._pivot_s > c.pivot_max_s:
            self._start_scan(t, f"SCAN: no opening after {c.pivot_max_s:.0f} s of turning; rescanning", pan)
            return Setpoint(pan=watch)
        if self._side != self._turn_side and self._seg_s > (self._back_s or 0.0):
            # Turned back as far as the headings it had watched go by: on the way it set out.
            self._side = self._turn_side
            self._watch = (self._clamp_pan(self._side * c.cruise_arc_deg), c.backstop_cm + c.hysteresis_cm)
            self._phase, self._clear_since, self._pan_ok_since, self._spin_ref, self._seg_s = "center", None, None, None, 0.0
            return Setpoint(pan=self._watch[0])
        if reading is not None:
            if self._dip_needed and reading < c.backstop_cm:
                self._dip_needed = False
            if reading > need and not self._dip_needed and self._pivot_s >= self._min_pivot_s:
                self._clear_since = self._clear_since or t
                if t - self._clear_since >= c.confirm_s:
                    self._phase = "check"
                    pans = [trail, 0.0, lead]
                    if self.beam[0] > 15.0:
                        # A wide beam cannot say where in its cone the near thing is; readings between
                        # the three narrow the bearings it may be at (cleared()).
                        pans += [trail / 2, lead / 2]
                    near = sorted(pans, key=lambda a: abs(a - watch))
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

    def _cruise(self, t: float, pan: float | None, reading: float | None) -> Setpoint:
        c = self.cfg
        lo, hi = self.cruise_arc
        if pan is None or not lo - 2 <= pan <= hi + 2:
            # The head is still coming back from a scan: what it sees is not what is ahead. Wait for
            # it before driving.
            target = lo if pan is not None and pan < lo else hi
            self._sweep_target = target
            self._t_state = t       # the stuck clock starts once driving does
            return Setpoint(pan=target)
        if self._drive_start is None:
            self._drive_start = t
        if t - self._drive_start >= c.cruise_max_s:
            # The time limit is all that bounds a push on something below the beam with nothing near
            # beyond it (the stuck check needs a near return): back off over the floor just driven, then
            # look elsewhere than straight on, or the next scan would choose the same push.
            self._avoid_ahead = "time limit"
            self._back_off(t, "time limit", f"ESCAPE: {c.cruise_max_s:.0f} s of cruising; in case it is pushing on "
                                            "something unseen, backing off, then looking elsewhere")
            return Setpoint(pan=pan)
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
        # A reading says what was clear when it was taken, and the rover has driven on since: each counts for
        # that much less, the closing speed times its age. Without this the farthest-cone rule (cleared()) takes
        # the oldest of a sweep's readings of a wall ahead, up to 2.5 s old, and the stop came 10 to 13 cm late,
        # inside the firmware's slow zone (robo-control#155).
        closing = min(self._closing(t), c.closing_max_cm_s)
        fresh = []
        for k, readings in self._bins.items():
            recent = [max(c.discount_floor_cm, r - closing * (t - tr)) for tr, r in readings if t - tr <= c.reading_ttl_s]
            if recent and lo - 5 <= k * 5.0 <= hi + 5:
                fresh.append((k * 5.0, statistics.median(recent)))
        nearest = c.far_cm
        stops = [(a, r, self.blocking(a, r)) for a, r in self.cleared(fresh)]
        stops = [(a, r, f) for a, r, f in stops if f is not None]
        if stops:
            angle, r, nearest = min(stops, key=lambda x: x[2])
            if nearest < c.stop_cm:
                why = "in the way" if nearest > 0 else "inside the backstop"
                self._back_off(t, "stop", f"ESCAPE: {r:.0f} cm at {angle:+.0f} deg, {why}; backing off")
                return Setpoint(pan=pan)
        if self._stuck(t):
            self._avoid_ahead = "stuck"
            self._drive_start = None    # pushing on something unseen is not progress (the guard counts it)
            self._start_escape(t, "stuck", f"ESCAPE: no return got nearer in {c.stuck_s:.0f} s of driving; "
                                           "stuck on something the sensor misses? backing up")
            return Setpoint(pan=pan)
        frac = min(1.0, max(0.0, (nearest - c.stop_cm) / (c.slow_cm - c.stop_cm)))
        return Setpoint(linear=c.speed * (c.slow_floor + (1 - c.slow_floor) * frac), pan=self._sweep_target)

    def _closing(self, t: float) -> float:
        """How fast what the head sees ahead has been getting nearer while driving, cm/s; 0 without evidence.

        The rover has no odometry, so this is measured. For each pan bin and sweep direction: the median of its
        readings on the head's latest pass over it against the pass before in the same direction, over the time
        between them, within reading_ttl_s. Then the median across the bins, once three have a rate: where what
        most of the arc sees is closing, that is the rover driving at it; a wall along the path does not close.
        Passes in opposite directions are not compared, nor the scan's readings where CRUISE began: the servo lags
        the reported pan by an amount that depends on how it moves, and on a slanted wall a few degrees are tens of
        cm. Compared, in the twin at 8.5 cm/s they read 30 to 120 cm/s, and a 126 cm reading 1.3 s old counted as
        36 cm (robo-control#155). One or two bins are noisy the same way (an end's dwell reads while the servo
        still moves). Returns at stuck_range_cm or beyond do not count: there a slew of a few degrees moves the
        beam more than driving does. Discounting by the fastest bin instead stopped the rover on a wall 45 cm
        beside it."""
        c = self.cfg
        passes: dict[tuple[int, int], list[list[tuple[float, float]]]] = {}
        for tr, key, r in self._history:
            if t - tr > c.reading_ttl_s or r >= c.stuck_range_cm:
                continue
            runs = passes.setdefault(key, [])
            if runs and tr - runs[-1][-1][0] < c.pass_gap_s:
                runs[-1].append((tr, r))
            else:
                runs.append([(tr, r)])
        rates = []
        for runs in passes.values():
            if len(runs) < 2:
                continue
            (t0, r0), (t1, r1) = ((statistics.median(x for x, _ in run), statistics.median(y for _, y in run))
                                  for run in runs[-2:])
            if t1 > t0:
                rates.append((r0 - r1) / (t1 - t0))
        return max(0.0, statistics.median(rates)) if len(rates) >= 3 else 0.0

    def _stuck(self, t: float) -> bool:
        """Driving forward for stuck_s and what is in the way, within stuck_range_cm, has not come
        nearer by stuck_cm.

        Only near returns inside the corridor count. A wall alongside does not get nearer however far
        the rover drives; and no drive is dead straight: over 5 s the twin's rover yaws about 10 deg,
        which moves the beam half a metre sideways on a wall 3 m off, so far returns change for that
        reason alone. Returns are compared per pan bin and sweep direction (the servo lags the reported
        angle by an amount that depends on which way it is moving), and progress is the median change:
        sliding or slewing on something unseen brings some nearer and others farther. With nothing near
        in the way there is no evidence, and the CRUISE time limit bounds the push instead."""
        c = self.cfg
        self._history = [h for h in self._history if t - h[0] <= c.stuck_s + 0.5]
        if t - self._t_state < c.stuck_s:
            return False

        def near_ahead(key: tuple[int, int], r: float) -> bool:
            # Evidence the thing is in the way wherever in the beam it is: the cone's bearing farthest from
            # straight ahead is still inside the corridor. (Beside a wall that runs along the path a wide
            # beam reads the wall at its edge, and that return does not get nearer as the rover drives.)
            half, axis = self.beam
            edge = max(abs(key[0] * 5.0 + axis - half), abs(key[0] * 5.0 + axis + half))
            return r < c.stuck_range_cm and r * abs(math.sin(math.radians(min(edge, 90.0)))) < c.corridor_cm

        old: dict[tuple[int, int], list[float]] = {}
        new: dict[tuple[int, int], list[float]] = {}
        for tr, key, r in self._history:
            if t - c.stuck_s <= tr <= t - c.stuck_s + 2.0:
                old.setdefault(key, []).append(r)
            elif tr >= t - 2.0:
                new.setdefault(key, []).append(r)
        common = [k for k in old if k in new
                  and near_ahead(k, statistics.median(old[k])) and near_ahead(k, statistics.median(new[k]))]
        if not common:
            return False
        changes = [statistics.median(old[k]) - statistics.median(new[k]) for k in common]
        return statistics.median(changes) < c.stuck_cm

    # ESCAPE: back up a little, then look again.
    def _escape(self, t: float) -> Setpoint:
        if t - self._t_state >= self._reverse_s:
            self._start_scan(t, "SCAN: backed up, looking around", None)
            return Setpoint()
        return Setpoint(linear=-self.cfg.speed, pan=0.0)

    def debug(self) -> dict[str, Any]:
        out: dict[str, Any] = {"state": self.state}
        if self.state == TURN:
            out.update(phase=self._phase, effort=self._effort, target_cm=self._target_cm, dip=self._dip_needed)
        return out

    def summary(self) -> dict[str, Any]:
        return {"states": dict(self.entries), "escapes": dict(self.escapes),
                "cruises_that_drove": self.good_cruises, "no_progress_turns": self.stall_escalations,
                "gave_up": self.finished,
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
