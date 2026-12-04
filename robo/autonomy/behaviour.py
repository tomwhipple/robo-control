"""The interface between a behaviour and the runner that drives it (docs/autonomy.md).

A behaviour is pure decision logic: each tick the runner hands it an `Observation` built from the
latest `State`, and it returns a `Setpoint` (motion channels, the pan, a short status). It owns no bus,
no clock and no control: the runner owns the `Controller`, the 20 Hz tick, the safety rules and the
narration, so every behaviour is held to the same rules and can be tested without a robot.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import robo_v1_pb2 as pb

NO_ECHO_CM = 999


@dataclass(frozen=True)
class Observation:
    t: float                    # the runner's monotonic clock, seconds
    state: pb.State
    range_cm: float | None      # the latest range reading; None: no echo (999) or not valid
    pan_deg: float | None       # where the pan is (the firmware's report), not where it was told to go
    mode: str
    flags: frozenset[str]       # the firmware's flags as they came (the rover: SLOWED while range caps it)

    @classmethod
    def from_state(cls, t: float, state: pb.State) -> "Observation":
        rng = next((s for s in state.sensors if s.name == "range"), None)
        range_cm = None
        if rng is not None and rng.valid and 0 < rng.value < NO_ECHO_CM:
            range_cm = float(rng.value)
        pan = next((a.applied for a in state.actuators if a.name == "pan"), None)
        return cls(t=t, state=state, range_cm=range_cm, pan_deg=None if pan is None else float(pan),
                   mode=state.mode, flags=frozenset(state.flags))


@dataclass
class Setpoint:
    linear: float = 0.0
    angular: float = 0.0
    pan: float | None = None    # None: leave the pan where it was told to be
    status: str = ""            # what the behaviour is doing; the runner narrates every change
    finished: str | None = None  # the behaviour cannot go on: why (the runner ends the run, not a success)


class Behaviour:
    """Subclass and implement step(). Keep `status` stable within a state: the runner publishes a note
    each time it changes, so a status carrying a live number would chatter at 20 Hz."""

    name = "behaviour"
    real_option = True      # False: the behaviour has no --real flag (the refusal of a real robot says no more)

    def attach(self, pan_range: tuple[float, float] | None) -> None:
        """Before start: where the head may point, (min, max) degrees, from the robot description narrowed
        by the runner; None when the robot has no pan. Need not be symmetric."""

    def attach_description(self, geometry: dict[str, Any]) -> None:
        """Before start: the robot description's `geometry` (sensor facts such as the range beam)."""

    def start(self, t: float) -> None:
        """Control has just been taken; the robot is stopped."""

    def resume(self, t: float) -> None:
        """The runner paused this behaviour (the robot was unhealthy) and is handing control back; the
        world may have changed meanwhile."""

    def step(self, obs: Observation) -> Setpoint:
        raise NotImplementedError

    def summary(self) -> dict[str, Any]:
        """Counts for the end-of-run report."""
        return {}

    def debug(self) -> dict[str, Any]:
        """Internal state for a per-tick trace (--trace)."""
        return {}
