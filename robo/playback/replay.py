"""Replay: a Behaviour that plays a recorded script's Intents back at their recorded relative times.

It is an ordinary behaviour under robo.autonomy.runner.Runner, so it takes control only when free, a
human taking control or anyone's STOP ends it for good, it attaches only to a simulator, caps motion at
HARD_MAX, and it ends with HOME and RELEASE (docs/autonomy.md, docs/playback.md). The runner's 20 Hz
Controller tick sends each Intent; the script's value in force at that moment is the setpoint (the last
recorded Intent holds until the next, as it did on the wire).
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import robo_v1_pb2 as pb
from robo.autonomy.behaviour import Behaviour, Observation, Setpoint
from robo.playback.session import Script

TAIL_S = 1.0     # after the last recorded Intent: the robot is left this long to finish what it was doing


class Replay(Behaviour):
    name = "playback"
    real_option = False

    def __init__(self, script: Script, pose_file: Path | None = None) -> None:
        self.script = script
        self.pose_file = pose_file            # the twin's pose dump (rover_twin.py --dump-pose-file), if sampled
        self.states: list[tuple[float, pb.State]] = []         # what the twin reported, s from the start
        self.path: list[tuple[float, float, float, float]] = []   # t, x, y, yaw_deg from the pose file
        self._last_state: pb.State | None = None
        self.t0 = 0.0
        self.gave_up = ""
        self.ticks = 0
        self.max_t = 0.0

    @property
    def duration_s(self) -> float:
        return self.script.span_s + TAIL_S

    def start(self, t: float) -> None:
        self.t0 = t

    def resume(self, t: float) -> None:
        # The runner paused us because the robot was unfit to drive. A replay with a gap in it is not a
        # replay: end it rather than carry on from the wrong place.
        self.gave_up = "the robot was unfit to drive part-way through the replay"

    def step(self, obs: Observation) -> Setpoint:
        if self.gave_up:
            return Setpoint(finished=self.gave_up)
        t = obs.t - self.t0
        self._observe(t, obs.state)
        self.ticks += 1
        self.max_t = max(self.max_t, t)
        ch = self.script.at(t)
        if ch is None:
            return Setpoint(status="REPLAY: waiting for the first recorded command")
        return Setpoint(linear=ch.get("linear", 0.0), angular=ch.get("angular", 0.0), pan=ch.get("pan"),
                        status="REPLAY: re-sending the recorded commands")

    def _observe(self, t: float, state: pb.State) -> None:
        """Keep what the twin does while the script plays (for the comparison)."""
        if state is not self._last_state:
            self._last_state = state
            self.states.append((t, state))
        if self.pose_file is not None:
            try:
                p = json.loads(self.pose_file.read_text())
                self.path.append((t, float(p["x"]), float(p["y"]), float(p["yaw_deg"])))
            except (OSError, ValueError, KeyError):
                pass          # being rewritten by the twin: the next tick has it

    def summary(self) -> dict[str, Any]:
        return {"gave_up": self.gave_up, "ticks": self.ticks, "intents_in_script": len(self.script.times),
                "controller_replayed": self.script.controller_id,
                "other_controllers_left_out": self.script.other_controllers, "stops_in_recording": self.script.stops,
                "script_span_s": self.script.span_s}
