"""Keyboard and game-controller input, combined into the controller's neutral inputs.

Which description channel each input drives comes from the description's channel names, not its
`kind` (ChannelRoles): forward is `linear` or `vx`, turn `angular` or `wz`, sideways `vy`, and the aim is
the position channel `pan`, else `crouch`. The `arm` channel is never one of them: only ARM / DISARM
(Controller.set_arm) set it.
"""
from __future__ import annotations

from dataclasses import dataclass

from robo.console.gamepad import PadCommand
from robo.controller import ARM_CHANNEL, Channel, Controller, RobotDescription

PAN_KEY_STEP = 5.0  # degrees per Q/E press on a 180-degree pan; other aims step the same fraction (1/36)
AIM_KEY_FRACTION = PAN_KEY_STEP / 180.0
PAN_RATE_SPAN = 180.0  # the pad's pan_rate is in degrees/s of a 180-degree pan; other aims scale with their span


@dataclass(frozen=True)
class ChannelRoles:
    """Which description channels the sticks and keys drive."""

    forward: str | None
    turn: str | None
    aim: str | None
    aim_sign: float  # +1 when the aim channel's positive direction is to the left
    strafe: str | None = None   # sideways, + = left

    @classmethod
    def of(cls, d: RobotDescription) -> "ChannelRoles":
        motion = [c.name for c in d.motion_channels]
        # Never the arm channel, whatever else the description has: no stick or key arms a robot.
        holds = [c.name for c in d.position_channels if c.name != ARM_CHANNEL]

        def first(names: tuple[str, ...], pool: list[str], index: int | None) -> str | None:
            for n in names:
                if n in pool:
                    return n
            return pool[index] if index is not None and len(pool) > index else None

        forward = first(("linear", "vx", "forward"), motion, 0)
        turn = first(("angular", "yaw", "wz", "turn"), [m for m in motion if m != forward], 0)
        strafe = first(("vy", "strafe", "sideways"), [m for m in motion if m not in (forward, turn)], None)
        aim = first(("pan", "crouch"), holds, 0)
        sign = -1.0 if aim == "pan" and d.geometry.get("pan_positive", "left") == "right" else 1.0
        return cls(forward, turn, aim, sign, strafe)

    @property
    def vertical_aim(self) -> bool:
        """The aim moves up and down (crouch), not left and right (pan): its pad buttons are d-pad up/down."""
        return self.aim is not None and self.aim != "pan"


class KeyboardState:
    MOTION = ("forward", "back", "left", "right", "strafe_left", "strafe_right")

    def __init__(self) -> None:
        self.held: set[str] = set()
        self.shift = False

    def press(self, name: str) -> None:
        self.held.add(name)

    def release(self, name: str) -> None:
        self.held.discard(name)

    def clear(self) -> None:
        self.held.clear()
        self.shift = False

    @property
    def engaged(self) -> bool:
        return bool(self.held)

    @property
    def forward(self) -> float:
        return float(("forward" in self.held) - ("back" in self.held))

    @property
    def turn(self) -> float:
        return float(("left" in self.held) - ("right" in self.held))

    @property
    def strafe(self) -> float:
        return float(("strafe_left" in self.held) - ("strafe_right" in self.held))


def _scale(value: float, lo: float, hi: float) -> float:
    """-1..1 onto a channel's range, zero staying zero."""
    value = max(-1.0, min(1.0, value))
    return value * hi if value >= 0 else -value * lo


def _span(ch: Channel | None) -> float:
    return (ch.max - ch.min) if ch is not None else 0.0


class InputMixer:
    def __init__(self, controller: Controller, max_speed: float = 0.6) -> None:
        self.c = controller
        self.roles = ChannelRoles.of(controller.description)
        self.max_speed = max_speed
        self.last_source = ""

    def apply(self, kb: KeyboardState, kb_active: bool, pad: PadCommand | None, dt: float) -> None:
        d = self.c.description
        r = self.roles
        # A key the robot has no channel for (sideways on the rover) is no motion input at all.
        kb_held = kb.held if r.strafe else kb.held - {"strafe_left", "strafe_right"}
        kb_on = kb_active and bool(kb_held)
        pad_on = pad is not None and (pad.forward != 0.0 or pad.turn != 0.0 or (r.strafe and pad.strafe != 0.0))
        values = {r.forward: 0.0, r.turn: 0.0, r.strafe: 0.0}
        if kb_on:
            s = 1.0 if kb.shift else self.max_speed
            for name, v in ((r.forward, kb.forward), (r.turn, kb.turn), (r.strafe, kb.strafe)):
                ch = d.channel(name) if name else None
                if ch is not None:
                    values[name] += v * s * ch.key_fraction
        if pad_on:
            values[r.forward] += pad.forward * self.max_speed
            values[r.turn] += pad.turn * self.max_speed
            values[r.strafe] += pad.strafe * self.max_speed
        self.last_source = "keyboard" if kb_on else ("pad" if pad_on else "")
        for ch in d.motion_channels:
            v = values.get(ch.name, 0.0)
            self.c.set_motion(ch.name, _scale(v, ch.min, ch.max) if (kb_on or pad_on) else 0.0)
        self.c.set_motion_engaged(kb_on or pad_on)
        # A setpoint moves only while this console holds control: one built up beforehand would be
        # sent, whole, in the first Intent after taking it.
        if pad is not None and pad.pan_rate and r.aim and self.c.holds_control:
            rate = pad.pan_rate * _span(d.channel(r.aim)) / PAN_RATE_SPAN
            self.c.nudge_position(r.aim, rate * dt * r.aim_sign)

    def nudge_aim(self, direction: int) -> None:
        """Q/E: direction +1 = left (pan), up (crouch)."""
        if self.roles.aim and self.c.holds_control:
            step = AIM_KEY_FRACTION * _span(self.c.description.channel(self.roles.aim))
            self.c.nudge_position(self.roles.aim, direction * step * self.roles.aim_sign)
