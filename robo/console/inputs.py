"""Keyboard and game-controller input, combined into the controller's neutral inputs."""
from __future__ import annotations

from dataclasses import dataclass

from robo.console.gamepad import PadCommand
from robo.controller import Controller, RobotDescription

PAN_KEY_STEP = 5.0  # channel units per Q/E press


@dataclass(frozen=True)
class ChannelRoles:
    """Which description channels the sticks and keys drive."""

    forward: str | None
    turn: str | None
    aim: str | None
    aim_sign: float  # +1 when the aim channel's positive direction is to the left

    @classmethod
    def of(cls, d: RobotDescription) -> "ChannelRoles":
        motion = [c.name for c in d.motion_channels]
        holds = [c.name for c in d.position_channels]

        def first(names: tuple[str, ...], pool: list[str], index: int) -> str | None:
            for n in names:
                if n in pool:
                    return n
            return pool[index] if len(pool) > index else None

        forward = first(("linear", "vx", "forward"), motion, 0)
        turn = first(("angular", "yaw", "wz", "turn"), [m for m in motion if m != forward], 0)
        aim = first(("pan",), holds, 0)
        sign = -1.0 if d.geometry.get("pan_positive", "left") == "right" else 1.0
        return cls(forward, turn, aim, sign)


class KeyboardState:
    MOTION = ("forward", "back", "left", "right")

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


def _scale(value: float, lo: float, hi: float) -> float:
    """-1..1 onto a channel's range, zero staying zero."""
    value = max(-1.0, min(1.0, value))
    return value * hi if value >= 0 else -value * lo


class InputMixer:
    def __init__(self, controller: Controller, max_speed: float = 0.6) -> None:
        self.c = controller
        self.roles = ChannelRoles.of(controller.description)
        self.max_speed = max_speed
        self.last_source = ""

    def apply(self, kb: KeyboardState, kb_active: bool, pad: PadCommand | None, dt: float) -> None:
        kb_on = kb_active and kb.engaged
        pad_on = pad is not None and pad.engaged
        fwd = turn = 0.0
        if kb_on:
            s = 1.0 if kb.shift else self.max_speed
            fwd += kb.forward * s
            turn += kb.turn * s
        if pad_on:
            fwd += pad.forward * self.max_speed
            turn += pad.turn * self.max_speed
        self.last_source = "keyboard" if kb_on else ("pad" if pad_on else "")
        d = self.c.description
        for ch in d.motion_channels:
            v = fwd if ch.name == self.roles.forward else turn if ch.name == self.roles.turn else 0.0
            self.c.set_motion(ch.name, _scale(v, ch.min, ch.max) if (kb_on or pad_on) else 0.0)
        self.c.set_motion_engaged(kb_on or pad_on)
        # A setpoint moves only while this console holds control: one built up beforehand would be
        # sent, whole, in the first Intent after taking it.
        if pad is not None and pad.pan_rate and self.roles.aim and self.c.holds_control:
            self.c.nudge_position(self.roles.aim, pad.pan_rate * dt * self.roles.aim_sign)

    def nudge_aim(self, direction: int) -> None:
        """Q/E: direction +1 = left."""
        if self.roles.aim and self.c.holds_control:
            self.c.nudge_position(self.roles.aim, direction * PAN_KEY_STEP * self.roles.aim_sign)
