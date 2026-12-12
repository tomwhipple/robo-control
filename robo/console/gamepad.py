"""Game controllers: a small backend interface, the pygame/SDL backend, and the pad-to-command mapping.

Controls are named as in SDL's GameController API (positional: `a` is the south face button and `b`
the east one on every pad), so a mapping works across Xbox, PlayStation and Nintendo layouts.
pygame runs with no window of its own; SDL events are pumped from the console's Qt timer.
"""
from __future__ import annotations

import os
import time
from dataclasses import asdict, dataclass, field
from typing import Protocol

# Before pygame/SDL loads: no pygame window, pads readable while the console is not focused,
# buttons by position rather than by printed label.
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("SDL_GAMECONTROLLER_USE_BUTTON_LABELS", "0")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

RESCAN_S = 2.0
BUTTONS = ["a", "b", "x", "y", "back", "guide", "start", "leftstick", "rightstick", "leftshoulder",
           "rightshoulder", "dpup", "dpdown", "dpleft", "dpright"]
AXES = ["leftx", "lefty", "rightx", "righty", "lefttrigger", "righttrigger"]
# Names for the face and system controls under each printed-label convention. Mapping is positional
# (SDL GameController layout); only the text and the drawing change with the label set.
LABEL_SETS = {
    "xbox": "Xbox (A south, B east, X west, Y north)",
    "nintendo": "Nintendo (B south, A east, Y west, X north)",
    "playstation": "PlayStation (cross, circle, square, triangle)",
}
DEFAULT_LABELS = "xbox"
FACE_CAPS = {   # SDL position -> printed cap
    "xbox": {"a": "A", "b": "B", "x": "X", "y": "Y"},
    "nintendo": {"a": "B", "b": "A", "x": "Y", "y": "X"},
    "playstation": {"a": "✕", "b": "○", "x": "□", "y": "△"},
}
_SYSTEM = {   # back, start, guide, left/right bumper, left/right trigger
    "xbox": ("View", "Menu", "Home", ("LB", "RB"), ("LT", "RT")),
    "nintendo": ("−", "+", "Home", ("L", "R"), ("ZL", "ZR")),
    "playstation": ("Create", "Options", "PS", ("L1", "R1"), ("L2", "R2")),
}


def system_caps(labels: str) -> dict[str, str]:
    back, start, guide, (lb, rb), (lt, rt) = _SYSTEM[labels if labels in _SYSTEM else DEFAULT_LABELS]
    return {"back": back, "start": start, "guide": guide, "leftshoulder": lb, "rightshoulder": rb,
            "lefttrigger": lt, "righttrigger": rt}


def button_labels(labels: str = DEFAULT_LABELS) -> dict[str, str]:
    labels = labels if labels in LABEL_SETS else DEFAULT_LABELS
    caps, sys_ = FACE_CAPS[labels], system_caps(labels)
    out = {"a": f"south face ({caps['a']})", "b": f"east face ({caps['b']})",
           "x": f"west face ({caps['x']})", "y": f"north face ({caps['y']})",
           "back": f"back ({sys_['back']})", "guide": f"guide ({sys_['guide']})",
           "start": f"start ({sys_['start']})", "leftstick": "left stick click", "rightstick": "right stick click",
           "leftshoulder": f"left bumper ({sys_['leftshoulder']})",
           "rightshoulder": f"right bumper ({sys_['rightshoulder']})",
           "dpup": "d-pad up", "dpdown": "d-pad down", "dpleft": "d-pad left", "dpright": "d-pad right"}
    return out


def axis_labels(labels: str = DEFAULT_LABELS) -> dict[str, str]:
    sys_ = system_caps(labels if labels in LABEL_SETS else DEFAULT_LABELS)
    return {"leftx": "left stick X", "lefty": "left stick Y", "rightx": "right stick X",
            "righty": "right stick Y", "lefttrigger": f"left trigger ({sys_['lefttrigger']})",
            "righttrigger": f"right trigger ({sys_['righttrigger']})"}


# Joysticks SDL has no GameController mapping for: assume the common Xbox-style raw order.
RAW_BUTTONS = {"a": 0, "b": 1, "x": 2, "y": 3, "leftshoulder": 4, "rightshoulder": 5, "back": 6, "start": 7,
               "guide": 8, "leftstick": 9, "rightstick": 10}
RAW_AXES = {"leftx": 0, "lefty": 1, "rightx": 3, "righty": 4, "lefttrigger": 2, "righttrigger": 5}


@dataclass(frozen=True)
class PadInfo:
    key: str        # unique while connected
    guid: str
    ordinal: int    # among connected pads with the same guid
    name: str
    mapped: bool    # SDL knows its layout

    @property
    def lock_name(self) -> str:
        return f"{self.guid}-{self.ordinal}"


@dataclass
class PadSnapshot:
    axes: dict[str, float]      # sticks -1..1 (down/right positive), triggers 0..1
    buttons: dict[str, bool]


class PadBackend(Protocol):
    def poll(self) -> None: ...
    def pads(self) -> list[PadInfo]: ...
    def read(self, key: str) -> PadSnapshot | None: ...


class NullBackend:
    """No game-controller support (pygame missing or SDL failed)."""

    error = ""

    def poll(self) -> None:
        pass

    def pads(self) -> list[PadInfo]:
        return []

    def read(self, key: str) -> PadSnapshot | None:
        return None


class PygameBackend:
    def __init__(self) -> None:
        import pygame
        import pygame._sdl2.controller as sdl_controller
        self.pg, self.sc = pygame, sdl_controller
        pygame.display.init()
        pygame.joystick.init()
        sdl_controller.init()
        self._devices: dict[str, tuple[PadInfo, object]] = {}
        self._dirty = True
        self._next_rescan = 0.0

    def poll(self) -> None:
        pg = self.pg
        for ev in pg.event.get():
            if ev.type in (pg.JOYDEVICEADDED, pg.JOYDEVICEREMOVED, pg.CONTROLLERDEVICEADDED,
                           pg.CONTROLLERDEVICEREMOVED):
                self._dirty = True
        now = time.monotonic()
        if now >= self._next_rescan:   # also re-enumerate periodically, should an event be missed
            self._next_rescan = now + RESCAN_S
            self._dirty = True
        if self._dirty:
            self._rescan()

    def _rescan(self) -> None:
        self._dirty = False
        pg, sc = self.pg, self.sc
        seen: dict[str, tuple[PadInfo, object]] = {}
        ordinals: dict[str, int] = {}
        for i in range(pg.joystick.get_count()):
            try:
                js = pg.joystick.Joystick(i)
                guid, iid = js.get_guid(), js.get_instance_id()
                key = f"sdl{iid}"
                if key in self._devices:
                    info, dev = self._devices[key]
                    info = PadInfo(key, guid, ordinals.get(guid, 0), info.name, info.mapped)
                elif sc.is_controller(i):
                    dev = sc.Controller(i)
                    info = PadInfo(key, guid, ordinals.get(guid, 0), dev.name, True)
                else:
                    js.init()
                    dev = js
                    info = PadInfo(key, guid, ordinals.get(guid, 0), js.get_name(), False)
            except Exception:
                continue
            ordinals[guid] = ordinals.get(guid, 0) + 1
            seen[key] = (info, dev)
        self._devices = seen

    def pads(self) -> list[PadInfo]:
        return [info for info, _ in self._devices.values()]

    def read(self, key: str) -> PadSnapshot | None:
        entry = self._devices.get(key)
        if entry is None:
            return None
        info, dev = entry
        try:
            if info.mapped:
                if not dev.attached():
                    return None
                axes = {}
                for i, name in enumerate(AXES):
                    v = dev.get_axis(i) / 32767.0
                    axes[name] = max(-1.0, min(1.0, v))
                buttons = {name: bool(dev.get_button(i)) for i, name in enumerate(BUTTONS)}
            else:
                n_ax, n_bt = dev.get_numaxes(), dev.get_numbuttons()
                axes = {n: (dev.get_axis(i) if i < n_ax else 0.0) for n, i in RAW_AXES.items()}
                for t in ("lefttrigger", "righttrigger"):
                    axes[t] = (axes[t] + 1) / 2 if RAW_AXES[t] < n_ax else 0.0
                buttons = {n: (bool(dev.get_button(i)) if i < n_bt else False) for n, i in RAW_BUTTONS.items()}
                hat = dev.get_hat(0) if dev.get_numhats() else (0, 0)
                buttons.update(dpleft=hat[0] < 0, dpright=hat[0] > 0, dpup=hat[1] > 0, dpdown=hat[1] < 0)
        except Exception:
            self._dirty = True
            return None
        return PadSnapshot(axes, buttons)


def open_backend() -> PadBackend:
    try:
        return PygameBackend()
    except Exception as err:  # no pygame, or SDL could not start: the console works without a pad
        b = NullBackend()
        b.error = str(err)
        return b


@dataclass
class PadMapping:
    linear: str = "lefty"
    linear_invert: bool = True      # stick up reads negative; up = forward
    angular: str = "rightx"
    angular_invert: bool = True     # stick right reads positive; left = positive turn
    single_stick: bool = False      # linear/angular on the left stick (and no sideways)
    strafe: str = "leftx"           # sideways, on a robot that has it (`vy`)
    strafe_invert: bool = True      # stick right reads positive; left = positive sideways
    pan_left: str = "dpleft"
    pan_right: str = "dpright"
    stop: str = "b"
    take: str = "start"             # "take / release control": the key stays `take` (saved mappings keep working)
    home: str = "y"
    deadzone: float = 0.12
    pan_rate: float = 90.0          # deg/s (channel units/s) while a pan button is held

    @classmethod
    def defaults(cls, vertical_aim: bool = False) -> "PadMapping":
        """The default mapping. vertical_aim: the aim channel moves up and down (the biped's crouch), so
        its buttons are d-pad up (+) and down (-), not left and right (the rover's pan)."""
        return cls(pan_left="dpup", pan_right="dpdown") if vertical_aim else cls()

    @classmethod
    def from_dict(cls, d: dict, vertical_aim: bool = False) -> "PadMapping":
        names = cls.__dataclass_fields__.keys()
        return cls(**{**asdict(cls.defaults(vertical_aim)), **{k: v for k, v in d.items() if k in names}})

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class PadCommand:
    engaged: bool = False   # a motion axis is outside the deadzone: the sprung stick is the hold-to-drive
    forward: float = 0.0    # -1..1 before the speed scale
    turn: float = 0.0
    strafe: float = 0.0     # -1..1, + = left; read only for a robot with a sideways channel
    pan_rate: float = 0.0   # degrees per second of a 180-degree pan, + = towards the channel's max
    stop: bool = False      # rising edge
    take: bool = False      # rising edge: the window takes control, or releases it while it holds it
    home: bool = False      # rising edge
    held: dict[str, bool] = field(default_factory=dict)


def _dz(v: float, deadzone: float) -> float:
    """Zero inside the deadzone; outside, rescaled so the output ramps from zero at its edge."""
    if abs(v) <= deadzone:
        return 0.0
    return (abs(v) - deadzone) / (1 - deadzone) * (1 if v > 0 else -1)


class PadReader:
    """Turns snapshots into commands, with edge detection for STOP, TAKE and HOME."""

    def __init__(self, mapping: PadMapping, strafe: bool = False) -> None:
        self.mapping = mapping
        self.strafe = strafe        # the robot has a sideways channel: read the sideways axis
        self._prev: dict[str, bool] = {}

    def reset(self) -> None:
        self._prev = {}

    def command(self, snap: PadSnapshot | None) -> PadCommand:
        if snap is None:
            self._prev = {}
            return PadCommand()
        m = self.mapping
        b, a = snap.buttons, snap.axes
        stop_now, take_now, home_now = b.get(m.stop, False), b.get(m.take, False), b.get(m.home, False)
        cmd = PadCommand(
            stop=stop_now and not self._prev.get("stop", False),
            take=take_now and not self._prev.get("take", False),
            home=home_now and not self._prev.get("home", False),
        )
        self._prev = {"stop": stop_now, "take": take_now, "home": home_now}
        strafe = 0.0
        if m.single_stick:
            fwd, turn = -a.get("lefty", 0.0), -a.get("leftx", 0.0)
        else:
            fwd = a.get(m.linear, 0.0) * (-1 if m.linear_invert else 1)
            turn = a.get(m.angular, 0.0) * (-1 if m.angular_invert else 1)
            if self.strafe and m.strafe not in (m.linear, m.angular):
                strafe = a.get(m.strafe, 0.0) * (-1 if m.strafe_invert else 1)
        # Pan comes from the two pan buttons only: a stick that rests off centre must not aim the robot.
        cmd.pan_rate = (b.get(m.pan_left, False) - b.get(m.pan_right, False)) * m.pan_rate
        cmd.forward, cmd.turn = _dz(fwd, m.deadzone), _dz(turn, m.deadzone)
        cmd.strafe = _dz(strafe, m.deadzone)
        cmd.engaged = cmd.forward != 0.0 or cmd.turn != 0.0 or cmd.strafe != 0.0
        return cmd
