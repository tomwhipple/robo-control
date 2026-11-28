"""Controller-side rules (docs/interfaces.md §2), shared by the console and the agent interface.

No Qt here. Inputs come in through a neutral API (`set_motion`, `set_motion_engaged`, `set_position`), so
keyboard, game controller and agent drive the robot the same way; `tick()` is called at 20 Hz by
whoever owns the loop and publishes one Intent only while this controller holds control.
"""
from __future__ import annotations

import json
import threading
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import robo_v1_pb2 as pb
from robo import bus as busmod

INTENT_HZ = 20
STOP_REPEATS = 3
STOP_INTERVAL_S = 0.05

ROLE_NAMES = {pb.ROLE_HUMAN: "human", pb.ROLE_AGENT: "agent", pb.ROLE_UNSPECIFIED: "unknown"}


def role_name(role: int) -> str:
    return ROLE_NAMES.get(role, "unknown")


@dataclass(frozen=True)
class Channel:
    name: str
    min: float
    max: float
    default: float = 0.0
    hold: bool = False
    label: str = ""
    unit: str = ""

    def clamp(self, value: float) -> float:
        return min(self.max, max(self.min, float(value)))


@dataclass(frozen=True)
class ActuatorSpec:
    name: str
    unit: str = ""
    min: float = -1.0
    max: float = 1.0
    label: str = ""


@dataclass(frozen=True)
class SensorSpec:
    name: str
    unit: str = ""
    min: float = 0.0
    max: float = 1.0
    warn_below: float | None = None
    warn_above: float | None = None
    label: str = ""


@dataclass
class RobotDescription:
    """A robot description (docs/interfaces.md §3)."""

    id: str
    name: str
    kind: str
    channels: list[Channel]
    actuators: list[ActuatorSpec]
    sensors: list[SensorSpec]
    power: dict[str, float]
    geometry: dict[str, Any]
    # HOME: each position channel's home value (motion channels are zero at home by definition).
    home: dict[str, float] = field(default_factory=dict)
    raw: dict[str, Any] = field(default_factory=dict)
    path: Path | None = None

    @classmethod
    def load(cls, path: str | Path) -> "RobotDescription":
        path = Path(path)
        desc = cls.from_dict(json.loads(path.read_text()))
        desc.path = path.resolve()
        return desc

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "RobotDescription":
        def pick(klass, item: dict[str, Any]):
            names = klass.__dataclass_fields__.keys()
            return klass(**{k: v for k, v in item.items() if k in names})

        channels = [pick(Channel, c) for c in d.get("intent_channels", [])]
        home = d.get("home", {})
        unknown = set(home) - {c.name for c in channels if c.hold}
        if unknown:
            raise ValueError(f"home names channels that are not position channels: {sorted(unknown)}")
        return cls(
            id=d["id"],
            name=d.get("name", d["id"]),
            kind=d.get("kind", ""),
            channels=channels,
            actuators=[pick(ActuatorSpec, a) for a in d.get("actuators", [])],
            sensors=[pick(SensorSpec, s) for s in d.get("sensors", [])],
            power=dict(d.get("power", {})),
            geometry=dict(d.get("geometry", {})),
            home={c.name: c.clamp(home.get(c.name, c.default)) for c in channels if c.hold},
            raw=d,
        )

    def channel(self, name: str) -> Channel | None:
        return next((c for c in self.channels if c.name == name), None)

    def actuator(self, name: str) -> ActuatorSpec | None:
        return next((a for a in self.actuators if a.name == name), None)

    def sensor(self, name: str) -> SensorSpec | None:
        return next((s for s in self.sensors if s.name == name), None)

    @property
    def motion_channels(self) -> list[Channel]:
        return [c for c in self.channels if not c.hold]

    @property
    def position_channels(self) -> list[Channel]:
        return [c for c in self.channels if c.hold]


def new_controller_id(role: int) -> str:
    return f"{role_name(role)}-{uuid.uuid4().hex[:12]}"


class Controller:
    """One controller of one robot. Thread-safe: bus callbacks arrive on the bus's threads.

    Motion channels are sent as zero unless the motion input is engaged (a motion key held, a stick
    deflected) AND has been seen neutral since control
    was taken, a stop was latched or HOME ran, so a key or stick still deflected at that moment does not
    move the robot until it has been let go once.
    """

    def __init__(
        self,
        bus: busmod.Bus,
        description: RobotDescription,
        *,
        role: int = pb.ROLE_HUMAN,
        label: str = "console",
        controller_id: str | None = None,
        subscribe: bool = True,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.bus = bus
        self.description = description
        self.robot_id = description.id
        self.role = role
        self.label = label
        self.id = controller_id or new_controller_id(role)
        self._clock = clock
        self._keys = {t: busmod.robot_key(self.robot_id, t)
                      for t in ("cmd/intent", "cmd/stop", "cmd/home", "control/request", "control/state", "state",
                                "info")}
        self._lock = threading.RLock()
        self._motion = {c.name: 0.0 for c in description.motion_channels}
        self._positions: dict[str, float | None] = {c.name: None for c in description.position_channels}
        self._engaged = False
        self._armed = False
        self._inhibited = False
        self._suspended = False
        self._want = False
        self._was_holder = False
        self._control: pb.ControlState | None = None
        self._control_rx: float | None = None
        self._state: pb.State | None = None
        self._state_rx: float | None = None
        self._info: pb.Info | None = None
        self._info_rx: float | None = None
        self.last_intent: pb.Intent | None = None
        self.intents_sent = 0
        self.stops_sent = 0
        self.homes_sent = 0
        self._listeners: list[Callable[[str, Any], None]] = []
        self._min_generation = 0
        if subscribe:
            for topic in ("control/state", "state", "info"):
                bus.subscribe(self._keys[topic], self._on_message)
        if hasattr(bus, "on_reconnect"):
            bus.on_reconnect(lambda _generation: self.forget_robot())

    # -- bus input ---------------------------------------------------------------------------------
    def add_listener(self, fn: Callable[[str, Any], None]) -> None:
        """fn(topic, message) after the controller has taken the message in; runs on the bus thread."""
        self._listeners.append(fn)

    def _on_message(self, key: str, msg: Any) -> None:
        if getattr(self.bus, "delivering_generation", 0) < self._min_generation:
            return
        topic = busmod.topic_of(key)[1]
        self.handle(topic, msg)
        for fn in list(self._listeners):
            fn(topic, msg)

    def handle(self, topic: str, msg: Any) -> None:
        now = self._clock()
        with self._lock:
            if topic == "control/state":
                if msg.stopped and not (self._control and self._control.stopped):
                    self._armed = False
                self._control, self._control_rx = msg, now
                holder = self._holds()
                if holder and not self._was_holder:
                    self._armed = False
                self._was_holder = holder
            elif topic == "state":
                self._state, self._state_rx = msg, now
            elif topic == "info":
                self._info, self._info_rx = msg, now

    def forget_robot(self, min_generation: int | None = None) -> None:
        """Drop everything learned from the robot and stop wanting control: the bus now leads somewhere
        else (Bus.reconnect calls this), and control is never carried across a reconnect. With
        min_generation, messages from older bus generations are ignored from now on."""
        with self._lock:
            if min_generation is not None:
                self._min_generation = min_generation
            self._want = False
            self._was_holder = False
            self._armed = False
            self._control = self._control_rx = None
            self._state = self._state_rx = None
            self._info = self._info_rx = None
            for k in self._motion:
                self._motion[k] = 0.0
            for k in self._positions:
                self._positions[k] = None

    # -- what the bus says -------------------------------------------------------------------------
    def _holds(self) -> bool:
        return self._want and self._control is not None and self._control.holder_id == self.id

    @property
    def holds_control(self) -> bool:
        with self._lock:
            return self._holds()

    @property
    def wants_control(self) -> bool:
        return self._want

    @property
    def control_state(self) -> pb.ControlState | None:
        return self._control

    @property
    def stopped(self) -> bool:
        c = self._control
        return bool(c and c.stopped)

    @property
    def state(self) -> pb.State | None:
        return self._state

    @property
    def at_home(self) -> bool:
        """The last State says the robot is in its HOME state."""
        s = self._state
        return bool(s and s.at_home)

    @property
    def can_home(self) -> bool:
        """HOME is a motion command: only while holding control and with no stop latched."""
        with self._lock:
            return self._holds() and not self.stopped

    @property
    def info(self) -> pb.Info | None:
        return self._info

    def link_age_s(self, now: float | None = None) -> float | None:
        """Seconds since the last State, or None if none has arrived."""
        rx = self._state_rx
        return None if rx is None else (now if now is not None else self._clock()) - rx

    def control_age_s(self, now: float | None = None) -> float | None:
        rx = self._control_rx
        return None if rx is None else (now if now is not None else self._clock()) - rx

    @property
    def armed(self) -> bool:
        return self._armed

    # -- inputs ------------------------------------------------------------------------------------
    def set_motion(self, channel: str, value: float) -> None:
        ch = self.description.channel(channel)
        if ch is None or ch.hold:
            raise KeyError(f"{channel!r} is not a motion channel of {self.robot_id}")
        with self._lock:
            self._motion[channel] = ch.clamp(value)

    def set_motion_engaged(self, engaged: bool) -> None:
        """engaged: the motion input is live (key held, stick out of its deadzone)."""
        with self._lock:
            self._engaged = bool(engaged)
            if not engaged and not self._inhibited:
                self._armed = True

    def set_input_inhibited(self, inhibited: bool) -> None:
        """While inhibited the Intent stream continues but motion is zero and setpoints do not change.

        Entering disarms, and nothing arms while inhibited, so after leaving, motion stays zero until the
        motion input has been neutral once (as after a take or a stop).
        """
        with self._lock:
            self._inhibited = bool(inhibited)
            if inhibited:
                self._armed = False

    @property
    def input_inhibited(self) -> bool:
        return self._inhibited

    def set_position(self, channel: str, value: float) -> None:
        ch = self.description.channel(channel)
        if ch is None or not ch.hold:
            raise KeyError(f"{channel!r} is not a position channel of {self.robot_id}")
        with self._lock:
            if self._inhibited:
                return
            self._positions[channel] = ch.clamp(value)

    def position(self, channel: str) -> float:
        """The setpoint; before one is set, the robot's applied value, else the default."""
        with self._lock:
            value = self._positions.get(channel)
            if value is not None:
                return value
            if self._state is not None:
                for a in self._state.actuators:
                    if a.name == channel:
                        return a.applied
            ch = self.description.channel(channel)
            return ch.default if ch else 0.0

    def position_set(self, channel: str) -> bool:
        return self._positions.get(channel) is not None

    def nudge_position(self, channel: str, delta: float) -> None:
        with self._lock:
            self.set_position(channel, self.position(channel) + delta)

    def motion(self) -> dict[str, float]:
        with self._lock:
            return dict(self._motion)

    @property
    def motion_engaged(self) -> bool:
        return self._engaged

    # -- commands ----------------------------------------------------------------------------------
    def _request(self, action: int) -> None:
        self.bus.publish(self._keys["control/request"], pb.ControlRequest(
            controller_id=self.id, role=self.role, action=action, label=self.label))

    def set_suspended(self, suspended: bool) -> None:
        """While suspended `take()` and `home()` do nothing (the console is leaving this robot); Stop and
        release still work."""
        with self._lock:
            self._suspended = bool(suspended)

    @property
    def suspended(self) -> bool:
        return self._suspended

    def take(self) -> None:
        with self._lock:
            if self._suspended:
                return
            self._want = True
            self._armed = False
        self._request(pb.ControlRequest.ACTION_TAKE)

    def release(self) -> None:
        with self._lock:
            self._want = False
            self._was_holder = False
            for k in self._motion:
                self._motion[k] = 0.0
        self._request(pb.ControlRequest.ACTION_RELEASE)

    def _publish_stop(self, reason: str) -> None:
        self.bus.publish(self._keys["cmd/stop"], pb.Stop(sender_id=self.id, reason=reason))
        self.stops_sent += 1

    def stop(self, reason: str = "operator", wait: bool = False) -> None:
        """Publish Stop now and twice more 50 ms apart; with wait=False the repeats run on a thread."""
        with self._lock:
            self._armed = False
        self._publish_stop(reason)

        def repeats() -> None:
            for _ in range(STOP_REPEATS - 1):
                time.sleep(STOP_INTERVAL_S)
                try:
                    self._publish_stop(reason)
                except Exception:
                    return  # the bus is closing: the first Stop has gone out

        if wait:
            repeats()
        else:
            threading.Thread(target=repeats, name="stop-repeat", daemon=True).start()

    def home(self) -> bool:
        """Publish Home if this controller holds control and no stop is latched; False (nothing sent)
        otherwise. Every position setpoint becomes its home value, so the next Intents carry home, and
        motion is disarmed as after a take or a stop."""
        with self._lock:
            if self._suspended or not self.can_home:
                return False
            self._armed = False
            for k in self._motion:
                self._motion[k] = 0.0
            for c in self.description.position_channels:
                self._positions[c.name] = self.description.home.get(c.name, c.default)
        self.bus.publish(self._keys["cmd/home"], pb.Home(controller_id=self.id))
        self.homes_sent += 1
        return True

    def shutdown(self, reason: str = "controller shutdown") -> None:
        """Stop, then release control."""
        self.stop(reason, wait=True)
        self.release()

    def tick(self, now: float | None = None) -> pb.Intent | None:
        """Build and publish one Intent if this controller holds control; returns it, else None."""
        with self._lock:
            if not self._holds():
                return None
            if not self._engaged and not self._inhibited:
                self._armed = True
            live = self._engaged and self._armed and not self.stopped and not self._inhibited
            msg = pb.Intent(controller_id=self.id)
            for c in self.description.motion_channels:
                msg.channels[c.name] = c.clamp(self._motion[c.name]) if live else 0.0
            for name, value in self._positions.items():
                if value is not None:
                    msg.channels[name] = value
        self.bus.publish(self._keys["cmd/intent"], msg)
        self.last_intent = msg
        self.intents_sent += 1
        return msg
