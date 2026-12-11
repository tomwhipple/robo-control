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
# The adapter's HOME_TIMEOUT when its Info does not say (`home_timeout_ms` in Info.limits): the rover's.
HOME_TIMEOUT_S = 3.0

# Arming (docs/interfaces.md §3): a robot that must be armed before it moves has a position channel of
# this name, 0 or 1. Its adapter acts on the holder's edges and shows the robot's arm level as the flag
# ARMED in State.flags. It is set only by `Controller.set_arm`, never by a generic position input.
ARM_CHANNEL = "arm"
ARMED_FLAG = "ARMED"
# An ARM the robot has not answered with ARMED within this is taken as refused: the setpoint drops back
# to 0, so the next ARM is a fresh 0->1 edge.
ARM_CONFIRM_S = 2.0
ARM_REASON_EVENTS = ("BENCH_REASON", "BENCHED")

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
    # The most of this channel's range a held key asks for (Shift: full keyboard speed), 0..1; the
    # console's max-speed scale applies below it. 1.0: the whole range (the rover).
    key_scale: float = 1.0

    def clamp(self, value: float) -> float:
        return min(self.max, max(self.min, float(value)))

    @property
    def key_fraction(self) -> float:
        try:
            k = float(self.key_scale)
        except (TypeError, ValueError):
            return 1.0
        return min(1.0, max(0.0, k))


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

    @property
    def has_mapper(self) -> bool:
        """Whether the robot has a mapper (the Map tab is always there for it). The description says so with
        `"mapper": true|false`; one that says nothing has a mapper when it is a `diff_drive` robot (the rover's roverslam),
        which is how the rover's description reads today (docs/interfaces.md §3)."""
        flag = self.raw.get("mapper")
        return bool(flag) if flag is not None else self.kind == "diff_drive"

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

    @property
    def arm_channel(self) -> Channel | None:
        """The `arm` position channel of a robot that must be armed before it moves, else None."""
        c = self.channel(ARM_CHANNEL)
        return c if c is not None and c.hold else None


def new_controller_id(role: int) -> str:
    return f"{role_name(role)}-{uuid.uuid4().hex[:12]}"


@dataclass(frozen=True)
class ArmStatus:
    """What a console shows of arming: the robot's word, not the setpoint."""

    robot_armed: bool | None   # ARMED in the latest State.flags; None: no State yet
    mode: str                  # the latest State.mode ("" before one)
    setpoint: float | None     # what this controller's Intents carry on `arm` (None: nothing yet)
    pending: bool              # ARM asked, ARMED not seen yet
    reason_code: str           # the latest BENCH_REASON or BENCHED event
    reason: str
    self_benched: bool         # the robot benched itself (or did not arm) while this controller asked for 1
    waiting: bool = False      # holding control, this hold's first `arm` not yet recorded by the adapter
    out_of_step: bool = False  # ARMED for ARM_CONFIRM_S while the setpoint is 0: DISARM sends STOP


def home_timeout_s(info: pb.Info | None) -> float:
    """How long the adapter gives a Home before it says HOME_TIMEOUT: Info.limits `home_timeout_ms`
    when it says (the biped's 20 s servo reset), else HOME_TIMEOUT_S (the rover's 3 s)."""
    try:
        ms = float(info.limits["home_timeout_ms"]) if info is not None else 0.0
    except (KeyError, ValueError):
        ms = 0.0
    return ms / 1000.0 if ms > 0 else HOME_TIMEOUT_S


class Controller:
    """One controller of one robot. Thread-safe: bus callbacks arrive on the bus's threads.

    Motion channels are sent as zero unless the motion input is engaged (a motion key held, a stick
    deflected) AND has been seen neutral since control
    was taken, a stop was latched or HOME ran, so a key or stick still deflected at that moment does not
    move the robot until it has been let go once.

    A robot with an `arm` channel (ARM_CHANNEL) is armed only through `set_arm`, by a human controller
    holding control with no stop latched. From every take until a State has been received after the
    grant, the setpoint is unknown (None): Intents carry no `arm` (the adapter records nothing for an
    absent channel) and `can_arm` is False. That first State sets it from the robot's own word (State.flags
    ARMED), so the value the adapter records at the take always agrees with what the adapter itself just
    said; ARM / DISARM wait until a State's `last_intent_seq` shows the adapter relayed (so recorded) one of
    the Intents carrying it. It falls to 0 when a stop latches, at HOME, and whenever the robot benches itself while it was 1,
    so the next ARM is a fresh 0->1 edge.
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
        self._arm_ch = description.arm_channel
        self._arm_flag = False                     # ARMED in the latest State
        self._arm_asked: float | None = None       # when ARM asked for 1 and ARMED has not been seen since
        self._arm_reason = ("", "")                # (code, text) of the latest BENCH_REASON / BENCHED
        self._self_benched = False
        self._arm_wait_state = False               # a take: the setpoint waits for a State after the grant
        self._arm_seq: tuple[int, int] | None = None   # (first, last) seq of this hold's Intents carrying arm
        self._arm_recorded = False                 # a State says the adapter relayed one of them
        self._arm_mismatch_since: float | None = None   # ARMED while the setpoint is 0 and nothing asked
        self._listeners: list[Callable[[str, Any], None]] = []
        if subscribe:
            topics = ["control/state", "state", "info"]
            if self._arm_ch is not None:
                self._keys["event"] = busmod.robot_key(self.robot_id, "event")
                topics.append("event")
            for topic in topics:
                bus.subscribe(self._keys[topic], self._on_message)

    # -- bus input ---------------------------------------------------------------------------------
    def add_listener(self, fn: Callable[[str, Any], None]) -> None:
        """fn(topic, message) after the controller has taken the message in; runs on the bus thread."""
        self._listeners.append(fn)

    def _on_message(self, key: str, msg: Any) -> None:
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
                    self._arm_set(0.0)          # a stop benches the robot
                self._control, self._control_rx = msg, now
                holder = self._holds()
                if holder and not self._was_holder:
                    self._armed = False
                    self._arm_unknown()         # granted (again): wait for a State after the grant
                self._was_holder = holder
            elif topic == "state":
                self._state, self._state_rx = msg, now
                if self._arm_wait_state and self._holds():
                    self._arm_from_robot()      # the first State since the grant
                elif self._arm_seq is not None and not self._arm_recorded:
                    first, last = self._arm_seq
                    self._arm_recorded = first <= msg.last_intent_seq <= last
                self._arm_follow(now)
            elif topic == "info":
                self._info, self._info_rx = msg, now
            elif topic == "event":
                if msg.code in ARM_REASON_EVENTS:
                    self._arm_reason = (msg.code, msg.text)

    # -- arming ------------------------------------------------------------------------------------
    def _arm_set(self, value: float) -> None:
        if self._arm_ch is not None and self._positions.get(ARM_CHANNEL) is not None:
            self._positions[ARM_CHANNEL] = value
        self._arm_asked = None

    def _arm_unknown(self) -> None:
        """At a take and at every grant: the adapter forgets the holder's arm record, and a State from
        before the grant may be out of date, so the setpoint is unknown until a State arrives after it."""
        if self._arm_ch is None:
            return
        self._positions[ARM_CHANNEL] = None
        self._arm_wait_state = True
        self._arm_asked = None
        self._arm_mismatch_since = None
        self._arm_seq = None
        self._arm_recorded = False

    def _arm_from_robot(self) -> None:
        """The first State after the grant: the setpoint is what the robot says it is, so the first `arm`
        sent (which the adapter only records) agrees with what the adapter itself just said."""
        armed = bool(self._state is not None and ARMED_FLAG in self._state.flags)
        self._positions[ARM_CHANNEL] = 1.0 if armed else 0.0
        self._arm_flag = armed
        self._arm_asked = None
        self._arm_wait_state = False

    def _arm_follow(self, now: float) -> None:
        """The setpoint follows the robot down: when ARMED goes away while it is 1 (a refusal, a fall, a
        stop, HOME), or ARMED never came within ARM_CONFIRM_S of an ARM, it becomes 0, so the next ARM is
        a fresh 0->1 edge.

        It never follows the robot up. ARMED while the setpoint is 0 and nothing was asked cannot last
        while this controller holds control: the adapter's arm record and its lease live in the same
        process and are forgotten together. An adapter that restarts (and adopts a running robot as
        armed) has no holder, so this controller's hold is lost, it sends nothing, and a take starts
        again from the first State after the new grant. A State already on its way when DISARM went out
        can show ARMED for a moment, so following up would re-arm a robot just benched. If it lasts
        longer than ARM_CONFIRM_S anyway, the robot is armed against a record of 0 that DISARM cannot
        move (0 -> 0 is no edge): `out_of_step`, and DISARM then sends STOP, which benches it."""
        if self._arm_ch is None or self._positions.get(ARM_CHANNEL) is None:
            return
        armed = bool(self._state is not None and ARMED_FLAG in self._state.flags)
        if armed:
            self._arm_asked = None
        elif self._positions.get(ARM_CHANNEL) == 1.0:
            asked = self._arm_asked
            if self._arm_flag or asked is None or now - asked > ARM_CONFIRM_S:
                self._positions[ARM_CHANNEL] = 0.0
                self._arm_asked = None
                self._self_benched = True
        if armed and self._positions.get(ARM_CHANNEL) == 0.0:
            if self._arm_mismatch_since is None:
                self._arm_mismatch_since = now
        else:
            self._arm_mismatch_since = None
        self._arm_flag = armed

    def _out_of_step(self, now: float) -> bool:
        since = self._arm_mismatch_since
        return since is not None and now - since > ARM_CONFIRM_S

    @property
    def has_arm(self) -> bool:
        return self._arm_ch is not None

    @property
    def can_arm(self) -> bool:
        """ARM / DISARM: a human holding control with no stop latched, on a robot with an `arm` channel,
        once the adapter has recorded this hold's first `arm`: a State since the grant set the setpoint,
        and a later State's `last_intent_seq` is one of this hold's Intents carrying it. Changing the
        setpoint before that could make the value the adapter records disagree with the robot (DISARM
        recorded as 0 against an armed robot: no edge, ever)."""
        with self._lock:
            return (self._arm_ch is not None and self.role == pb.ROLE_HUMAN and self._holds()
                    and not self.stopped and self._positions.get(ARM_CHANNEL) is not None
                    and self._arm_recorded)

    def set_arm(self, on: bool) -> bool:
        """ARM (1) or DISARM (0): the arm setpoint the next Intents carry. False, and nothing changes,
        unless `can_arm`. Arming a robot is a person's deliberate act: no other input reaches `arm`.
        DISARM while `out_of_step` (_arm_follow) sends STOP instead, the one way left to bench it."""
        with self._lock:
            if not self.can_arm:
                return False
            if not on and self._out_of_step(self._clock()):
                stop = True
            else:
                stop = False
                self._positions[ARM_CHANNEL] = 1.0 if on else 0.0
                self._arm_asked = self._clock() if on and not self._arm_flag else None
                if on:
                    self._self_benched = False
        if stop:
            self.stop("DISARM: the robot is armed but its adapter's arm record is 0", wait=False)
        return True

    def arm_status(self) -> ArmStatus | None:
        if self._arm_ch is None:
            return None
        with self._lock:
            st = self._state
            sp = self._positions.get(ARM_CHANNEL)
            return ArmStatus(robot_armed=None if st is None else ARMED_FLAG in st.flags,
                             mode=st.mode if st is not None else "", setpoint=sp,
                             pending=self._arm_asked is not None, reason_code=self._arm_reason[0],
                             reason=self._arm_reason[1], self_benched=self._self_benched,
                             waiting=self._holds() and not self._arm_recorded,
                             out_of_step=self._out_of_step(self._clock()))

    def clear_self_benched(self) -> None:
        self._self_benched = False

    def home_timeout_s(self) -> float:
        """How long the robot's adapter gives a Home (its Info says; else the rover's 3 s)."""
        return home_timeout_s(self._info)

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
        if ch.name == ARM_CHANNEL:
            raise KeyError(f"{channel!r} is set only by ARM / DISARM (Controller.set_arm)")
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

    def take(self) -> None:
        with self._lock:
            self._want = True
            self._armed = False
            # The adapter forgets the holder's arm record at every granted take (a re-take to clear a
            # stop too): start again from the robot's word, in the first State after the grant.
            self._arm_unknown()
        self._request(pb.ControlRequest.ACTION_TAKE)

    def release(self, notify: bool = True) -> None:
        """Give control up: ACTION_RELEASE. notify=False when control is already lost (pre-empted, expired):
        stop wanting it without telling the adapter."""
        with self._lock:
            self._want = False
            self._was_holder = False
            for k in self._motion:
                self._motion[k] = 0.0
        if notify:
            self._request(pb.ControlRequest.ACTION_RELEASE)

    def _publish_stop(self, reason: str) -> None:
        self.bus.publish(self._keys["cmd/stop"], pb.Stop(sender_id=self.id, reason=reason))
        self.stops_sent += 1

    def stop(self, reason: str = "operator", wait: bool = False) -> None:
        """Publish Stop now and twice more 50 ms apart; with wait=False the repeats run on a thread."""
        with self._lock:
            self._armed = False
            self._arm_set(0.0)              # a stop benches the robot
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
            if not self.can_home:
                return False
            self._armed = False
            for k in self._motion:
                self._motion[k] = 0.0
            for c in self.description.position_channels:
                if c.name == ARM_CHANNEL and self._positions.get(c.name) is None:
                    continue                # still waiting for the first State after the grant
                self._positions[c.name] = self.description.home.get(c.name, c.default)
            self._arm_asked = None          # HOME benches and never arms: `arm` is at its home, 0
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
            self._arm_follow(self._clock())
            if not self._engaged and not self._inhibited:
                self._armed = True
            live = self._engaged and self._armed and not self.stopped and not self._inhibited
            msg = pb.Intent(controller_id=self.id)
            for c in self.description.motion_channels:
                msg.channels[c.name] = c.clamp(self._motion[c.name]) if live else 0.0
            for name, value in self._positions.items():
                if value is not None:
                    msg.channels[name] = value
        self.bus.publish(self._keys["cmd/intent"], msg)     # stamps msg.header.seq
        if ARM_CHANNEL in msg.channels and self._arm_ch is not None:
            with self._lock:
                if self._arm_seq is None:
                    self._arm_seq = (msg.header.seq, msg.header.seq)
                else:
                    self._arm_seq = (self._arm_seq[0], msg.header.seq)
        self.last_intent = msg
        self.intents_sent += 1
        return msg
