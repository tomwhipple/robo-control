"""A test double of a robot adapter on the bus (docs/interfaces.md §2, §5) for a diff-drive robot.

It applies the adapter-side control rules, fakes the firmware (PWM limit, the range cap on forward speed,
300 ms command timeout, low pack; a pan that moves to its target at 62.5 deg/s, stops at its edges and halts
on S) and publishes State/Info/ControlState/Event, recording everything it received and every command it
"sent to the firmware" so tests can assert behaviour on the wire. The real rules live in core/ (C++); this
is only a stand-in for tests and manual console runs:

    python -m robo.testing.fake_adapter --robot-id rover [--cameras] [--demo-agent]
"""
from __future__ import annotations

import argparse
import math
import queue
import random
import signal
import socket
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.controller import RobotDescription, role_name

DEFAULT_DESCRIPTION = Path(__file__).with_name("fake_rover.json")
LEASE_TIMEOUT_S = 3.0
CMD_TIMEOUT_S = 0.3
STATE_PERIOD_S = 0.05
CONTROL_PERIOD_S = 0.5
INFO_PERIOD_S = 2.0
NO_ECHO_CM = 999
RAMP_PWM_PER_S = 900.0
PAN_DEG_PER_S = 62.5
PAN_EDGE_DEG = 75.0    # the rover firmware's pan edges, either side of straight ahead
# The rover firmware's range cap (its rover_core.h): inside SLOW_CM a net-forward command is scaled so
# the larger wheel is at most a cap that falls from PWM_MAX at SLOW_CM to CREEP_PWM at CREEP_CM, and stays
# there below it. Reverse and pivots are not capped; nothing is refused for range.
SLOW_CM = 80.0
CREEP_CM = 10.0
CREEP_PWM = 60.0
HOME_TIMEOUT_S = 3.0
COMMAND_TOPICS = ("control/request", "cmd/intent", "cmd/stop", "cmd/home")


@dataclass
class Received:
    t: float          # monotonic receipt time
    topic: str
    msg: Any


@dataclass
class Relayed:
    t: float
    controller_id: str
    seq: int
    channels: dict[str, float]


class World:
    """A rectangular room for --world runs: the rover's pose and what the range sensor sees."""

    def __init__(self, width_m: float = 5.0, depth_m: float = 4.0) -> None:
        self.w, self.d = width_m, depth_m
        self.x, self.y, self.heading = 1.2, 2.0, 0.0

    def step(self, left_pwm: float, right_pwm: float, pwm_max: float, track_m: float, dt: float) -> None:
        vmax = 0.4
        vl, vr = left_pwm / pwm_max * vmax, right_pwm / pwm_max * vmax
        v, w = (vl + vr) / 2, (vr - vl) / track_m
        self.heading = (self.heading + w * dt) % (2 * math.pi)
        r = 0.1
        self.x = min(self.w - r, max(r, self.x + v * math.cos(self.heading) * dt))
        self.y = min(self.d - r, max(r, self.y + v * math.sin(self.heading) * dt))

    def range_cm(self, sensor_x_m: float = 0.1) -> float:
        c, s = math.cos(self.heading), math.sin(self.heading)
        px, py = self.x + c * sensor_x_m, self.y + s * sensor_x_m
        hits = []
        if c > 1e-9:
            hits.append((self.w - px) / c)
        if c < -1e-9:
            hits.append(-px / c)
        if s > 1e-9:
            hits.append((self.d - py) / s)
        if s < -1e-9:
            hits.append(-py / s)
        return max(0.0, min(hits)) * 100


class FakeAdapter:
    def __init__(
        self,
        description: RobotDescription | str | Path = DEFAULT_DESCRIPTION,
        bus: busmod.Bus | None = None,
        *,
        robot_id: str | None = None,
        simulated: bool = True,
        cameras: dict[str, str] | None = None,
        lease_timeout_s: float = LEASE_TIMEOUT_S,
        world: World | None = None,
        range_cm: float = 250.0,
        pack_v: float = 11.8,
        hostname: str | None = None,
        no_echo: bool = False,
    ) -> None:
        if not isinstance(description, RobotDescription):
            description = RobotDescription.load(description)
        self.no_echo = no_echo           # a range sensor that never hears an echo (the rover's, since its sonar burned)
        self.d = description
        self.robot_id = robot_id or description.id
        self.bus = bus or busmod.Bus()
        self._own_bus = bus is None
        self.simulated = simulated
        self.hostname = hostname if hostname is not None else socket.gethostname()
        self.endpoints = busmod.advertised_endpoints(getattr(self.bus, "listen", []))
        self.cameras = dict(cameras or {})
        self.lease_timeout_s = lease_timeout_s
        self.world = world
        self._keys = {t: busmod.robot_key(self.robot_id, t)
                      for t in ("info", "state", "event", "control/state", "control/request", "cmd/intent",
                                "cmd/stop", "cmd/home")}
        left = description.actuator("left_wheel")
        self.pwm_max = float(left.max) if left else 150.0
        g = description.geometry
        self.sensor_x_m = float(g.get("range_sensor_x_m", 0.1))
        # The range cap as the description's geometry gives it, else the rover firmware's own constants.
        self.slow_cm = float(g.get("slow_cm", SLOW_CM))
        self.creep_cm = float(g.get("creep_cm", CREEP_CM))
        self.creep_pwm = float(g.get("creep_pwm", CREEP_PWM))
        self.min_pack_v = float(description.power.get("min_v", 10.5))
        self.track_m = float(g.get("track_m", 0.17))
        pan = description.channel("pan")
        self._has_pan = pan is not None
        self.home_pan = description.home.get("pan", 0.0)

        # Everything below is owned by the worker thread; tests read it after waiting.
        self.received: list[Received] = []
        self.relayed: list[Relayed] = []
        self.firmware: list[tuple] = []
        self.events: list[pb.Event] = []
        self.dropped_intents = 0
        self.dropped_while_homing = 0
        self.homing_since: float | None = None
        self.holder_id = ""
        self.holder_role = pb.ROLE_UNSPECIFIED
        self.holder_label = ""
        self.held_since_ns = 0
        self.stopped = False
        self.stopped_at: float | None = None   # monotonic time the stop latched (for tests; cleared with it)
        self._heartbeat = 0.0
        self._channels: dict[str, float] = {c.name: c.default for c in description.channels}
        self._last_intent_seq = 0
        self.adapter_instance = random.SystemRandom().randrange(1, 1 << 64)   # State's two (docs/interfaces.md §1)
        self.motion_commands = 1

        self.range_cm: float | None = range_cm
        self.pack_v = pack_v
        self._cmd = [0.0, 0.0]
        self._cmd_t = 0.0
        self._target = [0.0, 0.0]
        self.applied = [0.0, 0.0]
        self.pan_cmd = pan.default if pan else 0.0
        self.pan_applied = self.pan_cmd
        self.pan_sent: float | None = None
        self.flags: set[str] = set()

        self._inbox: queue.Queue = queue.Queue()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="fake-adapter", daemon=True)
        self._lock = threading.Lock()
        # One subscription for every command topic, not one per topic: zenoh-python runs each
        # subscriber's callback on a thread of its own, so with one per topic a Stop and a
        # ControlRequest sent back to back could be handled in either order. One subscriber's samples
        # arrive in the order they came off the wire, as they do in the real adapter.
        self.bus.subscribe(busmod.robot_key(self.robot_id, "**"), self._on_sample)

    # -- lifecycle ---------------------------------------------------------------------------------
    def start(self) -> "FakeAdapter":
        self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        self._inbox.put(None)
        self._thread.join(2)
        if self._own_bus:
            self.bus.close()

    # -- test helpers ------------------------------------------------------------------------------
    def set_range(self, cm: float | None) -> None:
        """None = no echo."""
        self.range_cm = cm

    def set_pack(self, volts: float) -> None:
        self.pack_v = volts

    def messages(self, topic: str) -> list[Any]:
        with self._lock:
            return [r.msg for r in self.received if r.topic == topic]

    def relayed_since(self, t: float) -> list[Relayed]:
        with self._lock:
            return [r for r in self.relayed if r.t >= t]

    def wait_until(self, pred: Callable[[], bool], timeout: float = 3.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if pred():
                return True
            time.sleep(0.01)
        return pred()

    # -- worker ------------------------------------------------------------------------------------
    def _on_sample(self, key: str, msg: Any) -> None:
        topic = busmod.topic_of(key)[1]
        if topic in COMMAND_TOPICS:     # the robot's own State, Info, Events and ControlState come back too
            self._inbox.put((topic, msg))

    def _run(self) -> None:
        now = time.monotonic()
        next_state = now
        next_control = now
        next_info = now
        last_step = now
        while not self._stop.is_set():
            timeout = max(0.0, min(next_state, next_control, next_info) - time.monotonic())
            try:
                item = self._inbox.get(timeout=timeout)
            except queue.Empty:
                item = None
            if item is not None and item[0] == "_call":
                item[1]()               # a test's change to the fake robot, run on this thread
            elif item is not None:
                topic, msg = item
                with self._lock:
                    self.received.append(Received(time.monotonic(), topic, msg))
                {"control/request": self._on_request, "cmd/intent": self._on_intent,
                 "cmd/stop": self._on_stop, "cmd/home": self._on_home}[topic](msg)
            now = time.monotonic()
            if self.holder_id and now - self._heartbeat > self.lease_timeout_s:
                self._expire()
            if now >= next_state:
                self._firmware_step(now, now - last_step)
                last_step = now
                self._homing_step(now)
                self._publish_state()
                next_state = max(next_state + STATE_PERIOD_S, now)
            if now >= next_control:
                self._publish_control()
                next_control = now + CONTROL_PERIOD_S
            if now >= next_info:
                self._publish_info()
                next_info = now + INFO_PERIOD_S

    def _event(self, severity: int, code: str, text: str) -> None:
        ev = pb.Event(severity=severity, code=code, text=text)
        self.bus.publish(self._keys["event"], ev)
        self.events.append(ev)

    def _fw(self, *cmd) -> None:
        with self._lock:
            self.firmware.append(cmd)
        self.motion_commands += 1
        if cmd[0] == "S":
            self._cmd = [0.0, 0.0]
            self._target = [0.0, 0.0]
            self.pan_cmd = self.pan_applied   # S halts the pan where it is
            self.pan_sent = None
        elif cmd[0] == "V":
            self._cmd = [float(cmd[1]), float(cmd[2])]
            self._cmd_t = time.monotonic()
            self.flags.discard("CMD_TIMEOUT")
        elif cmd[0] == "P":
            self.pan_sent = float(cmd[1])
            self.pan_cmd = max(-PAN_EDGE_DEG, min(PAN_EDGE_DEG, self.pan_sent))

    def _who(self, controller_id: str, role: int, label: str) -> str:
        return f"{label or controller_id} ({role_name(role)})"

    def _on_request(self, msg: pb.ControlRequest) -> None:
        who = self._who(msg.controller_id, msg.role, msg.label)
        if msg.action == pb.ControlRequest.ACTION_TAKE:
            granted = (not self.holder_id or msg.role == pb.ROLE_HUMAN or msg.controller_id == self.holder_id)
            if not granted:
                self._event(pb.SEVERITY_WARNING, "CONTROL_DENIED",
                            f"{who} denied: {self._who(self.holder_id, self.holder_role, self.holder_label)} "
                            "holds control")
                return
            previous = self.holder_id
            prev_who = self._who(self.holder_id, self.holder_role, self.holder_label)
            self.holder_id, self.holder_role, self.holder_label = msg.controller_id, msg.role, msg.label
            if previous != msg.controller_id:
                self.held_since_ns = busmod.now_ns()
            self.stopped = False
            self.stopped_at = None
            self._heartbeat = time.monotonic()
            text = f"{who} took control" + (f" from {prev_who}" if previous and previous != msg.controller_id else "")
            self._event(pb.SEVERITY_INFO, "CONTROL_TAKEN", text)
            self._publish_control()
        elif msg.action == pb.ControlRequest.ACTION_RELEASE:
            if msg.controller_id != self.holder_id:
                return
            self._free()
            self._fw("S")
            self._event(pb.SEVERITY_INFO, "CONTROL_RELEASED", f"{who} released control")
            self._publish_control()

    def _free(self) -> None:
        self.holder_id, self.holder_role, self.holder_label, self.held_since_ns = "", pb.ROLE_UNSPECIFIED, "", 0

    def _expire(self) -> None:
        who = self._who(self.holder_id, self.holder_role, self.holder_label)
        self._free()
        self._fw("S")
        self._event(pb.SEVERITY_WARNING, "CONTROL_EXPIRED", f"{who}: no intent for {self.lease_timeout_s:.0f} s")
        self._publish_control()

    def _on_stop(self, msg: pb.Stop) -> None:
        self._fw("S")
        if not self.stopped:
            self.stopped = True
            self.stopped_at = time.monotonic()
            self._event(pb.SEVERITY_WARNING, "STOP", f"stop from {msg.sender_id}: {msg.reason}")
            self._publish_control()

    def _on_home(self, msg: pb.Home) -> None:
        if msg.controller_id != self.holder_id or not self.holder_id:
            self._event(pb.SEVERITY_WARNING, "HOME_DENIED",
                        f"{msg.controller_id or 'anonymous'}: does not hold control")
            return
        self._heartbeat = time.monotonic()
        if self.stopped:
            self._event(pb.SEVERITY_WARNING, "HOME_DENIED", f"{msg.controller_id}: a stop is latched")
            return
        self._fw("S")
        if self._has_pan:
            self._fw("P", round(self.home_pan))
            self._channels["pan"] = self.home_pan
        self.homing_since = time.monotonic()
        self._event(pb.SEVERITY_INFO, "HOME", f"{msg.controller_id}: going home")

    def _homing_step(self, now: float) -> None:
        if self.homing_since is None:
            return
        if self.at_home():
            self.homing_since = None
            self._event(pb.SEVERITY_INFO, "HOMED", "at home")
        elif now - self.homing_since >= HOME_TIMEOUT_S:
            self.homing_since = None
            self._event(pb.SEVERITY_WARNING, "HOME_TIMEOUT", f"not at home after {HOME_TIMEOUT_S:.0f} s")

    def at_home(self) -> bool:
        wheels = all(abs(a) < 0.5 for a in self.applied)
        return wheels and (not self._has_pan or round(self.pan_applied) == round(self.home_pan))

    def _on_intent(self, msg: pb.Intent) -> None:
        if msg.controller_id != self.holder_id or not self.holder_id:
            self.dropped_intents += 1
            return
        self._heartbeat = time.monotonic()
        if self.stopped:
            self.dropped_intents += 1
            return
        if self.homing_since is not None:
            self.dropped_while_homing += 1
            return
        values: dict[str, float] = {}
        for ch in self.d.channels:
            if ch.name in msg.channels:
                values[ch.name] = ch.clamp(msg.channels[ch.name])
            else:
                values[ch.name] = self._channels[ch.name] if ch.hold else 0.0
        self._channels = values
        self._last_intent_seq = msg.header.seq
        with self._lock:
            self.relayed.append(Relayed(time.monotonic(), msg.controller_id, msg.header.seq, dict(values)))
        lin, ang = values.get("linear", 0.0), values.get("angular", 0.0)
        left, right = (lin - ang) * self.pwm_max, (lin + ang) * self.pwm_max
        peak = max(abs(left), abs(right))
        if peak > self.pwm_max:
            left, right = left * self.pwm_max / peak, right * self.pwm_max / peak
        self._fw("V", round(left), round(right), msg.header.seq)
        if self._has_pan and values["pan"] != self.pan_sent:
            self._fw("P", round(values["pan"]))

    # -- fake firmware -----------------------------------------------------------------------------
    def _firmware_step(self, now: float, dt: float) -> None:
        before = set(self.flags)
        target = list(self._cmd)
        if any(target) and now - self._cmd_t > CMD_TIMEOUT_S:
            self._cmd = [0.0, 0.0]
            target = [0.0, 0.0]
            self.flags.add("CMD_TIMEOUT")
        if self.world is not None:
            self.range_cm = self.world.range_cm(self.sensor_x_m)
            if self.range_cm > 400:
                self.range_cm = None
        if self.no_echo:
            self.range_cm = None
        if target[0] + target[1] > 0 and self.range_cm is not None and self.range_cm < self.slow_cm:
            cap = (self.creep_pwm if self.range_cm < self.creep_cm else
                   self.creep_pwm + (self.pwm_max - self.creep_pwm) * (self.range_cm - self.creep_cm)
                   / (self.slow_cm - self.creep_cm))
            big = max(abs(target[0]), abs(target[1]))
            if big > cap:
                target = [target[0] * cap / big, target[1] * cap / big]
                self.flags.add("SLOWED")
            else:
                self.flags.discard("SLOWED")
        else:
            self.flags.discard("SLOWED")
        if self.pack_v < self.min_pack_v:
            target = [0.0, 0.0]
            self.flags.add("LOW_PACK")
        else:
            self.flags.discard("LOW_PACK")
        self._target = target
        step = RAMP_PWM_PER_S * dt
        for i in (0, 1):
            delta = target[i] - self.applied[i]
            self.applied[i] += max(-step, min(step, delta))
        pan_step = PAN_DEG_PER_S * dt
        self.pan_applied += max(-pan_step, min(pan_step, self.pan_cmd - self.pan_applied))
        if self.world is not None:
            self.world.step(self.applied[0], self.applied[1], self.pwm_max, self.track_m, dt)
        severities = {"LOW_PACK": pb.SEVERITY_ERROR}
        texts = {"LOW_PACK": "pack below minimum, drive disabled", "CMD_TIMEOUT": "motion ended by command timeout"}
        # As the real adapter: a flag that describes how the rover is driving (SLOWED) is no event; a fault is.
        for flag in sorted(self.flags - before - {"SLOWED"}):
            self._event(severities.get(flag, pb.SEVERITY_INFO), flag, texts.get(flag, flag))

    def mode(self) -> str:
        if "LOW_PACK" in self.flags:
            return "LOW_PACK"
        if any(abs(a) > 0.5 for a in self.applied) or abs(self.pan_cmd - self.pan_applied) > 0.5:
            return "MOVING"
        return "IDLE"

    def _publish_state(self) -> None:
        st = pb.State(mode=self.mode(), pack_v=self.pack_v, flags=sorted(self.flags),
                      loop_time_ms=1.1 + random.random() * 0.4, deadline_misses=0,
                      firmware_link_age_ms=8 + random.random() * 30, last_intent_seq=self._last_intent_seq,
                      at_home=self.at_home(), adapter_instance=self.adapter_instance,
                      motion_commands=self.motion_commands)
        for i, name in enumerate(("left_wheel", "right_wheel")):
            st.actuators.add(name=name, commanded=self._cmd[i], applied=round(self.applied[i]),
                             active=abs(self.applied[i]) > 0.5)
        if self._has_pan:
            st.actuators.add(name="pan", commanded=self.pan_cmd, applied=round(self.pan_applied),
                             active=abs(self.pan_cmd - self.pan_applied) > 0.5)
        rng = self.range_cm
        st.sensors.add(name="range", value=NO_ECHO_CM if rng is None else round(rng), valid=rng is not None)
        st.sensors.add(name="pack", value=self.pack_v, valid=True)
        self.bus.publish(self._keys["state"], st)

    def _publish_control(self) -> None:
        self.bus.publish(self._keys["control/state"], pb.ControlState(
            holder_id=self.holder_id, holder_role=self.holder_role, holder_label=self.holder_label,
            held_since_ns=self.held_since_ns, stopped=self.stopped))

    def _publish_info(self) -> None:
        info = pb.Info(robot_id=self.robot_id, kind=self.d.kind, firmware_version="fake-fw 2.0",
                       adapter_version="fake-adapter 1", description_commit="fake", simulated=self.simulated,
                       hostname=self.hostname, endpoints=self.endpoints)
        info.cameras.update(self.cameras)
        info.limits.update({"pwm_max": str(int(self.pwm_max)), "slow_cm": str(int(self.slow_cm)),
                            "creep_cm": str(int(self.creep_cm)), "creep_pwm": str(int(self.creep_pwm)),
                            "min_mv": str(int(self.min_pack_v * 1000)), "timeout_ms": str(int(CMD_TIMEOUT_S * 1000))})
        self.bus.publish(self._keys["info"], info)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Fake robot adapter (test double) on the bus.")
    ap.add_argument("--robot-id", default=None)
    ap.add_argument("--description", default=str(DEFAULT_DESCRIPTION))
    ap.add_argument("--cameras", action="store_true", help="serve test MJPEG streams 'mast' and 'overview'")
    ap.add_argument("--no-world", action="store_true", help="fixed range instead of a simulated room")
    ap.add_argument("--demo-agent", action="store_true", help="an agent controller drives the rover around")
    ap.add_argument("--range", type=float, default=250.0, help="fixed range reading in cm (with --no-world)")
    ap.add_argument("--pack", type=float, default=11.8)
    ap.add_argument("--claims-real", action="store_true",
                    help="Info.simulated false: an adapter that says it is a real robot (tests of robo.labsim)")
    args = ap.parse_args(argv)

    world = None if args.no_world else World()
    adapter = FakeAdapter(args.description, robot_id=args.robot_id, world=world, pack_v=args.pack,
                          range_cm=args.range, simulated=not args.claims_real)
    sources = []
    if args.cameras:
        from robo.testing.scenes import mast_painter, overview_painter
        from robo.testing.mjpeg_source import MjpegSource
        sources = [MjpegSource(mast_painter(adapter)).start(), MjpegSource(overview_painter(adapter)).start()]
        adapter.cameras = {"mast": sources[0].url, "overview": sources[1].url}
    adapter.start()
    agent = None
    if args.demo_agent:
        from robo.testing.demo_agent import DemoAgent
        agent = DemoAgent(adapter.bus, adapter.d).start()
    print(f"fake adapter for {adapter.robot_id} on namespace {busmod.namespace()}", flush=True)
    done = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    signal.signal(signal.SIGINT, lambda *_: done.set())
    while not done.wait(0.2):
        pass
    if agent:
        agent.close()
    adapter.close()
    for s in sources:
        s.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
