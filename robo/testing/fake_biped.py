"""A test double of the biped's adapter, `bipedd`, on the bus (docs/interfaces.md §5a; the biped repo's
pi/bipedd/README.md is the real contract), for wire tests and manual console runs without the biped repo.

It keeps the adapter-side control rules of the rover's fake (robo/testing/fake_adapter.py: the lease, the
stop latch, Home only from the holder) and adds what makes the biped different on the bus:

- arming is the held channel `arm`, acted on by its edges from the holder: the first relayed Intent after
  a granted take only records it; then 0->1 arms (L=1), 1->0 benches (L=0). A Stop and a Home bench and
  never arm; release, expiry and pre-emption keep L. `ARMED` is in State.flags while L is 1;
- the robot can refuse an arm (`refuse_next_arm`) or bench itself (`bench_self`): it then shows `BENCH`,
  and 1.5 s after L rose the adapter drops L to 0 and says `BENCHED` with the verdict, as bipedd does;
- State.mode is the link state (BENCH, LIVE, STAND, ESTOP, ...), the actuators are the description's
  joints (`measured` only, `active` false for a joint with a servo fault), the sensors `up_x/up_y/up_z`,
  `vbat`, `pack`, `rail`, `batt_level`, `loop_late_pct`;
- a Home is a servo reset that takes `home_s` (HOMED) and never longer than `home_timeout_s`
  (HOME_TIMEOUT); Info.limits says `home_timeout_ms`;
- the board's command line (docs/interfaces.md §12): Info.limits `cli` (`cli_path`, "uart" unless a test says
  "none (...)") and `cli_max_line`; a `CliLine` from the human holding control, with no stop latched, is echoed on
  `cli/out` and answered as link_twin.py's stand-in CLI answers (`tether`, else "? (try `help`)"); `run` and every
  other line are refused with `CLI_DENIED` in bipedd's words. The lines received are kept in `cli_received`.

What it received and every frame it "sent to the board" (`firmware`: ("F", channels, L) per relayed
Intent) are kept for tests to assert on.

    python -m robo.testing.fake_biped [--robot-id biped] [--description PATH]
"""
from __future__ import annotations

import argparse
import math
import random
import signal
import threading
import time
from pathlib import Path

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import cli_relay
from robo.controller import ARM_CHANNEL, ARMED_FLAG, RobotDescription
from robo.testing.fake_adapter import FakeAdapter, Relayed

DEFAULT_DESCRIPTION = Path(__file__).with_name("fake_biped.json")
SELF_BENCH_S = 1.5       # bipedd drops L this long after it rose when the robot still shows BENCH
STAND_AFTER_S = 0.25     # the firmware's watchdog: no frame for 250 ms -> STAND
HOME_S = 1.0             # the fake's servo reset
HOME_TIMEOUT_S = 20.0    # bipedd's
CLI_MAX_LINE = 192       # linkproto::kMaxCliLine


class FakeBiped(FakeAdapter):
    def __init__(self, description: RobotDescription | str | Path = DEFAULT_DESCRIPTION, bus: busmod.Bus | None = None,
                 *, home_s: float = HOME_S, home_timeout_s: float = HOME_TIMEOUT_S, **kw) -> None:
        kw.pop("world", None)
        kw.pop("range_cm", None)
        super().__init__(description, bus, **kw)
        self.home_s = home_s
        self.home_timeout_s = home_timeout_s
        self.L = False                       # the link arm level
        self.L_rose: float | None = None
        self._arm_record: float | None = None   # the holder's last `arm`; None: forgotten (after a take)
        self.robot_run = False               # the firmware's loop is running (armed and accepted)
        self.verdict, self.reason = "NONE", "after boot"
        self.refuse_next_arm: tuple[str, str] | None = None   # (verdict, reason) the next arm is refused with
        self.link_mode = "BENCH"
        self._last_motion_t = 0.0
        self._motion_on = False
        self.up = (0.0, 0.0, 1.0)
        self.faults: set[str] = set()
        self.batt_level = 0
        self.pack_v = 11.4
        self._phase = 0.0
        self._home_done_at: float | None = None
        self.state_paused = False            # a test holds the State back (the robot unheard)
        self.cli_path = "uart"               # Info.limits `cli`: "none (why)" when the adapter has no way to the board
        self.cli_received: list[pb.CliLine] = []
        self._cli_last: tuple[str, int] = ("", 0)

    # -- test helpers ------------------------------------------------------------------------------
    def bench_self(self, verdict: str = "DISARMED_FALL", reason: str = "torso past 45 deg") -> None:
        """The robot benches itself (a fall, a flail): it shows BENCH with the verdict; bipedd drops L
        1.5 s after it rose."""
        self._inbox.put(("_call", lambda: self._robot_bench(verdict, reason)))

    def tilt(self, x: float, y: float) -> None:
        z = math.sqrt(max(0.0, 1.0 - x * x - y * y))
        self.up = (x, y, z)

    # -- commands ----------------------------------------------------------------------------------
    def _on_sample(self, key: str, msg) -> None:
        if busmod.topic_of(key)[1] == "cli/in":
            self._inbox.put(("_call", lambda: self._on_cli(msg)))
        else:
            super()._on_sample(key, msg)

    def _on_cli(self, msg: pb.CliLine) -> None:
        """bipedd's onCli, its rules in its words: the lease's, the link's, the line's, `run`'s."""
        self.cli_received.append(msg)
        who = f"{msg.controller_id or 'anonymous'} line {msg.line_seq}"
        why = ""
        if not self.holder_id or msg.controller_id != self.holder_id:
            why = "does not hold control"
        else:
            self._heartbeat = time.monotonic()
            if self.holder_role != pb.ROLE_HUMAN:
                why = "holds control as agent: only a person may use the robot's command line"
            elif self.stopped:
                why = "a stop is latched: take control again first"
            elif self.cli_path.startswith("none"):
                why = "no board address is configured (NO_LINK): nothing is sent to the robot"
        if not why:
            problem = cli_relay.line_problem(msg.text, CLI_MAX_LINE)
            if problem:
                why = "not a line for the board's CLI: " + problem
            elif msg.text.split()[0] == "run":
                why = ("`run` is not relayed: it would arm the robot behind bipedd's arm level; arm with the `arm` "
                       "channel (the console's ARM) instead")
        if why:
            self._event(pb.SEVERITY_WARNING, cli_relay.DENIED, f"{who}: {why}")
            return
        self._cli_last = (msg.controller_id, msg.line_seq)
        self._cli_out(msg.text, True)
        if msg.text.strip() == "tether":
            self._cli_out(f"tether: commander yes, frames {len(self.firmware)}", False)
        else:
            self._cli_out("? (try `help`)", False)

    def _cli_out(self, text: str, line_in: bool) -> None:
        self.bus.publish(busmod.cli_out_key(self.robot_id), pb.CliOutput(
            text=text, input=line_in, controller_id=self._cli_last[0], line_seq=self._cli_last[1]))

    def _set_L(self, on: bool, why: str) -> None:
        if on == self.L:
            return
        self.L = on
        self.L_rose = time.monotonic() if on else None
        if on:
            if self.refuse_next_arm is not None:
                verdict, reason = self.refuse_next_arm
                self.refuse_next_arm = None
                self._verdict(verdict, reason)
            else:
                self.robot_run = True
                self._verdict("ACCEPTED", "armed over the link")
        else:
            self.robot_run = False
        self._event(pb.SEVERITY_INFO if on else pb.SEVERITY_WARNING, "ARMED" if on else "BENCHED", why)

    def _verdict(self, verdict: str, reason: str) -> None:
        if (verdict, reason) != (self.verdict, self.reason):
            self.verdict, self.reason = verdict, reason
            self._event(pb.SEVERITY_INFO, "BENCH_REASON", f"{verdict}: {reason}")

    def _robot_bench(self, verdict: str, reason: str) -> None:
        self.robot_run = False
        self._verdict(verdict, reason)

    def _on_request(self, msg: pb.ControlRequest) -> None:
        before = self.holder_id
        super()._on_request(msg)
        if msg.action == pb.ControlRequest.ACTION_TAKE and self.holder_id == msg.controller_id:
            self._arm_record = None              # forgotten at every granted take
            if "crouch" in self._channels:
                self._channels["crouch"] = 1.0
        elif before and not self.holder_id:
            self._arm_record = None

    def _expire(self) -> None:
        super()._expire()
        self._arm_record = None

    def _on_stop(self, msg: pb.Stop) -> None:
        super()._on_stop(msg)
        self._set_L(False, f"a stop from {msg.sender_id}")
        self._verdict("DISARMED_STOP", "an operator STOP ended the run")

    def _on_home(self, msg: pb.Home) -> None:
        if msg.controller_id != self.holder_id or not self.holder_id:
            self._event(pb.SEVERITY_WARNING, "HOME_DENIED", f"{msg.controller_id or 'anonymous'}: does not hold control")
            return
        self._heartbeat = time.monotonic()
        if self.stopped:
            self._event(pb.SEVERITY_WARNING, "HOME_DENIED", f"{msg.controller_id}: a stop is latched")
            return
        self._fw("H")
        self._set_L(False, "a Home")
        self._arm_record = None
        if "crouch" in self._channels:
            self._channels["crouch"] = 1.0
        self.homing_since = time.monotonic()
        self._home_done_at = self.homing_since + self.home_s
        self._verdict("HOME_PENDING", "resetting the servos")
        self._event(pb.SEVERITY_INFO, "HOME", f"{msg.controller_id}: servo reset")

    def _homing_step(self, now: float) -> None:
        if self.homing_since is None:
            return
        if self._home_done_at is not None and now >= self._home_done_at:
            self.homing_since = self._home_done_at = None
            self._verdict("DISARMED_HOME", "joints read back at their zeros")
            self._event(pb.SEVERITY_INFO, "HOMED", "DISARMED_HOME")
        elif now - self.homing_since >= self.home_timeout_s:
            self.homing_since = self._home_done_at = None
            self._event(pb.SEVERITY_WARNING, "HOME_TIMEOUT", f"no DISARMED_HOME within {self.home_timeout_s:.0f} s")

    def at_home(self) -> bool:
        return self.verdict == "DISARMED_HOME" and not self.L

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
        if ARM_CHANNEL in msg.channels:       # absent: nothing recorded, no edge (bipedd's armEdge)
            a = values[ARM_CHANNEL] >= 0.5
            if self._arm_record is not None and a != self._arm_record:
                self._set_L(a, "the holder's edge")
            self._arm_record = a
        self._motion_on = any(values[c.name] != 0.0 for c in self.d.motion_channels)
        self._last_motion_t = time.monotonic()
        self._fw("F", dict(values), self.L)

    # -- the fake robot ----------------------------------------------------------------------------
    def _firmware_step(self, now: float, dt: float) -> None:
        if self.L and not self.robot_run and self.L_rose is not None and now - self.L_rose > SELF_BENCH_S:
            self._set_L(False, f"the robot is BENCH with ARM held: {self.verdict}: {self.reason}")
        if self.robot_run and self.L:
            fresh = now - self._last_motion_t < STAND_AFTER_S
            mode = "LIVE" if (fresh and self._motion_on) else "STAND"
        else:
            mode = "BENCH"
        if mode == "LIVE":
            self._phase += dt * 2 * math.pi * 1.6
        if mode != self.link_mode:
            self._event(pb.SEVERITY_INFO, "LINK_STATE", f"{self.link_mode} -> {mode}")
            self.link_mode = mode

    def mode(self) -> str:
        return self.link_mode

    def _joint(self, name: str) -> float:
        """Benched: the servos' zeros. Armed: a standing pose, knees bent; walking: a gait on top."""
        if self.link_mode == "BENCH":
            return 0.0
        joint = name[2:] if name[1] == "_" else name
        stand = {"hip_pitch": -0.25, "knee": -0.5, "ankle": 0.25}.get(joint, 0.0)
        if self.link_mode != "LIVE":
            return stand
        s = math.sin(self._phase + (math.pi if name.startswith("L_") else 0.0))
        return stand + {"hip_pitch": -0.35 * s, "knee": -0.3 * max(0.0, s), "ankle": 0.2 * s,
                        "shoulder": 0.25 * s, "hip_roll": 0.05 * s}.get(joint, 0.0)

    def adopt_armed(self) -> None:
        """A restarted bipedd: no holder, no arm record, and the robot adopted as armed from its beacon."""
        def adopt() -> None:
            self._free()
            self._arm_record = None
            self.L, self.L_rose, self.robot_run = True, time.monotonic(), True
            self._publish_control()
        self._inbox.put(("_call", adopt))

    def raise_level_unseen(self) -> None:
        """L goes to 1 with no edge from the holder and its arm record unchanged: what the lease makes
        impossible (a test of what the controller does if it happens anyway)."""
        def up() -> None:
            self.L, self.L_rose, self.robot_run = True, time.monotonic(), True
        self._inbox.put(("_call", up))

    def _publish_state(self) -> None:
        if self.state_paused:
            return
        flags = []
        if self.link_mode == "BENCH":
            flags += ["CAL_OK", self.verdict]
        else:
            flags.append("RUN")
        flags += ["PWR_LITE", "PWR_SERVO_EN", "PWR_RAIL_VALID"]
        if self.batt_level:
            flags.append("BATT_" + {1: "WARN", 2: "LANDING", 3: "SAFE"}[self.batt_level])
        if self.faults:
            flags.append("SERVO_ERR")
        if self.L:
            flags.append(ARMED_FLAG)
        if self.stopped:
            flags.append("STOPPED")
        if self.homing_since is not None:
            flags.append("HOMING")
        st = pb.State(mode=self.mode(), pack_v=self.pack_v, flags=flags,
                      firmware_link_age_ms=40 + random.random() * 60, last_intent_seq=self._last_intent_seq,
                      at_home=self.at_home())
        for a in self.d.actuators:
            st.actuators.add(name=a.name, measured=self._joint(a.name), has_measured=True,
                             active=a.name not in self.faults)
        ux, uy, uz = self.up
        for name, value in (("up_x", ux), ("up_y", uy), ("up_z", uz), ("vbat", self.pack_v - 0.1),
                            ("pack", self.pack_v), ("rail", self.pack_v - 0.2), ("batt_level", float(self.batt_level)),
                            ("loop_late_pct", 0.4)):
            if self.d.sensor(name) is not None:
                st.sensors.add(name=name, value=value, valid=True)
        self.bus.publish(self._keys["state"], st)

    def _publish_info(self) -> None:
        info = pb.Info(robot_id=self.robot_id, kind=self.d.kind, firmware_version="link v2",
                       adapter_version="fake-bipedd 1", description_commit="fake", simulated=self.simulated,
                       hostname=self.hostname, endpoints=self.endpoints)
        info.cameras.update(self.cameras)
        limits = {f"{c.name}_{end}": f"{getattr(c, end):g}" for c in self.d.channels for end in ("min", "max")}
        limits.update(home_timeout_ms=str(int(self.home_timeout_s * 1000)), link_version="2", board="fake",
                      cli=self.cli_path, cli_max_line=str(CLI_MAX_LINE))
        info.limits.update(limits)
        self.bus.publish(self._keys["info"], info)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Fake biped adapter (a bipedd test double) on the bus.")
    ap.add_argument("--robot-id", default=None)
    ap.add_argument("--description", default=str(DEFAULT_DESCRIPTION))
    args = ap.parse_args(argv)
    adapter = FakeBiped(args.description, robot_id=args.robot_id).start()
    print(f"fake biped adapter for {adapter.robot_id} on namespace {busmod.namespace()}", flush=True)
    done = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    signal.signal(signal.SIGINT, lambda *_: done.set())
    while not done.wait(0.2):
        pass
    adapter.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
