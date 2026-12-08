"""Run a behaviour as an agent-role controller (docs/autonomy.md).

The runner owns everything that is not decision logic, so every behaviour is held to the same rules:

- **Target.** By default it attaches only to a running simulator from the registry (robo/registry.py):
  exactly one for the robot id, else it lists them and exits. `--endpoint` + `--namespace` name a bus
  directly (scouting off). Either way it refuses a robot whose `Info.simulated` is false. A real robot
  needs `--real` (the bus environment as usual) and gets a warning banner.
- **Control.** It takes control once, only if control is free. If a human takes it, the lease is lost,
  or anyone sends STOP, it zeroes motion, never takes control again, and exits EXIT_INTERRUPTED.
- **Health.** No fresh State (0.5 s), NO_LINK, LOW_PACK, the pack below the description's minimum or a mode
  it does not know: motion zero and the behaviour paused; after `--wait-limit` seconds of that it ends
  the run (EXIT_UNHEALTHY). A `SLOWED` flag is not unfit: the firmware is capping forward speed by
  range, and when to stop is the behaviour's own rule.
- **Caps.** Linear and angular commands are clamped to `--speed` and `--turn-max`, never above HARD_MAX.
- **End.** After `--for` seconds, or on SIGINT/SIGTERM: motion zero, HOME, RELEASE, exit 0.
- **Narration.** Each status change of the behaviour is a `session/note` (author: the behaviour's name)
  and a line on stdout.

The controller-side control rules themselves (Intent at 20 Hz as heartbeat, the re-arm rule, HOME) are
robo/controller.py's; nothing here reimplements them.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.autonomy.behaviour import Behaviour, Observation
from robo.controller import INTENT_HZ, Controller, RobotDescription

HARD_MAX = 0.6           # no flag raises a motion command above this
PAN_LIMIT_DEG = 70.0     # inside the rover firmware's +-75 edges
STALE_S = 0.5
CONNECT_TIMEOUT_S = 6.0  # Info comes every 2 s
TAKE_TIMEOUT_S = 3.0
HOME_MARGIN_S = 1.0      # past the adapter's own HOME timeout (Info.limits home_timeout_ms; the rover's 3 s)
OK_MODES = frozenset({"IDLE", "MOVING"})

EXIT_OK = 0
EXIT_CRASH = 1
EXIT_TARGET = 2          # no target, or a target it must not drive
EXIT_INTERRUPTED = 3     # pre-empted, lease lost, or STOP
EXIT_UNHEALTHY = 4       # stale State / NO_LINK / LOW_PACK / unknown mode for too long
EXIT_NO_CONTROL = 5      # control was held, or the take was refused
EXIT_NO_PROGRESS = 6     # the behaviour gave up: it found no way to make progress

REAL_BANNER = """\
************************************************************************
*  --real: this drives a REAL robot. It moves by itself.               *
*  Keep it in sight; STOP or TAKE CONTROL in a console pre-empts it.   *
************************************************************************"""


class TargetError(Exception):
    pass


def argument_parser(name: str, doc: str | None) -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog=f"python -m robo.autonomy.{name}",
                                 description=(doc or "").strip().splitlines()[0] if doc else None)
    ap.add_argument("--robot", default="rover", help="robot id (default rover)")
    ap.add_argument("--for", dest="duration", type=float, default=120.0, metavar="SECONDS",
                    help="end by itself after this long: stop, HOME, RELEASE (default 120)")
    ap.add_argument("--speed", type=float, default=0.35,
                    help=f"cap on the linear command, 0..1 (default 0.35; never above {HARD_MAX})")
    ap.add_argument("--turn", type=float, default=0.45, help="pivot command, 0..1 (default 0.45)")
    ap.add_argument("--turn-max", type=float, default=0.55,
                    help=f"cap on the angular command (default 0.55; never above {HARD_MAX})")
    t = ap.add_argument_group("target (default: the one running simulator of --robot in the registry)")
    t.add_argument("--sim-pid", type=int, help="pick the simulator whose launcher has this pid")
    t.add_argument("--endpoint", help="a bus endpoint, tcp/host:port (needs --namespace)")
    t.add_argument("--namespace", help="the bus namespace at --endpoint")
    t.add_argument("--description", help="the robot's robot.json (default: the simulator's, else the robot repo's)")
    t.add_argument("--real", action="store_true",
                   help="allow a robot that is not simulated (normal discovery and ROBO_* environment)")
    ap.add_argument("--pan-min", type=float, default=None, metavar="DEG",
                    help="narrow the head's range (default: the description's pan channel, within +-70)")
    ap.add_argument("--pan-max", type=float, default=None, metavar="DEG")
    ap.add_argument("--wait-limit", type=float, default=5.0, metavar="SECONDS",
                    help="end the run after the robot has been unfit to drive this long (default 5)")
    ap.add_argument("--summary", type=Path, help="write the end-of-run counts here as JSON")
    ap.add_argument("--trace", type=Path, help="write every tick (observation, setpoint, behaviour state) here as "
                                               "JSON lines")
    ap.add_argument("--label", default=None, help="how control holders are shown (default: the behaviour)")
    return ap


def caps(args: argparse.Namespace) -> tuple[float, float, float]:
    """(speed, turn, turn_max), each within 0..HARD_MAX whatever the flags say."""
    speed = min(abs(args.speed), HARD_MAX)
    turn_max = min(max(abs(args.turn_max), 0.0), HARD_MAX)
    turn = min(abs(args.turn), turn_max)
    return speed, turn, turn_max


@dataclass
class Target:
    bus: busmod.Bus
    description: RobotDescription
    namespace: str
    where: str


def _default_description(robot: str) -> Path:
    from robo import launch
    return launch.robot_repo(robot) / "robo" / "robot.json"


def select_target(args: argparse.Namespace, out: Callable[[str], None] = print) -> Target:
    from robo import registry

    if args.real:
        out(REAL_BANNER)
        if args.endpoint:
            if not args.namespace:
                raise TargetError("--endpoint needs --namespace")
            os.environ["ROBO_NS"] = args.namespace
            b = busmod.Bus(connect=[args.endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
            where = f"{args.endpoint} (namespace {args.namespace})"
        else:
            b = busmod.Bus()
            where = f"the bus environment (namespace {busmod.namespace()})"
        desc = Path(args.description) if args.description else _default_description(args.robot)
        return Target(b, RobotDescription.load(desc), busmod.namespace(), where)

    if args.endpoint:
        if not args.namespace:
            raise TargetError("--endpoint needs --namespace")
        ns, endpoint = args.namespace, args.endpoint
        desc = Path(args.description) if args.description else _default_description(args.robot)
        where = f"{endpoint} (namespace {ns})"
    else:
        sims = [s for s in registry.running_sims() if s.robot_id == args.robot]
        if args.sim_pid is not None:
            sims = [s for s in sims if s.pid == args.sim_pid]
        if len(sims) != 1:
            listing = "\n".join(f"  --sim-pid {s.pid}: {s.name}, namespace {s.namespace}, {s.endpoint}"
                                for s in sims)
            if not sims:
                raise TargetError(f"no running simulator of '{args.robot}' to attach to. Start one "
                                  f"(make console ROBOT={args.robot}), or name a bus with --endpoint and "
                                  "--namespace" + ("; a real robot needs --real." if not getattr(args, "no_real_option", False)
                                                   else "."))
            raise TargetError(f"{len(sims)} simulators of '{args.robot}' are running; choose one:\n{listing}")
        sim = sims[0]
        ns, endpoint = sim.namespace, sim.endpoint
        desc = Path(args.description or sim.description or _default_description(args.robot))
        where = f"the simulator of launcher pid {sim.pid}: {endpoint} (namespace {ns})"
    os.environ["ROBO_NS"] = ns     # robo.bus builds every key from it
    b = busmod.Bus(connect=[endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
    return Target(b, RobotDescription.load(desc), ns, where)


class Runner:
    def __init__(self, behaviour: Behaviour, bus: busmod.Bus, description: RobotDescription, *,
                 duration: float = 120.0, speed: float = 0.35, turn_max: float = 0.55,
                 wait_limit: float = 5.0, real: bool = False, label: str | None = None,
                 out: Callable[[str], None] | None = None, clock: Callable[[], float] = time.monotonic,
                 trace: Path | None = None, pan_min: float | None = None, pan_max: float | None = None) -> None:
        self.behaviour = behaviour
        self.bus = bus
        self.description = description
        self.duration = duration
        self.speed = min(abs(speed), HARD_MAX)
        self.turn_max = min(abs(turn_max), HARD_MAX)
        self.wait_limit = wait_limit
        self.real = real
        self.clock = clock
        self._out = out or (lambda s: print(s, flush=True))
        self.author = behaviour.name
        self.c = Controller(bus, description, role=pb.ROLE_AGENT, label=label or behaviour.name)
        pan = description.channel("pan")
        self.pan_range: tuple[float, float] | None = None
        if pan is not None:
            lo = max(pan.min, -PAN_LIMIT_DEG, pan_min if pan_min is not None else -PAN_LIMIT_DEG)
            hi = min(pan.max, PAN_LIMIT_DEG, pan_max if pan_max is not None else PAN_LIMIT_DEG)
            if not lo <= 0 <= hi:
                raise ValueError(f"the pan range {lo:g}..{hi:g} does not include straight ahead (0)")
            self.pan_range = (lo, hi)
        behaviour.attach(self.pan_range)
        behaviour.attach_description(description.geometry)
        self._min_pack_v = float(description.power.get("min_v", 0.0))
        self._wake = threading.Event()
        self._stop_reason: str | None = None
        self._events: list[tuple[float, pb.Event]] = []
        self._events_lock = threading.Lock()
        bus.subscribe(busmod.robot_key(description.id, "event"), self._on_event)
        self._note_key = busmod.session_key("note")
        self._t0 = clock()
        self.notes: list[str] = []
        self.reason = ""
        self.exit_code: int | None = None
        self._trace = open(trace, "w") if trace else None
        self._crash_handled = False

    # -- outside world -----------------------------------------------------------------------------
    def request_stop(self, why: str) -> None:
        """End the run as after --for (from a signal handler or another thread)."""
        if self._stop_reason is None:
            self._stop_reason = why
        self._wake.set()

    def _on_event(self, key: str, msg: pb.Event) -> None:
        with self._events_lock:
            self._events.append((self.clock(), msg))

    def events_since(self, t: float) -> list[pb.Event]:
        with self._events_lock:
            return [e for te, e in self._events if te >= t]

    def say(self, text: str, publish: bool = True) -> None:
        self.notes.append(text)
        self._out(f"[{self.clock() - self._t0:6.1f}s] {text}")
        if publish:
            try:
                self.bus.publish(self._note_key, pb.Note(author=self.author, text=text))
            except Exception:
                pass

    # -- the run -----------------------------------------------------------------------------------
    def run(self) -> int:
        try:
            code = self._run()
        except BaseException:
            # Controller rule for a crash: Stop, then RELEASE.
            self.crash_shutdown()
            raise
        self.exit_code = code
        return code

    def crash_shutdown(self) -> None:
        """Stop, then RELEASE: once, whoever notices the crash first."""
        if not self._crash_handled:
            self._crash_handled = True
            self.c.shutdown(f"{self.author}: unhandled exception")

    def _wait(self, cond: Callable[[], Any], timeout: float) -> Any:
        deadline = self.clock() + timeout
        while self.clock() < deadline and self._stop_reason is None:
            value = cond()
            if value:
                return value
            self._wake.wait(0.05)
        return cond()

    def _run(self) -> int:
        c = self.c
        rid = self.description.id
        if not self._wait(lambda: c.info is not None and c.control_state is not None and c.state is not None,
                          CONNECT_TIMEOUT_S):
            missing = [n for n, v in (("Info", c.info), ("ControlState", c.control_state), ("State", c.state))
                       if v is None]
            return self._refuse(EXIT_TARGET, f"no {', '.join(missing)} from '{rid}' within "
                                              f"{CONNECT_TIMEOUT_S:.0f} s")
        if not c.info.simulated and not self.real:
            return self._refuse(EXIT_TARGET, f"'{rid}' says it is a real robot (Info.simulated = false; "
                                             f"host {c.info.hostname or '?'}): refusing"
                                             + ("" if not self.behaviour.real_option else " without --real"))
        cs = c.control_state
        if cs.holder_id:
            return self._refuse(EXIT_NO_CONTROL, f"control of '{rid}' is held by {cs.holder_label or cs.holder_id}"
                                                 "; not taking it")
        if cs.stopped:
            self.say("a stop is latched; taking control clears it", publish=False)
        t_take = self.clock()
        c.take()
        if not self._wait(lambda: c.holds_control, TAKE_TIMEOUT_S):
            denied = [e for e in self.events_since(t_take) if e.code == "CONTROL_DENIED"]
            return self._refuse(EXIT_NO_CONTROL, "control was not granted" + (f": {denied[0].text}" if denied else ""))
        self._t0 = self.clock()
        self.say(f"{self.author}: took control of '{rid}' ({'REAL' if c.info and not c.info.simulated else 'simulated'})"
                 f" for {self.duration:.0f} s, speed cap {self.speed:.2f}, turn cap {self.turn_max:.2f}")
        return self._loop()

    def _refuse(self, code: int, why: str) -> int:
        self.reason = why
        self.say(f"{self.author}: {why}", publish=False)
        return code

    def _loop(self) -> int:
        c = self.c
        period = 1.0 / INTENT_HZ
        t_end = self._t0 + self.duration
        self.behaviour.start(self.clock())
        status = ""
        unfit_since: float | None = None
        unfit_why = ""
        next_tick = self.clock()
        while True:
            now = self.clock()
            if self._stop_reason is not None:
                return self._finish(EXIT_OK, self._stop_reason)
            if now >= t_end:
                return self._finish(EXIT_OK, f"{self.duration:.0f} s are up")
            cs = c.control_state
            if c.stopped:
                return self._interrupted("a STOP was latched")
            if not c.holds_control:
                holder = cs.holder_label or cs.holder_id if cs else ""
                return self._interrupted(f"control taken by {holder}" if holder else "control lost (lease expired)")
            why = self._unfit(now)
            if why:
                if unfit_since is None:
                    unfit_since, unfit_why = now, why
                    self.say(f"WAIT: {why}; motion zero")
                    status = ""
                self._command(0.0, 0.0, None, now)
                if now - unfit_since > self.wait_limit:
                    return self._finish(EXIT_UNHEALTHY, f"{unfit_why} for more than {self.wait_limit:.0f} s")
            else:
                if unfit_since is not None:
                    unfit_since = None
                    self.behaviour.resume(now)
                obs = Observation.from_state(now, c.state)
                sp = self.behaviour.step(obs)
                if self._trace:
                    self._trace.write(json.dumps({
                        "t": round(now - self._t0, 3), "wall": round(time.time(), 3), "range": obs.range_cm,
                        "pan": obs.pan_deg, "mode": obs.mode, "lin": round(sp.linear, 3), "ang": round(sp.angular, 3),
                        "pan_sp": sp.pan, **self.behaviour.debug()}) + "\n")
                if sp.status and sp.status != status:
                    status = sp.status
                    self.say(sp.status)
                if sp.finished:
                    return self._finish(EXIT_NO_PROGRESS, f"the behaviour gave up: {sp.finished}")
                self._command(sp.linear, sp.angular, sp.pan, now)
            next_tick += period
            delay = next_tick - self.clock()
            if delay < -period:
                next_tick = self.clock()
            elif delay > 0:
                self._wake.wait(delay)

    def _unfit(self, now: float) -> str:
        c = self.c
        age = c.link_age_s(now)
        st = c.state
        if st is None or age is None or age > STALE_S:
            return f"no State for {age or 0:.1f} s"
        if st.mode == "NO_LINK":
            return "the adapter has no link to the firmware (NO_LINK)"
        if st.mode == "LOW_PACK" or "LOW_PACK" in st.flags:
            return f"the pack is low (LOW_PACK, {st.pack_v:.2f} V)"
        # The voltage is checked here as well, whatever the firmware's flag says.
        if 0 < st.pack_v < self._min_pack_v:
            return f"the pack is low ({st.pack_v:.2f} V, below {self._min_pack_v:.2f} V)"
        if st.mode not in OK_MODES:
            return f"unexpected mode {st.mode or '(none)'}"
        return ""

    def _command(self, linear: float, angular: float, pan: float | None, now: float) -> None:
        c = self.c
        linear = max(-self.speed, min(self.speed, float(linear)))
        angular = max(-self.turn_max, min(self.turn_max, float(angular)))
        c.set_motion("linear", linear)
        c.set_motion("angular", angular)
        if pan is not None and self.pan_range is not None:
            c.set_position("pan", max(self.pan_range[0], min(self.pan_range[1], float(pan))))
        # The re-arm rule (robo/controller.py): after a take, STOP or HOME, motion stays zero until the
        # input has been neutral once; a disarmed tick is that neutral input.
        c.set_motion_engaged(bool(linear or angular) and c.armed)
        c.tick(now)

    def _interrupted(self, why: str) -> int:
        c = self.c
        c.set_motion("linear", 0.0)
        c.set_motion("angular", 0.0)
        c.set_motion_engaged(False)
        if c.holds_control:
            c.tick()             # zero (relayed only if no stop is latched), then free the lease
            c.release()
        self.reason = why
        self.say(f"END: interrupted, {why}; not taking control again")
        return EXIT_INTERRUPTED

    def _finish(self, code: int, why: str) -> int:
        """Motion zero, HOME (waiting for the robot to get there), RELEASE."""
        c = self.c
        self._command(0.0, 0.0, None, self.clock())
        homed = "not homed"
        if c.can_home:
            t_home = self.clock()
            c.home()
            # The adapter says HOMED or HOME_TIMEOUT itself, within its own timeout.
            deadline = t_home + c.home_timeout_s() + HOME_MARGIN_S
            while self.clock() < deadline and c.holds_control:
                codes = [e.code for e in self.events_since(t_home)]
                if "HOMED" in codes:
                    homed = "homed"
                    break
                if "HOME_TIMEOUT" in codes or "HOME_DENIED" in codes:
                    homed = "home failed: " + next(x for x in codes if x in ("HOME_TIMEOUT", "HOME_DENIED"))
                    break
                c.tick()         # the holder's heartbeat while the robot goes home
                time.sleep(1.0 / INTENT_HZ)
        if c.holds_control:
            c.release()
        self.reason = why
        self.say(f"END: {why}; {homed}, control released")
        return code

    def close(self) -> None:
        if self._trace:
            self._trace.close()
            self._trace = None

    def summary(self) -> dict[str, Any]:
        return {"exit_code": self.exit_code, "reason": self.reason, "behaviour": self.behaviour.summary(),
                "intents_sent": self.c.intents_sent, "notes": self.notes}


def build(behaviour: Behaviour, args: argparse.Namespace, *, speed: float, turn_max: float,
          out: Callable[[str], None] | None = None) -> Runner:
    """Select the target (raises TargetError) and make the runner; the caller closes runner.bus."""
    say = out or (lambda s: print(s, flush=True))
    target = select_target(args, out=say)
    say(f"{behaviour.name}: attaching to '{args.robot}' at {target.where}")
    return Runner(behaviour, target.bus, target.description, duration=args.duration, speed=speed,
                  turn_max=turn_max, wait_limit=args.wait_limit, real=args.real, label=args.label, out=out,
                  trace=args.trace, pan_min=args.pan_min, pan_max=args.pan_max)


def main(behaviour: Behaviour, args: argparse.Namespace, *, speed: float, turn_max: float) -> int:
    from robo import crash

    runner: Runner | None = None
    crash.install(behaviour.name, on_crash=lambda: runner and runner.crash_shutdown(),
                  robot_id=args.robot)
    try:
        runner = build(behaviour, args, speed=speed, turn_max=turn_max)
    except TargetError as err:
        print(f"{behaviour.name}: {err}", file=sys.stderr, flush=True)
        return EXIT_TARGET
    if threading.current_thread() is threading.main_thread():
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda s, _f: runner.request_stop(f"{signal.Signals(s).name} received"))
    try:
        code = runner.run()
        summary = runner.summary()
        print(f"{behaviour.name}: exit {code}; states entered {summary['behaviour'].get('states', {})}",
              flush=True)
        if args.summary:
            args.summary.write_text(json.dumps(summary, indent=1))
        return code
    finally:
        runner.close()
        runner.bus.close()
        crash.uninstall()
