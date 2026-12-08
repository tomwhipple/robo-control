"""The whole simulated biped stack, started by the launcher from the biped's description (its link twin and
the REAL bipedd, built against this checkout), driven by this repo's Controller over the bus: take, arm,
walk, stop, take again, home.

It needs the biped's checkout to have robo/robot.json (robots.json, or ROBO_ROBOT_PATH_BIPED=<checkout>)
and its `make robo-control` to build bipedd here; without either it skips, saying which."""
import os
import signal
import subprocess
import sys
import threading
import time
import uuid

import pytest

import robo_v1_pb2 as pb
from robo import bus, launch
from robo.controller import ARMED_FLAG, Controller, RobotDescription
from robo.testing import procs
from robo.testing.wire import free_port

BIPED = launch.robot_repo("biped")
DESCRIPTION = BIPED / "robo" / "robot.json"
pytestmark = [
    pytest.mark.timeout(240),
    pytest.mark.skipif(not DESCRIPTION.exists(),
                       reason=f"the biped checkout {BIPED} has no robo/robot.json, so no bipedd to start "
                              "(ROBO_ROBOT_PATH_BIPED=<checkout> names one that has it)"),
]


def wait_until(cond, timeout: float, what: str):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = cond()
        if value:
            return value
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


def build_bipedd() -> None:
    """The biped's `make robo-control` for this checkout, under its lock (a no-op when it is current)."""
    r = subprocess.run([sys.executable, "-m", "robo.robot_lock", "--repo", str(BIPED), "--robot", "biped",
                        "--checkout", str(launch.CHECKOUT), "--build", "--label", "test_launch_biped"],
                       capture_output=True, text=True, timeout=900)
    if r.returncode != 0:
        tail = "\n".join((r.stdout + r.stderr).strip().splitlines()[-15:])
        pytest.skip(f"the biped's `make robo-control` failed in {BIPED}, so bipedd cannot run:\n{tail}")


class Ticker:
    """The console's 20 Hz command tick, on a thread."""

    def __init__(self, c: Controller) -> None:
        self.c = c
        self._run = threading.Event()
        self._run.set()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while self._run.is_set():
            self.c.tick()
            time.sleep(0.05)

    def close(self) -> None:
        self._run.clear()
        self._thread.join(1)


@pytest.fixture
def stack(tmp_path, monkeypatch):
    build_bipedd()
    port = free_port()
    ns = "t_launch_biped_" + uuid.uuid4().hex[:8]
    env = dict(os.environ, ROBO_NS=ns, QT_QPA_PLATFORM="offscreen")
    proc = procs.popen(
        [sys.executable, "-m", "robo.launch", "--robot", "biped", "--sim", "--no-console", "--no-logger", "--no-build",
         "--bus-port", str(port), "--run-dir", str(tmp_path)],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    monkeypatch.setenv("ROBO_NS", ns)
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
    b = None
    try:
        b = bus.Bus()
        yield b, proc
    finally:
        if b is not None:
            b.close()
        procs.stop(proc, signal.SIGTERM)   # not SIGINT: see robo/testing/procs.py


def test_take_arm_walk_stop_and_home_through_bipedd(stack):
    b, proc = stack
    events: list[pb.Event] = []
    b.subscribe(bus.robot_key("biped", "event"), lambda k, m: events.append(m))
    d = RobotDescription.load(DESCRIPTION)
    c = Controller(b, d, role=pb.ROLE_HUMAN, label="launch test")
    try:
        wait_until(lambda: c.info is not None and c.state is not None and c.control_state is not None
                   or proc.poll() is not None, 60, "the biped's Info and State")
        assert proc.poll() is None, proc.stdout.read()
        assert c.info.simulated and c.info.kind == "biped"
        wait_until(lambda: c.state.mode == "BENCH", 15, f"BENCH (State is {c.state.mode})")
        assert ARMED_FLAG not in c.state.flags and len(c.state.actuators) == len(d.actuators)
        codes = lambda *which: [e.code for e in events if e.code in which]   # noqa: E731

        # Take, then ARM: the State says ARMED and the robot stands.
        c.take()
        wait_until(lambda: c.holds_control, 5, "control")
        ticker = Ticker(c)
        try:
            # No `arm` until bipedd's first State after the grant; then the first `arm` (0) is only recorded.
            wait_until(lambda: c.arm_status().setpoint == 0.0, 5, "the arm setpoint from a State after the grant")
            wait_until(lambda: c.can_arm, 5, "bipedd recording this hold's first arm (State.last_intent_seq)")
            time.sleep(0.3)
            assert codes("ARMED", "BENCHED") == [], "a take armed or benched the robot"
            assert c.set_arm(True)
            wait_until(lambda: ARMED_FLAG in c.state.flags, 5, "ARMED in State.flags")
            wait_until(lambda: c.state.mode in ("STAND", "LIVE"), 5, f"STAND (State is {c.state.mode})")
            assert codes("ARMED") == ["ARMED"]

            # Walk: neutral once (it was, at the take), then forward.
            c.set_motion("vx", 0.3)
            c.set_motion_engaged(True)
            wait_until(lambda: c.state.mode == "LIVE", 5, f"LIVE (State is {c.state.mode})")
            c.set_motion("vx", 0.0)
            c.set_motion_engaged(False)

            # Stop: the robot benches, the stop latches until the next take.
            c.stop("launch test", wait=True)
            wait_until(lambda: c.stopped, 5, "the stop latch")
            wait_until(lambda: ARMED_FLAG not in c.state.flags, 5, "ARMED gone after the stop")
            assert "BENCHED" in codes("BENCHED")
            assert c.arm_status().setpoint == 0.0 and not c.can_arm

            # Take again (clears the stop), then HOME: a servo reset, HOMED within the adapter's timeout.
            c.take()
            wait_until(lambda: c.holds_control and not c.stopped, 5, "control again")
            wait_until(lambda: c.arm_status().setpoint == 0.0, 5, "the arm setpoint after the second grant")
            wait_until(lambda: c.state.mode == "BENCH", 10, f"BENCH after the stop (State is {c.state.mode})")
            assert c.home_timeout_s() > 3.0, "the biped's adapter says its own HOME timeout"
            time.sleep(1.5)     # bipedd denies a Home while a stop burst (1 s after the last Stop) goes out
            t_home = len(events)
            assert c.home()
            try:
                wait_until(lambda: any(e.code in ("HOMED", "HOME_TIMEOUT") for e in events[t_home:]),
                           c.home_timeout_s() + 5, "HOMED or HOME_TIMEOUT")
            except AssertionError as e:
                raise AssertionError(f"{e}; events since the HOME: {[(x.code, x.text) for x in events[t_home:]]}; "
                                     f"State {c.state.mode} {list(c.state.flags)}") from None
            assert [e.code for e in events[t_home:] if e.code in ("HOMED", "HOME_TIMEOUT")] == ["HOMED"], \
                [(e.code, e.text) for e in events[t_home:]]
            wait_until(lambda: c.state.at_home, 5, "at_home")
            assert ARMED_FLAG not in c.state.flags and codes("ARMED") == ["ARMED"], "nothing armed it again"
        finally:
            ticker.close()
        c.release()
        wait_until(lambda: c.control_state.holder_id == "", 5, "the release")
    finally:
        if c.holds_control:
            c.release()
