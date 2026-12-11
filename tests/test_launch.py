"""The whole simulated rover stack, started by the launcher and driven over the bus."""
import json
import os
import signal
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus, launch
from robo.testing import procs
from robo.testing.wire import free_port

ROVER = launch.robot_repo("rover")
pytestmark = [
    pytest.mark.timeout(180),
    pytest.mark.skipif(not (ROVER / "robo" / "robot.json").exists(), reason=f"no rover repo at {ROVER}"),
]


def wait_until(cond, timeout: float, what: str):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = cond()
        if value:
            return value
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


@pytest.fixture
def stack(tmp_path, monkeypatch):
    port = free_port()
    ns = "t_launch_" + uuid.uuid4().hex[:8]
    env = dict(os.environ, ROBO_NS=ns, QT_QPA_PLATFORM="offscreen")
    proc = procs.popen(
        [sys.executable, "-m", "robo.launch", "--robot", "rover", "--sim", "--core", "--no-console", "--no-logger",
         "--bus-port", str(port), "--run-dir", str(tmp_path), "--extra", "twin=--no-render"],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    monkeypatch.setenv("ROBO_NS", ns)
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
    try:
        wait_until(lambda: (tmp_path / "pose.json").exists() or proc.poll() is not None, 120, "the twin")
        assert proc.poll() is None, proc.stdout.read()
        b = bus.Bus()
        yield b, tmp_path
        b.close()
    finally:
        procs.stop(proc, signal.SIGTERM)   # not SIGINT: see robo/testing/procs.py


def pose(run_dir: Path) -> dict:
    for _ in range(20):
        try:
            return json.loads((run_dir / "pose.json").read_text())
        except (OSError, ValueError):
            time.sleep(0.02)
    raise AssertionError("pose file unreadable")


class Driver:
    """A minimal controller: takes control and streams one Intent every 50 ms."""

    def __init__(self, b: bus.Bus, role=pb.ROLE_HUMAN):
        self.bus, self.id, self.role = b, "test-" + uuid.uuid4().hex[:6], role
        self.channels = {"linear": 0.0, "angular": 0.0}
        self._run = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def take(self):
        self.bus.publish(bus.robot_key("rover", "control/request"), pb.ControlRequest(
            controller_id=self.id, role=self.role, action=pb.ControlRequest.ACTION_TAKE, label="launch test"))

    def start(self):
        self._run.set()
        self._thread.start()

    def stop_stream(self):
        self._run.clear()

    def _loop(self):
        while self._run.is_set():
            self.bus.publish(bus.robot_key("rover", "cmd/intent"),
                             pb.Intent(controller_id=self.id, channels=self.channels))
            time.sleep(0.05)


def test_drive_stop_and_slow_approach(stack):
    b, run_dir = stack
    seen = {}
    b.subscribe(bus.robot_key("rover", "*"), lambda k, m: seen.__setitem__(bus.topic_of(k)[1], m))
    b.subscribe(bus.robot_key("rover", "control/state"), lambda k, m: seen.__setitem__("control", m))

    info = wait_until(lambda: seen.get("info"), 15, "Info")
    assert info.simulated and info.firmware_version and set(info.cameras) == {"mast", "overview"}
    state = wait_until(lambda: seen.get("state") if seen.get("state") and seen["state"].mode == "IDLE" else None,
                       10, "an IDLE State")
    assert {a.name for a in state.actuators} == {"left_wheel", "right_wheel", "pan"}

    d = Driver(b)
    start = pose(run_dir)
    d.channels["linear"] = 0.5
    d.start()
    time.sleep(1.0)
    assert abs(pose(run_dir)["x"] - start["x"]) < 0.01, "moved without holding control"

    d.take()
    wait_until(lambda: seen.get("control") and seen["control"].holder_id == d.id, 5, "control")
    wait_until(lambda: pose(run_dir)["x"] - start["x"] > 0.3, 10, "forward motion")
    assert seen["state"].mode == "MOVING"

    # When the stream stops, the firmware stops by itself.
    d.stop_stream()
    time.sleep(1.0)
    a = pose(run_dir)["x"]
    time.sleep(0.5)
    assert abs(pose(run_dir)["x"] - a) < 0.005, "still moving after the command stream stopped"

    # Stop from someone who does not hold control latches until the next take.
    d2 = Driver(b)
    d2.channels["linear"] = 0.5
    d2.take()
    wait_until(lambda: seen["control"].holder_id == d2.id, 5, "second controller's control")
    d2.start()
    wait_until(lambda: seen["state"].mode == "MOVING", 5, "motion")
    b.publish(bus.robot_key("rover", "cmd/stop"), pb.Stop(sender_id="bystander", reason="test"))
    wait_until(lambda: seen["control"].stopped, 5, "the stop latch")
    time.sleep(1.0)
    a = pose(run_dir)["x"]
    time.sleep(0.5)
    assert abs(pose(run_dir)["x"] - a) < 0.005, "moving while stopped"

    # Re-take, then drive at the wall: the firmware slows the approach to its creep and keeps driving.
    d2.channels["linear"] = 1.0
    d2.take()
    wait_until(lambda: not seen["control"].stopped, 5, "the latch to clear")
    limits = seen["info"].limits
    creep_pwm, creep_cm = float(limits["creep_pwm"]), float(limits["creep_cm"])

    def creeping():
        s = seen["state"]
        left = next(a for a in s.actuators if a.name == "left_wheel")
        return "SLOWED" in s.flags and left.commanded > creep_pwm and abs(left.applied - creep_pwm) < 1

    wait_until(creeping, 30, "the creep near the wall")
    assert seen["state"].mode == "MOVING"
    assert 0 < pose(run_dir)["range_cm"] < creep_cm + 5
    d2.stop_stream()


def test_home(stack):
    b, run_dir = stack
    seen: dict = {}
    events: list = []
    b.subscribe(bus.robot_key("rover", "state"), lambda k, m: seen.__setitem__("state", m))
    b.subscribe(bus.robot_key("rover", "control/state"), lambda k, m: seen.__setitem__("control", m))
    b.subscribe(bus.robot_key("rover", "event"), lambda k, m: events.append(m))
    wait_until(lambda: seen.get("state") and seen["state"].mode == "IDLE", 15, "an IDLE State")
    assert seen["state"].at_home, "the twin starts stopped with the pan centred"

    d = Driver(b)
    d.take()
    wait_until(lambda: seen.get("control") and seen["control"].holder_id == d.id, 5, "control")
    start = pose(run_dir)
    d.channels.update(linear=0.4, pan=60.0)
    d.start()
    wait_until(lambda: pose(run_dir)["x"] - start["x"] > 0.15 and pose(run_dir)["pan_deg"] > 50, 10,
               "driving with the pan turned")
    assert not seen["state"].at_home
    d.stop_stream()
    b.publish(bus.robot_key("rover", "cmd/home"), pb.Home(controller_id=d.id))
    wait_until(lambda: any(e.code == "HOMED" for e in events), 5, "HOMED")
    assert [e.code for e in events if e.code.startswith("HOME")] == ["HOME", "HOMED"]
    wait_until(lambda: seen["state"].at_home, 2, "State.at_home")
    wait_until(lambda: abs(pose(run_dir)["pan_deg"]) < 2, 5, "the pan back at 0")
    p = pose(run_dir)
    assert p["left_pwm"] == 0 and p["right_pwm"] == 0 and p["pan_cmd"] == 0
    time.sleep(0.5)
    p2 = pose(run_dir)
    assert abs(p2["x"] - p["x"]) < 0.005 and abs(p2["wheel_l"]) < 0.5 and abs(p2["wheel_r"]) < 0.5, (p, p2)


def _pids_under(pid: int) -> list[int]:
    out = subprocess.run(["pgrep", "-P", str(pid)], capture_output=True, text=True)
    return [int(p) for p in out.stdout.split()]


@pytest.mark.timeout(420)
def test_new_simulator_from_the_dialog_then_a_second_console_on_it(qtbot, tmp_path, monkeypatch):
    """The New Connection dialog, driven by the test: "+ New simulator: Rover" starts the launcher, which starts
    the stack and a console window attached to it; the registry lists the simulator; a second console opened
    on that running simulator sees its State; closing the simulator's own console removes the record and
    leaves no stack process, and the second console stays, no longer attached."""
    from PyQt6.QtCore import Qt

    from robo import registry
    from robo.console import new_connection as nc

    ns = "t_newsim_" + uuid.uuid4().hex[:8]
    monkeypatch.setenv("ROBO_NS", ns)
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setenv("ROBO_CRASH_DIR", str(tmp_path / "crashes"))
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))   # this test's registry, and its children's
    for var in ("ROBO_ZENOH_CONNECT", "ROBO_ZENOH_LISTEN", "ROBO_ZENOH_SCOUTING"):
        monkeypatch.delenv(var, raising=False)
    children: list[nc.Spawned] = []

    def spawner(job: nc.Launch) -> nc.Spawned:
        children.append(nc.spawn(job))
        return children[-1]

    def dialog() -> nc.NewConnectionDialog:
        d = nc.NewConnectionDialog(None, spawner=spawner,
                                   launcher_extra=["--no-logger", "--core", "--extra", "twin=--no-render",
                                                   "--bus-port", str(free_port())])
        qtbot.addWidget(d)
        d.show()
        return d

    def record(pid: int):
        return next((c for c in registry.open_consoles() if c.pid == pid), None)

    try:
        dlg = dialog()
        assert dlg._select("new:rover") and dlg.selected().title == "+ New simulator: Rover"
        qtbot.mouseClick(dlg.open_btn, Qt.MouseButton.LeftButton)
        [launcher] = children
        qtbot.waitUntil(lambda: not dlg.isVisible(), timeout=300_000)
        assert dlg.opening.state == nc.OPEN, dlg.status.text()
        [sim] = registry.running_sims()
        assert (sim.robot_id, sim.namespace, sim.pid) == ("rover", ns, launcher.pid)
        [own] = [c for c in registry.open_consoles() if c.ppid == launcher.pid]
        assert own.connect == [sim.endpoint] and own.namespace == ns and not own.scouting
        qtbot.waitUntil(lambda: record(own.pid) and record(own.pid).attached and record(own.pid).simulated,
                        timeout=30_000)
        stack = _pids_under(launcher.pid)
        assert own.pid in stack and len(stack) == 3, stack               # twin, adapter, console

        dlg2 = dialog()
        qtbot.waitUntil(lambda: dlg2._select(f"sim:{launcher.pid}"), timeout=5000)
        assert dlg2.tree.currentItem().text(2).endswith("open in another window")
        qtbot.mouseClick(dlg2.open_btn, Qt.MouseButton.LeftButton)
        second = children[1]
        qtbot.waitUntil(lambda: not dlg2.isVisible(), timeout=60_000)
        qtbot.waitUntil(lambda: record(second.pid) and record(second.pid).attached and record(second.pid).simulated,
                        timeout=30_000)                                    # its State and Info arrive
        rec = record(second.pid)
        assert rec.connect == [sim.endpoint] and rec.namespace == ns and rec.ppid == os.getpid()

        # A new window never takes control by itself.
        b = bus.Bus(connect=[sim.endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
        seen: list = []
        b.subscribe(bus.robot_key("rover", "control/state"), lambda k, m: seen.append(m))
        wait_until(lambda: seen, 10, "a ControlState")
        b.close()
        assert seen[-1].holder_id == ""

        os.kill(own.pid, signal.SIGTERM)                                   # close the simulator's own console
        wait_until(lambda: launcher.poll() is not None, 30, "the launcher to exit")
        assert registry.read(registry.SIMS, registry.SimRecord) == []      # removed by the launcher itself
        wait_until(lambda: not [p for p in stack if registry.pid_alive(p)], 15, "the stack to be gone")
        assert second.poll() is None                                       # the observer stays, not attached
        qtbot.waitUntil(lambda: record(second.pid) is not None and not record(second.pid).attached, timeout=10_000)
    finally:
        for c in children:   # each in a session of its own (nc.spawn): stop it and everything it started
            procs.stop(c.proc, signal.SIGTERM)
    assert registry.open_consoles() == []


def test_the_launcher_without_a_robot_opens_the_chooser(tmp_path):
    env = dict(os.environ, QT_QPA_PLATFORM="offscreen", ROBO_CRASH_DIR=str(tmp_path / "crashes"))
    proc = procs.run([sys.executable, "-m", "robo.launch", "--extra", f"console=--screenshot {tmp_path / 'c.png'} "
                      "--screenshot-after 1 --exit-after 1.5"], env=env, capture_output=True, text=True,
                     timeout=60, cwd=launch.CHECKOUT)
    assert proc.returncode == 0, proc.stderr
    assert (tmp_path / "c.png").exists()
    bad = procs.run([sys.executable, "-m", "robo.launch", "--sim"], env=env, capture_output=True, text=True,
                    timeout=60, cwd=launch.CHECKOUT)
    assert bad.returncode == 2 and "need --robot" in bad.stderr


def test_start_sim_returns_the_environment_that_reaches_the_stack(tmp_path, monkeypatch):
    from robo import launch as L

    class FakeRun(L.Run):
        def start(self, name, cmd, env, cwd):
            self.seen = getattr(self, "seen", {}) | {name: env}
            return type("P", (), {"poll": lambda s: None})()

    run = FakeRun(tmp_path)
    desc = {"launch": {"sim": [{"name": "twin", "cmd": ["x"]}, {"name": "adapter", "bus": "listen", "cmd": ["y"]}]}}
    monkeypatch.setattr(L, "port_open", lambda port: True)
    env = L.start_sim(run, desc, tmp_path, {"ROBO_NS": "t_x"}, {}, {})
    endpoint = f"tcp/127.0.0.1:{run.ports['bus']}"
    assert {k: v for k, v in env.items() if k.startswith("ROBO_")} == {
        "ROBO_NS": "t_x", "ROBO_ZENOH_SCOUTING": "0", "ROBO_ZENOH_CONNECT": endpoint,
        "ROBO_ZENOH_LISTEN": "tcp/127.0.0.1:0"}
    assert run.seen["twin"] == env and run.seen["adapter"]["ROBO_ZENOH_LISTEN"] == endpoint
