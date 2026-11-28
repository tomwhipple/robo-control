"""The whole simulated rover stack, started by the launcher and driven over the bus."""
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus, launch

ROVER = launch.robot_repo("rover")
pytestmark = [
    pytest.mark.timeout(180),
    pytest.mark.skipif(not (ROVER / "robo" / "robot.json").exists(), reason=f"no rover repo at {ROVER}"),
]


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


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
    proc = subprocess.Popen(
        [sys.executable, "-m", "robo.launch", "--robot", "rover", "--sim", "--no-console", "--no-logger",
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
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(15)
        except subprocess.TimeoutExpired:
            proc.kill()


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


def test_drive_stop_and_standoff(stack):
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

    # Re-take, then drive at the wall: the firmware's stand-off stops it short.
    d2.channels["linear"] = 1.0
    d2.take()
    wait_until(lambda: not seen["control"].stopped, 5, "the latch to clear")
    wait_until(lambda: seen["state"].mode == "BLOCKED", 30, "the stand-off")
    time.sleep(1.0)
    final = pose(run_dir)
    assert final["x"] < 2.5 - 0.6, f"stopped too close to the wall: x={final['x']:.2f}"
    assert 0 < final["range_cm"] < 90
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


def test_connect_simulator_starts_the_stack_in_the_consoles_namespace(qtbot, tmp_path, monkeypatch):
    """The Setup tab's button on a console with no simulator: starts the twin and adapter, attaches, and
    the console then drives the twin (asserted on the twin's pose, and the Stop on the wire)."""
    from PyQt6.QtCore import Qt

    from robo.console import connection as conn
    from robo.console.settings import Settings
    from robo.console.simulator import Simulator
    from robo.console.usb_scan import UsbScanner
    from robo.console.window import ConsoleWindow
    from robo.controller import RobotDescription
    from robo.testing.fake_pad import FakePadBackend

    ns = "t_consim_" + uuid.uuid4().hex[:8]
    monkeypatch.setenv("ROBO_NS", ns)
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    monkeypatch.delenv("ROBO_ZENOH_CONNECT", raising=False)
    monkeypatch.delenv("ROBO_SIM_ENDPOINT", raising=False)
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", "tcp/127.0.0.1:0")
    desc_path = ROVER / "robo" / "robot.json"
    sim = Simulator(desc_path, "rover", extra={"twin": ["--no-render"]})
    b = bus.Bus(connect=[], scouting=False)
    win = ConsoleWindow(RobotDescription.load(desc_path), b, label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False),
                        simulator=sim)
    stops: list = []
    try:
        win.show()
        box = win.setup_tab.connection
        assert box.sim_btn.text() == conn.SIM_CONNECT and sim.endpoint is None
        qtbot.mouseClick(box.sim_btn, Qt.MouseButton.LeftButton)
        qtbot.waitUntil(lambda: box.sim_btn.text() == conn.SIM_CONNECTED, timeout=150_000)
        assert win.bus.connect == [sim.endpoint] and win.settings.get(conn.HOST_KEY) is None
        assert box.attached.text().startswith("SIMULATOR")
        run_dir = sim.run_dir
        win.bus.subscribe(bus.robot_key("rover", "cmd/stop"), lambda k, m: stops.append(m))
        qtbot.waitUntil(lambda: win._state is not None and win._state.mode == "IDLE", timeout=15_000)

        win.tabs.setCurrentWidget(win.state_tab)
        win.activateWindow()
        win.setFocus()
        qtbot.waitUntil(win.keyboard_active, timeout=3000)
        win.take_control()
        qtbot.waitUntil(lambda: win.controller.holds_control, timeout=5000)
        start = pose(run_dir)

        qtbot.waitUntil(lambda: win.controller.armed, timeout=3000)   # motion is neutral once after a take

        def forward() -> bool:
            win.keyboard.press("forward")   # held: an offscreen app can report inactive and clear keys
            return pose(run_dir)["x"] - start["x"] > 0.1

        qtbot.waitUntil(forward, timeout=15_000)
        assert stops == []
        win.keyboard.release("forward")
        qtbot.keyClick(win, Qt.Key.Key_Escape)
        qtbot.waitUntil(lambda: any(s.sender_id == win.controller.id for s in stops), timeout=5000)
        qtbot.waitUntil(lambda: win.controller.control_state.stopped, timeout=5000)   # the adapter's own latch
        qtbot.wait(1500)
        x = pose(run_dir)["x"]
        qtbot.wait(500)
        assert abs(pose(run_dir)["x"] - x) < 0.005, "still moving after Stop"
    finally:
        win.shutdown()
        win.deleteLater()
        b.close()
    assert sim.endpoint is None and all(p.poll() is not None for _, p in sim._run.procs)  # stopped with the console


def _desc_and_env(tmp_path, monkeypatch):
    ns = "t_consim_" + uuid.uuid4().hex[:8]
    monkeypatch.setenv("ROBO_NS", ns)
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    monkeypatch.delenv("ROBO_ZENOH_CONNECT", raising=False)
    monkeypatch.delenv("ROBO_SIM_ENDPOINT", raising=False)
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", "tcp/127.0.0.1:0")
    return ROVER / "robo" / "robot.json"


def _children(pids_of: list[int]) -> list[int]:
    alive = []
    for pid in pids_of:
        try:
            os.kill(pid, 0)
            if "Z" not in Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0]:
                alive.append(pid)
        except (OSError, FileNotFoundError):
            pass
    return alive


def test_closing_during_the_start_leaves_no_child_processes(tmp_path, monkeypatch):
    from robo.console.simulator import Simulator

    desc_path = _desc_and_env(tmp_path, monkeypatch)
    sim = Simulator(desc_path, "rover", extra={"twin": ["--no-render"]})
    result: list = []
    t = threading.Thread(target=lambda: result.append(_try(sim.start)), daemon=True)
    t.start()
    wait_until(lambda: sim._run is not None and sim._run.procs, 60, "the first process")
    pids = [p.pid for _, p in sim._run.procs]
    sim.stop()
    t.join(30)
    assert not t.is_alive() and isinstance(result[0], RuntimeError)
    pids += [p.pid for _, p in sim._run.procs]
    wait_until(lambda: not _children(pids), 10, "the children to be gone")


def _try(fn):
    try:
        return fn()
    except Exception as e:
        return e


def test_the_stack_dies_with_a_killed_console(tmp_path, monkeypatch):
    """The console is SIGKILLed with no shutdown(): the simulator's processes still go (Linux)."""
    if not sys.platform.startswith("linux"):
        pytest.skip("parent-death signal is Linux only")
    desc_path = _desc_and_env(tmp_path, monkeypatch)
    out = tmp_path / "pids.txt"
    code = (f"import sys, time; from robo.console.simulator import Simulator; "
            f"s = Simulator(sys.argv[1], 'rover', extra={{'twin': ['--no-render']}}); s.start(); "
            f"open(sys.argv[2], 'w').write(' '.join(str(p.pid) for _, p in s._run.procs)); time.sleep(600)")
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(launch.CHECKOUT), str(launch.CHECKOUT / "build" / "gen" / "py")]))
    proc = subprocess.Popen([sys.executable, "-c", code, str(desc_path), str(out)], env=env, cwd=launch.CHECKOUT)
    try:
        wait_until(lambda: out.exists() and out.read_text().strip(), 120, "the stack")
        pids = [int(p) for p in out.read_text().split()]
        assert _children(pids) == pids
        proc.kill()
        proc.wait(10)
        wait_until(lambda: not _children(pids), 10, "the stack to die with its console")
    finally:
        proc.kill()


def test_a_dead_launcher_simulator_is_not_trusted(tmp_path, monkeypatch):
    from robo.console.simulator import Simulator

    desc_path = _desc_and_env(tmp_path, monkeypatch)
    dead = f"tcp/127.0.0.1:{free_port()}"
    sim = Simulator(desc_path, "rover", extra={"twin": ["--no-render"]}, existing=dead)
    assert sim.endpoint is None
    try:
        endpoint = sim.start()
        assert endpoint != dead and sim.run_dir is not None
    finally:
        sim.stop()


def test_the_launcher_names_its_simulator_and_the_button_reuses_it(stack, tmp_path, monkeypatch):
    """`--sim` sets ROBO_SIM_ENDPOINT; a Simulator that reads it hands that stack back and starts nothing."""
    from robo.console.simulator import Simulator

    b, run_dir = stack
    endpoint = os.environ["ROBO_ZENOH_CONNECT"]
    monkeypatch.setenv("ROBO_SIM_ENDPOINT", endpoint)     # what the launcher puts in the console's environment
    sim = Simulator(ROVER / "robo" / "robot.json", "rover")
    assert sim.endpoint == endpoint and sim.start() == endpoint and sim.run_dir is None
    sim.stop()


def test_launcher_env_carries_sim_endpoint(tmp_path, monkeypatch):
    from robo import launch as L

    class FakeRun(L.Run):
        def start(self, name, cmd, env, cwd):
            self.seen = getattr(self, "seen", {}) | {name: env}
            return type("P", (), {"poll": lambda s: None})()

    run = FakeRun(tmp_path)
    desc = {"launch": {"sim": [{"name": "twin", "cmd": ["x"]}, {"name": "adapter", "bus": "listen", "cmd": ["y"]}]}}
    monkeypatch.setattr(L, "port_open", lambda port: True)
    env = L.start_sim(run, desc, tmp_path, {}, {}, {})
    port = run.ports["bus"]
    assert env["ROBO_SIM_ENDPOINT"] == env["ROBO_ZENOH_CONNECT"] == f"tcp/127.0.0.1:{port}"
    assert run.seen["twin"]["ROBO_SIM_ENDPOINT"] == env["ROBO_SIM_ENDPOINT"]


def test_a_stopped_run_refuses_to_start_anything(tmp_path):
    run = launch.Run(tmp_path)
    run.stop_all()
    with pytest.raises(RuntimeError, match="stopping"):
        run.start("x", [sys.executable, "-c", "pass"], dict(os.environ), tmp_path)
    assert run.procs == []
