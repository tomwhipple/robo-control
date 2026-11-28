"""The Setup tab's robot connection: which host the console is attached to, and switching it, asserted on
what the (fake) adapters receive."""
import os
import threading

import pytest
from PyQt6.QtCore import Qt

import robo_v1_pb2 as pb
from robo.console import connection as conn
from robo.console.settings import Settings
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_pad import FakePadBackend
from robo.testing.wire import Wire, free_port

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)
K = Qt.Key


@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch, hostname="robot-a").start()
    yield w
    w.close()


@pytest.fixture
def console(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    win.activateWindow()
    qtbot.waitUntil(win.isActiveWindow, timeout=3000)
    qtbot.waitUntil(lambda: win.controller.control_state is not None and win._state is not None, timeout=8000)
    yield win
    win.shutdown()
    win.deleteLater()


def box(win) -> conn.RobotConnectionBox:
    return win.setup_tab.connection


def apply(qtbot, win, text: str) -> None:
    win.tabs.setCurrentWidget(win.setup_tab)
    box(win).field.setText(text)
    qtbot.mouseClick(box(win).connect_btn, Qt.MouseButton.LeftButton)


def from_me(adapter, win, topic):
    cid = win.controller.id
    return [r for r in adapter.received if r.topic == topic
            and getattr(r.msg, "controller_id", getattr(r.msg, "sender_id", None)) == cid]


def test_shows_the_launcher_endpoint_and_the_robots_host(qtbot, wire, console):
    b = box(console)
    assert b.field.text() == wire.endpoint
    assert b.message.text() == "(set by the launcher for this run)"
    qtbot.waitUntil(lambda: "robot-a" in b.attached.text(), timeout=4000)
    assert wire.endpoint in b.attached.text()                     # Info.endpoints: the adapter's listen endpoint
    assert b.via.text() == f"direct: {wire.endpoint}"


def test_switching_robot_releases_control_first_and_never_carries_it(qtbot, wire, console):
    a = wire.adapter
    b_adapter, b_endpoint = wire.another_adapter(hostname="robot-b", pack_v=12.3)
    console.take_control()
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    qtbot.waitUntil(lambda: len(from_me(a, console, "cmd/intent")) > 3, timeout=2000)
    generation = console.bus.generation
    apply(qtbot, console, b_endpoint)

    # A got Stop, then RELEASE, before the switch.
    qtbot.waitUntil(lambda: a.holder_id == "", timeout=3000)
    kinds = [("stop" if r.topic == "cmd/stop" else r.msg.action) for r in a.received
             if r.topic in ("cmd/stop", "control/request")
             and (getattr(r.msg, "sender_id", "") == console.controller.id
                  or getattr(r.msg, "controller_id", "") == console.controller.id)]
    release = kinds.index(pb.ControlRequest.ACTION_RELEASE)
    assert "stop" in kinds[:release] and a.stopped

    qtbot.waitUntil(lambda: "robot-b" in box(console).attached.text(), timeout=6000)
    assert console.bus.generation == generation + 1
    assert box(console).via.text() == f"direct: {b_endpoint}"
    qtbot.waitUntil(lambda: console.bar.pack.text() == "12.30 V", timeout=2000)
    assert box(console).message.text() == ""                     # the launcher note is gone
    assert console.settings.get("robot_host") == b_endpoint
    assert Settings("rover", console.settings.path.parent).get("robot_host") == b_endpoint

    # B never hears an Intent from this console until it takes control again.
    n_a = len(from_me(a, console, "cmd/intent"))
    qtbot.wait(800)
    assert not console.controller.wants_control and not console.controller.holds_control
    assert from_me(b_adapter, console, "cmd/intent") == []
    assert from_me(b_adapter, console, "control/request") == []
    assert len(from_me(a, console, "cmd/intent")) == n_a
    assert b_adapter.holder_id == ""
    console.take_control()
    qtbot.waitUntil(lambda: b_adapter.holder_id == console.controller.id, timeout=3000)
    qtbot.waitUntil(lambda: len(from_me(b_adapter, console, "cmd/intent")) > 3, timeout=2000)


def test_stale_state_is_cleared_while_switching(qtbot, wire, console):
    _b, b_endpoint = wire.another_adapter(hostname="robot-b", pack_v=12.3)
    qtbot.waitUntil(lambda: console.bar.mode.text() == "IDLE", timeout=2000)
    apply(qtbot, console, b_endpoint)
    console.refresh()
    assert console._state is None and console._info is None      # cleared at once, on the GUI thread
    assert console.bar.mode.text() == "NO DATA" and console.bar.holder.text() == "Unknown"
    assert box(console).attached.text().startswith("connecting to")
    qtbot.waitUntil(lambda: console.bar.pack.text() == "12.30 V", timeout=6000)
    packs = set()
    for _ in range(20):                                            # A keeps publishing 11.80 V: never shown
        qtbot.wait(50)
        packs.add(console.bar.pack.text())
        packs.add(f"{console._state.pack_v:.2f} V" if console._state else "")
    assert packs == {"12.30 V"}, packs


def test_unreachable_endpoint_says_so_and_the_gui_keeps_ticking(qtbot, wire, console):
    dead = f"tcp/127.0.0.1:{free_port()}"
    apply(qtbot, console, dead)
    ticks = console.ticks
    qtbot.waitUntil(lambda: box(console).via.text() == f"no robot answered at {dead}", timeout=8000)
    assert box(console).attached.text() == "not attached — no data from rover"
    assert console.bar.mode.text() == "NO DATA"
    assert console.ticks - ticks > 40                              # ~20 Hz throughout
    assert box(console).field.isEnabled() and box(console).connect_btn.isEnabled()
    apply(qtbot, console, "no-such-host.invalid")                  # does not resolve
    qtbot.waitUntil(lambda: box(console).via.text() == "no robot answered at tcp/no-such-host.invalid:7447",
                    timeout=8000)
    apply(qtbot, console, wire.endpoint)                           # and back
    qtbot.waitUntil(lambda: "robot-a" in box(console).attached.text(), timeout=6000)


def test_use_local_network_returns_to_scouting(qtbot, wire, console):
    console.settings.set("robot_host", "rover.local")
    qtbot.mouseClick(box(console).local_btn, Qt.MouseButton.LeftButton)
    qtbot.waitUntil(lambda: not console._reconnecting and console.bus.generation == 1, timeout=5000)
    assert console.bus.connect == [] and console.bus.scouting is True
    assert box(console).field.text() == ""
    assert console.settings.get("robot_host") is None
    assert "local network" in box(console).via.text()


@pytest.mark.parametrize("text", ["rover pi", "fd00::1", "rover.local:99999", "http://rover", "a_b"])
def test_invalid_input_is_rejected_without_reconnecting(qtbot, wire, console, text):
    apply(qtbot, console, text)
    qtbot.wait(300)
    assert console.bus.generation == 0 and not console._reconnecting
    assert box(console).message.text() and console.settings.get("robot_host") is None
    assert box(console).field.text() == text                       # left for the operator to correct


def test_typing_a_host_never_drives_and_esc_still_stops(qtbot, wire, console):
    console.take_control()
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    console.tabs.setCurrentWidget(console.setup_tab)
    field = box(console).field
    field.setFocus()
    qtbot.waitUntil(field.hasFocus, timeout=1000)
    field.clear()
    qtbot.keyClicks(field, "wasd q e ")
    qtbot.keyPress(field, K.Key_W)
    qtbot.wait(400)
    qtbot.keyRelease(field, K.Key_W)
    intents = from_me(wire.adapter, console, "cmd/intent")
    assert intents and all(r.msg.channels["linear"] == 0 and r.msg.channels["angular"] == 0 for r in intents)
    assert from_me(wire.adapter, console, "cmd/stop") == []
    assert console.bus.generation == 0                             # typing alone does not reconnect
    qtbot.keyClick(field, K.Key_Escape)
    qtbot.waitUntil(lambda: len(from_me(wire.adapter, console, "cmd/stop")) == 3, timeout=2000)


# -- the startup rule ----------------------------------------------------------------------------------
def test_startup_precedence(tmp_path):
    s = Settings("rover", tmp_path)
    s.set(conn.HOST_KEY, "rover.local")
    again = Settings("rover", tmp_path)                            # round trip through the file
    assert again.get(conn.HOST_KEY) == "rover.local"

    launcher = conn.startup_connection(again, {"ROBO_ZENOH_CONNECT": "tcp/127.0.0.1:5000"})
    assert (launcher.source, launcher.text, launcher.connect) == (conn.LAUNCHER, "tcp/127.0.0.1:5000", None)

    saved = conn.startup_connection(again, {})
    assert (saved.source, saved.text, saved.connect, saved.scouting) == (
        conn.SAVED, "rover.local", ["tcp/rover.local:7447"], False)

    again.set(conn.HOST_KEY, None)
    local = conn.startup_connection(again, {})
    assert (local.source, local.text, local.connect, local.scouting) == (conn.LOCAL, "", None, None)

    again.set(conn.HOST_KEY, "not a host")
    bad = conn.startup_connection(again, {})
    assert bad.source == conn.LOCAL and "ignored" in bad.note


def test_launcher_gives_a_real_runs_logger_the_saved_host(tmp_path, monkeypatch):
    from robo.launch import logger_env

    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path))
    assert logger_env({"A": "1"}, "rover") == {"A": "1"}                  # nothing saved: multicast
    Settings("rover", tmp_path).set(conn.HOST_KEY, "192.168.2.31")
    env = logger_env({"A": "1"}, "rover")
    assert env["ROBO_ZENOH_CONNECT"] == "tcp/192.168.2.31:7447" and env["ROBO_ZENOH_SCOUTING"] == "0"
    assert logger_env({"ROBO_ZENOH_CONNECT": "tcp/x:1"}, "rover") == {"ROBO_ZENOH_CONNECT": "tcp/x:1"}


# -- Connect simulator ---------------------------------------------------------------------------------
class StubSimulator:
    """Stands in for the simulated stack: "starts" by handing out the endpoint of a fake simulated adapter."""

    def __init__(self, endpoint: str, delay_s: float = 0.0, error: str = "", gate=None) -> None:
        """`gate`: a threading.Event start() waits for (the test opens it), instead of sleeping."""
        self.endpoint_, self.delay_s, self.error, self.gate = endpoint, delay_s, error, gate
        self.starts = 0
        self.stopped = False
        self.running = False

    @property
    def endpoint(self):
        return self.endpoint_ if self.running else None

    def start(self) -> str:
        import time
        self.starts += 1
        time.sleep(self.delay_s)
        if self.gate is not None:
            assert self.gate.wait(30), "the test never opened the gate"
        if self.error:
            raise RuntimeError(self.error)
        self.running = True
        return self.endpoint_

    def stop(self) -> None:
        self.stopped = True


@pytest.fixture
def real_robot_wire(monkeypatch):
    w = Wire(monkeypatch, hostname="real-robot", simulated=False).start()
    yield w
    w.close()


def make_console(qtbot, wire, tmp_path, monkeypatch, simulator):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False),
                        simulator=simulator)
    win.show()
    win.activateWindow()
    qtbot.waitUntil(win.isActiveWindow, timeout=3000)
    qtbot.waitUntil(lambda: win.controller.control_state is not None and win._state is not None, timeout=8000)
    return win


def test_connect_simulator_releases_control_first_then_attaches_without_saving(
        qtbot, real_robot_wire, tmp_path, monkeypatch):
    wire = real_robot_wire
    sim_adapter, sim_endpoint = wire.another_adapter(hostname="sim-host", simulated=True, pack_v=12.3)
    stub = StubSimulator(sim_endpoint, delay_s=0.5)
    win = make_console(qtbot, wire, tmp_path, monkeypatch, stub)
    try:
        real = wire.adapter
        win.settings.set(conn.HOST_KEY, "rover.local")
        b = box(win)
        win.tabs.setCurrentWidget(win.setup_tab)
        assert b.sim_btn.text() == conn.SIM_CONNECT and b.sim_btn.isEnabled()
        qtbot.waitUntil(lambda: "real-robot" in b.attached.text(), timeout=4000)
        assert "SIMULATOR" not in b.attached.text()

        win.take_control()
        qtbot.waitUntil(lambda: win.controller.holds_control, timeout=3000)
        qtbot.waitUntil(lambda: len(from_me(real, win, "cmd/intent")) > 3, timeout=2000)
        qtbot.mouseClick(b.sim_btn, Qt.MouseButton.LeftButton)

        # While the stack starts the button says so, and control of the real robot is already gone.
        assert b.sim_btn.text() == conn.SIM_STARTING and not b.sim_btn.isEnabled()
        assert not win.controller.holds_control and win.bus.generation == 0
        qtbot.mouseClick(b.sim_btn, Qt.MouseButton.LeftButton)
        qtbot.waitUntil(lambda: win.bus.generation == 1, timeout=8000)
        assert stub.starts == 1

        # The robot got Stop, then RELEASE, before the switch; the simulator never heard of this console's control.
        qtbot.waitUntil(lambda: real.holder_id == "", timeout=3000)
        kinds = [("stop" if r.topic == "cmd/stop" else r.msg.action) for r in real.received
                 if r.topic in ("cmd/stop", "control/request")
                 and (getattr(r.msg, "sender_id", "") == win.controller.id
                      or getattr(r.msg, "controller_id", "") == win.controller.id)]
        assert "stop" in kinds[:kinds.index(pb.ControlRequest.ACTION_RELEASE)] and real.stopped

        qtbot.waitUntil(lambda: "sim-host" in b.attached.text(), timeout=6000)
        assert b.attached.text().startswith("SIMULATOR")
        assert b.via.text() == f"direct: {sim_endpoint}"
        assert b.sim_btn.text() == conn.SIM_CONNECTED and not b.sim_btn.isEnabled()
        qtbot.waitUntil(lambda: win.bar.pack.text() == "12.30 V", timeout=2000)
        assert win.settings.get(conn.HOST_KEY) == "rover.local"    # the real host is still the saved one
        assert b.field.text() == wire.endpoint                     # what the console was started with

        n_real = len(from_me(real, win, "cmd/intent"))
        qtbot.wait(800)
        assert not win.controller.wants_control and not win.controller.holds_control
        assert from_me(sim_adapter, win, "cmd/intent") == []
        assert from_me(sim_adapter, win, "control/request") == []
        assert len(from_me(real, win, "cmd/intent")) == n_real
        assert sim_adapter.holder_id == ""

        # Taking control works as always, now on the simulator.
        win.take_control()
        qtbot.waitUntil(lambda: sim_adapter.holder_id == win.controller.id, timeout=3000)
        qtbot.waitUntil(lambda: len(from_me(sim_adapter, win, "cmd/intent")) > 3, timeout=2000)
        assert real.holder_id == ""
    finally:
        win.shutdown()
        win.deleteLater()
    assert stub.stopped


def test_connect_simulator_reuses_a_running_simulator_and_is_off_when_connected(
        qtbot, real_robot_wire, tmp_path, monkeypatch):
    wire = real_robot_wire
    _sim_adapter, sim_endpoint = wire.another_adapter(hostname="sim-host", simulated=True)
    stub = StubSimulator(sim_endpoint)
    win = make_console(qtbot, wire, tmp_path, monkeypatch, stub)
    try:
        b = box(win)
        qtbot.mouseClick(b.sim_btn, Qt.MouseButton.LeftButton)
        qtbot.waitUntil(lambda: b.sim_btn.text() == conn.SIM_CONNECTED, timeout=8000)
        assert win.bus.connect == [sim_endpoint]
        # Back to the robot, then the button again: the same simulator, not a second start.
        apply(qtbot, win, wire.endpoint)
        qtbot.waitUntil(lambda: "real-robot" in b.attached.text() and b.sim_btn.isEnabled(), timeout=8000)
        assert b.sim_btn.text() == conn.SIM_CONNECT
        qtbot.mouseClick(b.sim_btn, Qt.MouseButton.LeftButton)
        qtbot.waitUntil(lambda: b.sim_btn.text() == conn.SIM_CONNECTED, timeout=8000)
        assert win.bus.connect == [sim_endpoint]
        assert stub.starts == 2 and win.bus.generation == 3        # start() hands back the running endpoint
    finally:
        win.shutdown()
        win.deleteLater()


def test_connect_simulator_failure_keeps_the_old_robot_released(qtbot, real_robot_wire, tmp_path, monkeypatch):
    wire = real_robot_wire
    stub = StubSimulator("tcp/127.0.0.1:1", error="adapter exited with code 1:\nno such port")
    win = make_console(qtbot, wire, tmp_path, monkeypatch, stub)
    try:
        b = box(win)
        win.take_control()
        qtbot.waitUntil(lambda: win.controller.holds_control, timeout=3000)
        qtbot.mouseClick(b.sim_btn, Qt.MouseButton.LeftButton)
        qtbot.waitUntil(lambda: b.message.text().startswith("could not start the simulator"), timeout=4000)
        assert "adapter exited" in b.message.text()
        assert b.sim_btn.isEnabled() and b.sim_btn.text() == conn.SIM_CONNECT
        qtbot.wait(500)
        assert win.bus.generation == 0                                       # still on the old robot
        assert not win.controller.holds_control and wire.adapter.holder_id == ""   # released at the click
        assert len(from_me(wire.adapter, win, "cmd/stop")) >= 1
    finally:
        win.shutdown()
        win.deleteLater()


def test_a_launcher_simulator_reads_as_connected(qtbot, wire, console):
    # The Wire's fake adapter is simulated: the console it launched is already on a simulator.
    qtbot.waitUntil(lambda: box(console).attached.text().startswith("SIMULATOR"), timeout=4000)
    assert box(console).sim_btn.text() == conn.SIM_CONNECTED and not box(console).sim_btn.isEnabled()


def kinds_from(adapter, win):
    """What an adapter got from this console, in order: 'stop', 'home', or the ControlRequest action."""
    out = []
    for r in adapter.received:
        if getattr(r.msg, "sender_id", getattr(r.msg, "controller_id", None)) != win.controller.id:
            continue
        if r.topic == "cmd/stop":
            out.append("stop")
        elif r.topic == "cmd/home":
            out.append("home")
        elif r.topic == "control/request":
            out.append(r.msg.action)
        elif r.topic == "cmd/intent":
            out.append("intent")
    return out


def test_click_releases_at_once_and_start_phase_refuses_take_home_and_motion(
        qtbot, real_robot_wire, tmp_path, monkeypatch):
    wire = real_robot_wire
    sim_adapter, sim_endpoint = wire.another_adapter(hostname="sim-host", simulated=True)
    gate = threading.Event()
    stub = StubSimulator(sim_endpoint, gate=gate)
    win = make_console(qtbot, wire, tmp_path, monkeypatch, stub)
    try:
        real = wire.adapter
        b = box(win)
        win.take_control()
        qtbot.waitUntil(lambda: win.controller.holds_control, timeout=3000)
        qtbot.waitUntil(lambda: len(from_me(real, win, "cmd/intent")) > 3, timeout=2000)
        qtbot.mouseClick(b.sim_btn, Qt.MouseButton.LeftButton)

        # (a) Stop, then RELEASE, on the real adapter right away: the simulator is not up yet.
        qtbot.waitUntil(lambda: pb.ControlRequest.ACTION_RELEASE in kinds_from(real, win), timeout=2000)
        assert win.bus.generation == 0 and not stub.running
        kinds = kinds_from(real, win)
        assert kinds.index("stop") < kinds.index(pb.ControlRequest.ACTION_RELEASE)
        qtbot.waitUntil(lambda: real.holder_id == "" and real.stopped, timeout=2000)
        assert win.switch_notice.isVisible()                          # on every tab, not only Setup
        win.tabs.setCurrentWidget(win.state_tab)
        assert win.switch_notice.isVisible()

        # (b) TAKE (button and key), HOME (button and key) send nothing to either adapter.
        before_real, before_sim = len(real.received), len(sim_adapter.received)
        win.bar.take_clicked.emit()
        win.bar.home_clicked.emit()
        win.take_control()
        win.home()
        qtbot.keyClick(win, Qt.Key.Key_T)
        qtbot.keyClick(win, Qt.Key.Key_H)
        # (c) a held motion key sends no Intent to either adapter.
        for _ in range(15):
            win.keyboard.press("forward")
            qtbot.wait(50)
        win.keyboard.release("forward")
        assert [k for k in kinds_from(real, win)[len(kinds):] if k != "stop"] == []
        assert [r for r in real.received[before_real:] if r.topic in ("cmd/intent", "cmd/home")] == []
        assert [r for r in real.received[before_real:] if r.topic == "control/request"
                and r.msg.action == pb.ControlRequest.ACTION_TAKE] == []
        assert kinds_from(sim_adapter, win) == [] and len(sim_adapter.received) >= before_sim
        assert not win.controller.holds_control and not win.controller.wants_control
        assert win.controller.suspended and not stub.running           # still starting: all of the above was in it
        gate.set()

        qtbot.waitUntil(lambda: win.bus.generation == 1 and "sim-host" in b.attached.text(), timeout=10000)
        qtbot.waitUntil(lambda: not win.switch_notice.isVisible(), timeout=2000)
        assert kinds_from(sim_adapter, win) == []                     # still nothing until the operator takes
        win.take_control()                                            # allowed again
        qtbot.waitUntil(lambda: sim_adapter.holder_id == win.controller.id, timeout=3000)
    finally:
        win.shutdown()
        win.deleteLater()


def test_failed_start_leaves_the_console_released_on_the_old_robot_and_says_so(
        qtbot, real_robot_wire, tmp_path, monkeypatch):
    wire = real_robot_wire
    stub = StubSimulator("tcp/127.0.0.1:1", delay_s=0.3, error="boom")
    win = make_console(qtbot, wire, tmp_path, monkeypatch, stub)
    try:
        win.take_control()
        qtbot.waitUntil(lambda: win.controller.holds_control, timeout=3000)
        qtbot.mouseClick(box(win).sim_btn, Qt.MouseButton.LeftButton)
        qtbot.waitUntil(lambda: win.switch_failed_notice.isVisible(), timeout=4000)
        assert "released" in win.switch_failed_notice.label.text() and not win.switch_notice.isVisible()
        assert wire.adapter.holder_id == "" and win.bus.generation == 0
        win.take_control()                                            # allowed again, on the old robot
        qtbot.waitUntil(lambda: wire.adapter.holder_id == win.controller.id, timeout=3000)
    finally:
        win.shutdown()
        win.deleteLater()


def test_a_failed_attach_after_a_good_start_says_still_on_the_old_robot(
        qtbot, real_robot_wire, tmp_path, monkeypatch):
    wire = real_robot_wire
    _sim_adapter, sim_endpoint = wire.another_adapter(hostname="sim-host", simulated=True)
    win = make_console(qtbot, wire, tmp_path, monkeypatch, StubSimulator(sim_endpoint))
    try:
        qtbot.waitUntil(lambda: "real-robot" in box(win).attached.text(), timeout=4000)
        win.take_control()
        qtbot.waitUntil(lambda: win.controller.holds_control, timeout=3000)

        def boom(*_a, **_k):
            raise OSError("zenoh said no")

        monkeypatch.setattr(win.bus, "reconnect", boom)
        qtbot.mouseClick(box(win).sim_btn, Qt.MouseButton.LeftButton)
        qtbot.waitUntil(lambda: win.switch_failed_notice.isVisible(), timeout=6000)
        text = win.switch_failed_notice.label.text()
        assert "still on real-robot" in text and "released" in text
        assert not win.switch_notice.isVisible() and not win.controller.suspended
        assert wire.adapter.holder_id == "" and "zenoh said no" in box(win).message.text()
        win.take_control()                                            # the operator may carry on, knowingly
        qtbot.waitUntil(lambda: wire.adapter.holder_id == win.controller.id, timeout=3000)
    finally:
        win.shutdown()
        win.deleteLater()
