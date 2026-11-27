"""The Setup tab's robot connection: which host the console is attached to, and switching it, asserted on
what the (fake) adapters receive."""
import os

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
