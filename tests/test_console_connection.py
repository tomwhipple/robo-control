"""The Setup tab's robot connection box: what the window is attached to, read-only."""
import json
import os

import pytest

from robo.console import connection as conn
from robo.console.settings import Settings
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_pad import FakePadBackend
from robo.testing.wire import Wire, free_port

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)


def make_console(qtbot, wire, tmp_path):
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    return win


@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch, hostname="robot-a").start()
    yield w
    w.close()


def box(win) -> conn.RobotConnectionBox:
    return win.setup_tab.connection


def test_shows_the_robots_host_and_how_it_was_reached(qtbot, wire, tmp_path):
    win = make_console(qtbot, wire, tmp_path)
    try:
        b = box(win)
        qtbot.waitUntil(lambda: "robot-a" in b.attached.text(), timeout=4000)
        assert b.attached.text().startswith("SIMULATOR · robot-a")           # the fake adapter is simulated
        assert wire.endpoint in b.attached.text()                           # Info.endpoints
        assert b.via.text() == f"direct: {wire.endpoint}"
        labels = [w.text() for w in b.findChildren(type(b.via))]
        assert wire.ns in labels and "rover" in labels and win.controller.id in labels
        assert "test console (human)" in labels
        assert b.new_btn.text() == "New Connection…"
    finally:
        win.shutdown()
        win.deleteLater()


def test_a_real_robot_reads_without_simulator(qtbot, monkeypatch, tmp_path):
    wire = Wire(monkeypatch, hostname="real-robot", simulated=False).start()
    win = make_console(qtbot, wire, tmp_path)
    try:
        qtbot.waitUntil(lambda: box(win).attached.text().startswith("real-robot"), timeout=4000)
    finally:
        win.shutdown()
        win.deleteLater()
        wire.close()


def test_no_robot_at_the_endpoint_says_so_and_the_gui_keeps_ticking(qtbot, wire, tmp_path, monkeypatch):
    dead = f"tcp/127.0.0.1:{free_port()}"
    monkeypatch.setenv("ROBO_ZENOH_CONNECT", dead)
    win = make_console(qtbot, wire, tmp_path)
    try:
        ticks = win.ticks
        assert box(win).attached.text() == "waiting for rover…"
        qtbot.waitUntil(lambda: box(win).via.text() == f"no robot answered at {dead}", timeout=8000)
        assert box(win).attached.text() == "not attached — no data from rover"
        assert win.bar.mode.text() == "NO DATA"
        assert win.ticks - ticks > 40                                       # ~20 Hz throughout
    finally:
        win.shutdown()
        win.deleteLater()


def test_multicast_is_described(qtbot):
    b = conn.RobotConnectionBox("rover", "human-1", "test console")
    qtbot.addWidget(b)
    b.show_attachment(None, None, 10.0, [], True)
    assert b.via.text() == "searching the local network (multicast)"
    b.show_attachment(None, 0.1, 10.0, [], True)
    assert b.via.text() == "found on the local network (multicast)"
    b.show_attachment(None, None, 10.0, [], False)
    assert b.via.text() == "no robot endpoint and multicast off"


def test_a_saved_robot_host_is_ignored_and_dropped(tmp_path):
    (tmp_path / "rover.json").write_text(json.dumps({"robot_host": "rover.local", "max_speed": 0.5}))
    s = Settings("rover", tmp_path)
    assert s.get("robot_host") is None and s.get("max_speed") == 0.5
    s.set("max_speed", 0.4)
    assert json.loads((tmp_path / "rover.json").read_text()) == {"max_speed": 0.4}
