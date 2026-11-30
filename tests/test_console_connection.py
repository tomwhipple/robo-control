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


# -- the lab server field: this machine's, for every window ------------------------------------------------
def lab_box(qtbot, cfg, env=None) -> conn.RobotConnectionBox:
    b = conn.RobotConnectionBox("rover", "human-1", "test console", config_base=cfg, env={} if env is None else env)
    qtbot.addWidget(b)
    b.show()
    return b


def saved(cfg) -> dict:
    try:
        return json.loads((cfg / "console.json").read_text())
    except OSError:
        return {}


def test_the_lab_server_field_saves_a_valid_value_for_this_machine(qtbot, tmp_path):
    from PyQt6.QtCore import Qt
    b = lab_box(qtbot, tmp_path)
    assert b.lab_server.text() == "" and b.lab_server_note.text() == (
        "Empty: New Connection looks for the lab server by multicast, History on this window's bus.")
    b.lab_server.setFocus()
    qtbot.keyClicks(b.lab_server, " tcp/192.168.2.5:7449, tcp/100.105.166.4:7449 ")
    assert b.lab_server_note.text() == "Enter saves it." and saved(tmp_path) == {}
    qtbot.keyClick(b.lab_server, Qt.Key.Key_Return)
    assert saved(tmp_path) == {"lab_server": "tcp/192.168.2.5:7449,tcp/100.105.166.4:7449"}
    assert b.lab_server.text() == "tcp/192.168.2.5:7449,tcp/100.105.166.4:7449"
    assert b.lab_server_note.text() == ("Saved for this machine: New Connection and History also look for the lab "
                                        "server at tcp/192.168.2.5:7449, tcp/100.105.166.4:7449.")
    assert not (tmp_path / "rover.json").exists()                  # not the robot's settings
    assert lab_box(qtbot, tmp_path).lab_server.text() == "tcp/192.168.2.5:7449,tcp/100.105.166.4:7449"   # any window

    b.lab_server.setText("lab:7449")                                # not valid: shown, not saved
    assert not b.save_lab_server()
    assert b.lab_server_note.text() == ("Not saved: 'lab:7449' is not tcp/host:port. Give tcp/host:port, "
                                        "comma-separated (tcp/192.168.2.5:7449,tcp/192.168.2.5:7450).")
    assert saved(tmp_path) == {"lab_server": "tcp/192.168.2.5:7449,tcp/100.105.166.4:7449"}
    b.lab_server.setText("")                                        # empty: multicast only, the key removed
    assert b.save_lab_server() and saved(tmp_path) == {}


def test_the_lab_server_field_says_the_environment_wins(qtbot, tmp_path):
    (tmp_path / "console.json").write_text(json.dumps({"lab_server": "tcp/192.168.2.5:7449"}))
    b = lab_box(qtbot, tmp_path, env={"ROBO_LAB_SERVER": "tcp/100.105.166.4:7449"})
    assert b.lab_server.text() == "tcp/192.168.2.5:7449"
    assert b.lab_server_note.text() == ("ROBO_LAB_SERVER (tcp/100.105.166.4:7449) in this window's environment "
                                        "wins over the saved value.")
    b = lab_box(qtbot, tmp_path, env={"ROBO_LAB_SERVER": "nope"})
    assert b.lab_server_note.text().startswith("ROBO_LAB_SERVER is not valid: 'nope' is not tcp/host:port.")


def test_the_setup_tab_saves_it_beside_the_windows_settings(qtbot, wire, tmp_path):
    win = make_console(qtbot, wire, tmp_path)
    try:
        b = box(win)
        b.lab_server.setText("tcp/127.0.0.1:7449")
        assert b.save_lab_server()
        assert saved(tmp_path / "cfg") == {"lab_server": "tcp/127.0.0.1:7449"}
    finally:
        win.shutdown()
        win.deleteLater()
