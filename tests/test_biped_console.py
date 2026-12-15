"""The console driving the biped: ARM / DISARM, sideways and crouch from keys and pad, HOME, asserted on what the
biped's adapter (robo/testing/fake_biped.py, bipedd's stand-in) receives; and the rover's keys unchanged."""
import os

import pytest
from PyQt6.QtCore import Qt

from robo.console import theme
from robo.console.settings import Settings
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_biped import DEFAULT_DESCRIPTION as BIPED, FakeBiped
from robo.testing.fake_pad import FakePad, FakePadBackend
from robo.testing.wire import Wire

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(60)
K = Qt.Key


@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch, BIPED, adapter_cls=FakeBiped).start()
    yield w
    w.close()


def open_console(qtbot, wire, tmp_path, robot="biped"):
    pads = FakePadBackend()
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=pads,
                        settings=Settings(robot, tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.pads = pads
    win.show()
    win.activateWindow()
    qtbot.waitUntil(win.isActiveWindow, timeout=3000)
    qtbot.waitUntil(lambda: win.controller.control_state is not None and win._state is not None, timeout=8000)
    return win


@pytest.fixture
def console(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    win = open_console(qtbot, wire, tmp_path)
    yield win
    win.shutdown()
    win.close()
    win.deleteLater()


def mine(wire, win):
    return [m for m in wire.adapter.messages("cmd/intent") if m.controller_id == win.controller.id]


def take(qtbot, win):
    win.take_control()
    qtbot.waitUntil(lambda: win.controller.holds_control, timeout=3000)
    qtbot.waitUntil(lambda: not win.controller.arm_status().waiting, timeout=3000)
    qtbot.wait(120)


def last_seq(win):
    return win.controller.last_intent.header.seq if win.controller.last_intent else 0


def after(qtbot, wire, win, seq):
    """The Intents the adapter received from this console after `seq`, once there is one."""
    qtbot.waitUntil(lambda: any(m.header.seq > seq for m in mine(wire, win)), timeout=2000)
    return [m for m in mine(wire, win) if m.header.seq > seq]


def bound_pad(qtbot, console) -> FakePad:
    pad = console.pads.plug(FakePad("p1", "Test Pad"))
    assert console.binding.bind(console.binding.pads()[0]) is None
    qtbot.wait(100)
    return pad


def test_arm_button_needs_control_and_shows_the_robots_word(qtbot, wire, console):
    bar = console.bar
    assert bar.arm is not None
    qtbot.waitUntil(lambda: bar.arm_state.text() == "BENCHED", timeout=2000)
    assert not bar.arm.isEnabled() and bar.arm.text() == "ARM"
    assert "Take control" in bar.arm.toolTip()
    take(qtbot, console)
    qtbot.waitUntil(bar.arm.isEnabled, timeout=2000)
    assert all(m.channels["arm"] == 0.0 for m in mine(wire, console)), "the take starts from the robot: benched"
    seq = last_seq(console)
    qtbot.mouseClick(bar.arm, Qt.MouseButton.LeftButton)
    assert all(m.channels["arm"] == 1.0 for m in after(qtbot, wire, console, seq))
    qtbot.waitUntil(lambda: wire.adapter.L, timeout=2000)
    qtbot.waitUntil(lambda: bar.arm_state.text() == "ARMED" and bar.arm.text() == "DISARM", timeout=2000)
    assert f"background:{theme.OK}" in bar.arm_state.styleSheet()
    # The arm pill reads the controller's copy of the State, set on the bus thread; the mode pill the window's, which
    # comes over a queued Qt signal. One refresh can fall between the two (robo-control#155: BENCH once, beside
    # another gate): the State that says ARMED says STAND, and the mode pill shows it at the next refresh.
    qtbot.waitUntil(lambda: bar.mode.text() in ("STAND", "LIVE"), timeout=2000)
    seq = last_seq(console)
    qtbot.mouseClick(bar.arm, Qt.MouseButton.LeftButton)
    assert all(m.channels["arm"] == 0.0 for m in after(qtbot, wire, console, seq))
    qtbot.waitUntil(lambda: not wire.adapter.L, timeout=2000)
    qtbot.waitUntil(lambda: bar.arm_state.text() == "BENCHED" and bar.arm.text() == "ARM", timeout=2000)
    assert [e.code for e in wire.adapter.events if e.code in ("ARMED", "BENCHED")] == ["ARMED", "BENCHED"]


def test_at_its_minimum_width_the_bar_shows_every_cell_whole(qtbot, wire, console):
    """The window never goes below what the bar needs with ARM beside HOME and STOP (its flags down to a
    "+n"): at that width every cell is whole, none over another."""
    assert console.minimumWidth() >= console.bar.needed_width() + 20
    console.bar.set_flags(["DISARMED_FALL", "SERVO_ERR", "BATT_WARN"])
    console.resize(console.minimumWidth(), console.minimumHeight())
    qtbot.wait(150)
    bar = console.bar
    edge = bar.strip.mapTo(bar, bar.strip.rect().topRight()).x()
    from robo.console.widgets import Cell
    cells = [c for c in bar.cells.findChildren(Cell) if c.isVisible()]
    rects = [c.geometry() for c in cells]
    assert all(not a.intersects(b) for i, a in enumerate(rects) for b in rects[i + 1:])
    assert all(c.mapTo(bar, c.rect().topRight()).x() <= edge for c in cells), "a cell is cut off"


def test_arm_waits_for_a_state_after_the_take(qtbot, wire, console):
    wire.adapter.state_paused = True
    qtbot.wait(150)
    console.take_control()
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    qtbot.waitUntil(lambda: "Waiting for the robot's State" in console.bar.arm.toolTip(), timeout=2000)
    assert not console.bar.arm.isEnabled()
    qtbot.mouseClick(console.bar.arm, Qt.MouseButton.LeftButton)
    qtbot.wait(200)
    assert mine(wire, console) and all("arm" not in m.channels for m in mine(wire, console))
    wire.adapter.state_paused = False
    qtbot.waitUntil(console.bar.arm.isEnabled, timeout=2000)
    qtbot.waitUntil(lambda: any(m.channels.get("arm") == 0.0 for m in mine(wire, console)), timeout=2000)
    assert not wire.adapter.L


def test_no_key_and_no_pad_control_moves_arm(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    for key in (K.Key_Q, K.Key_E, K.Key_A, K.Key_D, K.Key_W, K.Key_Z, K.Key_C, K.Key_H, K.Key_1, K.Key_M):
        qtbot.keyClick(console, key)
        qtbot.wait(30)
    for b in ("dpleft", "dpright", "dpup", "dpdown", "a", "x", "leftshoulder", "rightshoulder", "back", "guide",
              "leftstick", "rightstick"):
        pad.press(b)
        qtbot.wait(60)
        pad.release(b)
    for axis in ("leftx", "lefty", "rightx", "righty", "lefttrigger", "righttrigger"):
        pad.move(axis, 1.0)
    qtbot.wait(300)
    sent = mine(wire, console)
    assert len(sent) > 10 and all(m.channels["arm"] == 0.0 for m in sent)
    assert not wire.adapter.L and not [e for e in wire.adapter.events if e.code == "ARMED"]


def test_keys_drive_vx_vy_wz_with_the_descriptions_key_scale(qtbot, wire, console):
    take(qtbot, console)
    qtbot.keyPress(console, K.Key_W)
    qtbot.keyPress(console, K.Key_Z)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["vy"] > 0, timeout=2000)
    m = mine(wire, console)[-1]
    assert m.channels["vx"] == pytest.approx(0.6 * 0.6 * 0.7) and m.channels["vy"] == pytest.approx(0.6 * 0.8 * 0.25)
    qtbot.keyRelease(console, K.Key_Z)
    qtbot.keyPress(console, K.Key_C)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["vy"] < 0, timeout=2000)
    seq = last_seq(console)
    qtbot.keyRelease(console, K.Key_C)
    qtbot.keyRelease(console, K.Key_W)
    nxt = min(after(qtbot, wire, console, seq), key=lambda m: m.header.seq)
    assert nxt.channels["vx"] == 0 and nxt.channels["vy"] == 0


def test_a_sideways_key_held_at_the_take_waits_for_neutral(qtbot, wire, console):
    qtbot.keyPress(console, K.Key_Z)
    take(qtbot, console)
    n = last_seq(console)
    qtbot.wait(300)
    assert all(m.channels["vy"] == 0 for m in after(qtbot, wire, console, n))
    qtbot.keyRelease(console, K.Key_Z)
    qtbot.wait(120)
    qtbot.keyPress(console, K.Key_Z)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["vy"] > 0, timeout=2000)
    qtbot.keyRelease(console, K.Key_Z)


def test_pad_sticks_drive_vx_vy_wz_and_the_aim_buttons_crouch(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    pad.move("lefty", -1.0)
    pad.move("leftx", -1.0)            # stick left: sideways left (+)
    pad.move("rightx", 1.0)            # stick right: turn right (-)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["vy"] > 0, timeout=2000)
    m = mine(wire, console)[-1]
    assert (m.channels["vx"], m.channels["vy"], m.channels["wz"]) == pytest.approx((0.6 * 0.7, 0.6 * 0.25, -0.6))
    for axis in ("lefty", "leftx", "rightx"):
        pad.move(axis, 0.0)
    assert (console.mapping.pan_left, console.mapping.pan_right) == ("dpup", "dpdown"), "crouch is up / down"
    pad.press("dpdown")                # crouch down
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels.get("crouch", 1.0) < 0.9, timeout=3000)
    pad.release("dpdown")
    assert all(m.channels["arm"] == 0.0 for m in mine(wire, console))


def test_q_and_e_step_the_crouch(qtbot, wire, console):
    take(qtbot, console)
    for _ in range(3):
        qtbot.keyClick(console, K.Key_E)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels.get("crouch") == pytest.approx(1.0 - 3 * 0.4 / 36),
                    timeout=2000)
    qtbot.keyClick(console, K.Key_Q)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels.get("crouch") == pytest.approx(1.0 - 2 * 0.4 / 36),
                    timeout=2000)


def test_home_sends_arm_zero_and_crouch_home(qtbot, wire, console):
    take(qtbot, console)
    qtbot.mouseClick(console.bar.arm, Qt.MouseButton.LeftButton)
    qtbot.waitUntil(lambda: wire.adapter.L, timeout=2000)
    qtbot.keyClick(console, K.Key_E)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels.get("crouch", 1.0) < 1.0, timeout=2000)
    seq = last_seq(console)
    qtbot.mouseClick(console.bar.home, Qt.MouseButton.LeftButton)
    nxt = after(qtbot, wire, console, seq)
    assert all(m.channels["arm"] == 0.0 and m.channels["crouch"] == 1.0 for m in nxt)
    qtbot.waitUntil(lambda: any(e.code == "HOMED" for e in wire.adapter.events), timeout=4000)
    assert not wire.adapter.L
    qtbot.waitUntil(lambda: console.bar.arm_state.text() == "BENCHED", timeout=2000)
    assert not console.bench_notice.isVisible(), "a HOME is not the robot benching itself"


def test_when_the_robot_benches_itself_the_console_says_why_and_arm_is_a_fresh_edge(qtbot, wire, console):
    take(qtbot, console)
    qtbot.mouseClick(console.bar.arm, Qt.MouseButton.LeftButton)
    qtbot.waitUntil(lambda: console.bar.arm_state.text() == "ARMED", timeout=2000)
    wire.adapter.bench_self("DISARMED_FLAIL", "the flail guard stopped the policy")
    qtbot.waitUntil(console.bench_notice.isVisible, timeout=4000)
    assert "DISARMED_FLAIL" in console.bench_notice.label.text()
    assert console.bar.arm_state.text() == "BENCHED" and console.bar.arm.text() == "ARM"
    seq = last_seq(console)
    assert all(m.channels["arm"] == 0.0 for m in after(qtbot, wire, console, seq)), "the setpoint followed"
    qtbot.mouseClick(console.bar.arm, Qt.MouseButton.LeftButton)
    qtbot.waitUntil(lambda: wire.adapter.L, timeout=2000)
    qtbot.waitUntil(lambda: not console.bench_notice.isVisible(), timeout=2000)


def test_stop_benches_and_arm_is_off_until_control_is_taken_again(qtbot, wire, console):
    take(qtbot, console)
    qtbot.mouseClick(console.bar.arm, Qt.MouseButton.LeftButton)
    qtbot.waitUntil(lambda: wire.adapter.L, timeout=2000)
    qtbot.keyClick(console, K.Key_Space)
    qtbot.waitUntil(lambda: console.controller.stopped and not wire.adapter.L, timeout=2000)
    qtbot.waitUntil(lambda: not console.bar.arm.isEnabled(), timeout=2000)
    assert "stop is latched" in console.bar.arm.toolTip()
    assert not console.bench_notice.isVisible()


def test_the_setup_tab_lists_sideways_and_crouch_and_no_arming_key(qtbot, console):
    keys = dict(console.setup_tab.keys)
    assert keys["Z / C"] == "sideways left / right"
    assert keys["Q / E"].startswith("crouch up / down")
    assert any("ARM / DISARM" in what for what in keys.values())
    assert "strafe" in console.setup_tab.combos


def test_every_key_tables_action_is_whole_at_the_minimum_window(qtbot, console):
    console.resize(console.minimumWidth(), console.minimumHeight())
    console.tabs.setCurrentWidget(console.setup_tab)
    qtbot.wait(150)
    table = console.setup_tab.keys_table
    room = table.columnWidth(1) - 8          # the cell's padding
    fm = table.fontMetrics()
    long = [table.item(r, 1).text() for r in range(table.rowCount())
            if fm.horizontalAdvance(table.item(r, 1).text()) > room]
    assert long == [], f"cut off in a {room} px column"


def test_the_rovers_keys_are_unchanged(qtbot, monkeypatch, tmp_path):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    w = Wire(monkeypatch).start()
    win = open_console(qtbot, w, tmp_path, robot="rover")
    try:
        assert win.bar.arm is None and win.mixer.roles.strafe is None
        keys = dict(win.setup_tab.keys)
        assert "Z / C" not in keys and keys["Q / E"] == "pan left / right, 5° a press"
        assert "strafe" not in win.setup_tab.combos
        assert (win.mapping.pan_left, win.mapping.pan_right) == ("dpleft", "dpright")
        win.take_control()
        qtbot.waitUntil(lambda: win.controller.holds_control, timeout=3000)
        qtbot.keyPress(win, K.Key_Z)
        qtbot.wait(300)
        assert not win.mixer.c.motion_engaged, "Z is no motion key on a robot without sideways"
        qtbot.keyRelease(win, K.Key_Z)
        qtbot.keyPress(win, K.Key_W)
        qtbot.waitUntil(lambda: any(m.controller_id == win.controller.id and m.channels["linear"] == pytest.approx(0.6)
                                    for m in w.adapter.messages("cmd/intent")), timeout=2000)
        qtbot.keyRelease(win, K.Key_W)
    finally:
        win.shutdown()
        win.close()
        win.deleteLater()
        w.close()
