"""The console's safety rules, asserted on what the (fake) adapter receives on the bus."""
import os
import time

import pytest
from PyQt6.QtCore import QEvent, QPoint, QRect, Qt
from PyQt6.QtGui import QKeyEvent
from PyQt6.QtWidgets import QApplication, QPushButton, QWidget

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.console import theme
from robo.console.settings import Settings
from robo.console.tabs.setup import ROW_H
from robo.console.usb_scan import UsbScanner
from robo.console.widgets import Pill
from robo.console.window import ConsoleWindow
from robo.controller import Controller
from robo.testing.fake_pad import FakePad, FakePadBackend
from robo.testing.wire import Wire

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(60)
K = Qt.Key


@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


@pytest.fixture
def console(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    pads = FakePadBackend()
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=pads,
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.pads = pads
    win.show()
    win.activateWindow()
    qtbot.waitUntil(win.isActiveWindow, timeout=3000)
    qtbot.waitUntil(lambda: win.controller.control_state is not None and win._state is not None, timeout=8000)
    yield win
    win.shutdown()
    win.close()                # hidden before it is deleted: no paint of its pad view meets the teardown
    win.deleteLater()


def mine(wire, win):
    return [m for m in wire.adapter.messages("cmd/intent") if m.controller_id == win.controller.id]


def stops(wire, win):
    return [m for m in wire.adapter.messages("cmd/stop") if m.sender_id == win.controller.id]


def take(qtbot, win):
    win.take_control()
    qtbot.waitUntil(lambda: win.controller.holds_control, timeout=3000)
    qtbot.wait(120)


def next_intent_after(qtbot, wire, win, seq):
    """The first Intent the adapter received from this console with header.seq > seq."""
    found = []

    def got():
        found[:] = [m for m in mine(wire, win) if m.header.seq > seq]
        return bool(found)

    qtbot.waitUntil(got, timeout=2000)
    return min(found, key=lambda m: m.header.seq)


def last_seq(win):
    return win.controller.last_intent.header.seq if win.controller.last_intent else 0


def test_no_intent_unless_holding_control(qtbot, wire, console):
    qtbot.keyPress(console, K.Key_W)
    qtbot.wait(600)
    qtbot.keyRelease(console, K.Key_W)
    assert mine(wire, console) == []
    assert console.controller.intents_sent == 0


def test_motion_key_held_drives_at_20hz_and_release_zeroes_next_tick(qtbot, wire, console):
    take(qtbot, console)
    qtbot.keyPress(console, K.Key_W)
    qtbot.wait(1000)
    moving = [m for m in mine(wire, console) if m.channels["linear"] > 0]
    assert len(moving) >= 15, len(moving)
    times = [m.header.source_time_ns / 1e9 for m in moving]
    gaps = sorted(b - a for a, b in zip(times, times[1:]))
    assert 0.035 < gaps[len(gaps) // 2] < 0.065, gaps     # median period ~50 ms
    assert moving[-1].channels["linear"] == pytest.approx(0.6)   # max-speed scale
    assert any(r.channels["linear"] > 0 for r in wire.adapter.relayed)
    seq = last_seq(console)
    qtbot.keyRelease(console, K.Key_W)
    nxt = next_intent_after(qtbot, wire, console, seq)
    assert nxt.channels["linear"] == 0 and nxt.channels["angular"] == 0


def test_autorepeat_does_not_release(qtbot, wire, console):
    take(qtbot, console)
    qtbot.keyPress(console, K.Key_D)
    for _ in range(5):   # auto-repeat arrives as release/press pairs flagged autoRepeat on some platforms
        for t in (QEvent.Type.KeyRelease, QEvent.Type.KeyPress):
            QApplication.sendEvent(console, QKeyEvent(t, K.Key_D, Qt.KeyboardModifier.NoModifier, "d", True))
        qtbot.wait(60)
    assert all(m.channels["angular"] < 0 for m in mine(wire, console)[-4:])
    qtbot.keyRelease(console, K.Key_D)


@pytest.mark.parametrize("how", ["other_window", "deactivate_event", "minimise"])
def test_focus_loss_zeroes_motion_next_tick(qtbot, wire, console, how):
    take(qtbot, console)
    qtbot.keyPress(console, K.Key_A)
    qtbot.waitUntil(lambda: any(m.channels["angular"] > 0 for m in mine(wire, console)), timeout=2000)
    seq = last_seq(console)
    if how == "other_window":
        other = QWidget()
        qtbot.addWidget(other)
        other.show()
        other.activateWindow()
    elif how == "deactivate_event":
        QApplication.sendEvent(console, QEvent(QEvent.Type.WindowDeactivate))
    else:
        console.showMinimized()
    nxt = next_intent_after(qtbot, wire, console, seq)
    assert nxt.channels["angular"] == 0
    if how != "deactivate_event":
        qtbot.wait(200)
        assert all(m.channels["angular"] == 0 for m in mine(wire, console) if m.header.seq > nxt.header.seq)


def test_intents_keep_arriving_while_the_window_is_minimised_and_restored(qtbot, wire, console):
    """On the wire: no gap a robot's command timeout would notice (the rover's is 300 ms) while the window
    changes state. Run offscreen this cannot show the macOS Dock animation's stall; `make tick-probe` does."""
    take(qtbot, console)
    qtbot.waitUntil(lambda: len(mine(wire, console)) > 5, timeout=3000)
    t0 = time.monotonic()
    for change in (console.showMinimized, console.showNormal, console.showMinimized, console.showNormal):
        change()
        qtbot.wait(400)
    times = [r.t for r in list(wire.adapter.received)
             if r.topic == "cmd/intent" and r.msg.controller_id == console.controller.id and r.t >= t0]
    assert len(times) > 20
    assert max(b - a for a, b in zip(times, times[1:])) < 0.25


@pytest.mark.parametrize("size", [(1, 1), (1440, 900)], ids=["minimum", "default"])
def test_the_keyboard_table_and_its_caption_do_not_overlap(qtbot, console, size):
    """In a short window the table gives way and scrolls; its caption is never drawn over its rows."""
    console.resize(*size)           # (1, 1): as small as the window lets itself be made
    console.tabs.setCurrentWidget(console.setup_tab)
    qtbot.wait(150)
    tab = console.setup_tab
    if size == (1, 1):
        assert (console.width(), console.height()) == (console.minimumWidth(), console.minimumHeight())
        need = console.minimumSizeHint()
        assert console.minimumWidth() >= need.width() and console.minimumHeight() >= need.height(), \
            "the window cannot be made smaller than its tabs need"
    table, caption = tab.keys_table, tab.keys_caption

    def rect(w):
        return QRect(w.mapTo(tab, QPoint(0, 0)), w.size())

    assert not rect(table).intersects(rect(caption))
    assert rect(caption).bottom() <= tab.height() and rect(table).top() >= 0
    assert caption.visibleRegion().boundingRect().height() == caption.height(), "the caption is whole"
    box = tab.connection
    assert box.height() >= box.heightForWidth(box.width()), "the connection box is not squeezed instead"
    assert rect(box).bottom() < rect(table).top()
    lines = [w for w in box.findChildren(QWidget) if w.isVisible() and not w.findChildren(QWidget)]
    for i, a in enumerate(lines):          # no line of the box drawn over another
        for b in lines[i + 1:]:
            assert not rect(a).intersects(rect(b)), (a.metaObject().className(), b.metaObject().className())
    rows = table.rowCount()
    all_visible = table.height() >= ROW_H * rows
    assert all_visible or table.verticalScrollBar().maximum() > 0, "every row is on screen or can be scrolled to"
    if size[1] >= 900:
        assert all_visible


def test_the_console_measures_its_own_tick(qtbot, request, tmp_path, monkeypatch):
    log = tmp_path / "tick.csv"
    monkeypatch.setenv("ROBO_TICK_LOG", str(log))
    console = request.getfixturevalue("console")
    qtbot.waitUntil(lambda: len(log.read_text().splitlines()) >= 3, timeout=5000)
    head, first = log.read_text().splitlines()[:2]
    assert head.startswith("utc,window,holding,pad,ticks,mean_ms,worst_ms")
    f = first.split(",")
    assert f[1] in ("active", "background") and f[2] == "0" and 10 <= int(f[4]) <= 25
    assert 40 <= float(f[5]) <= 70, "about 20 Hz"
    t = console.state_tab
    assert 40 <= float(t.sensors.item(t.extra_rows["console tick"], 1).text()) <= 70
    assert float(t.sensors.item(t.extra_rows["console tick, worst"], 1).text()) >= 40


def bound_pad(qtbot, console) -> FakePad:
    pad = console.pads.plug(FakePad("p1", "Test Pad"))
    assert console.binding.bind(console.binding.pads()[0]) is None
    qtbot.wait(100)
    return pad


def test_pad_sticks_drive_directly_and_release_zeroes(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    pad.move("lefty", -1.0)            # full forward, no button held
    pad.move("rightx", -0.5)           # left turn
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)
    m = mine(wire, console)[-1]
    assert m.channels["linear"] == pytest.approx(0.6)                    # scaled by max speed
    assert m.channels["angular"] == pytest.approx((0.5 - 0.12) / 0.88 * 0.6, abs=1e-3)   # deadzone, scale
    assert console.pad_engaged
    seq = last_seq(console)
    pad.move("lefty", 0.0)
    pad.move("rightx", 0.0)
    nxt = next_intent_after(qtbot, wire, console, seq)
    assert nxt.channels["linear"] == 0 and nxt.channels["angular"] == 0
    assert not console.pad_engaged


def test_pad_stick_inside_deadzone_is_neither_motion_nor_engaged(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    pad.move("lefty", -0.05)           # a resting stick that reads off centre
    pad.move("rightx", 0.1)
    qtbot.wait(400)
    assert all_zero(mine(wire, console)) and len(mine(wire, console)) > 3
    assert not console.pad_engaged
    pad.move("lefty", -0.20)           # just outside: ramps from zero, no jump
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)
    assert mine(wire, console)[-1].channels["linear"] == pytest.approx((0.20 - 0.12) / 0.88 * 0.6, abs=1e-3)


def test_pad_stick_deflected_at_take_waits_for_neutral_once(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    pad.move("lefty", -1.0)
    take(qtbot, console)
    n = last_seq(console)
    qtbot.wait(400)
    assert all_zero([m for m in mine(wire, console) if m.header.seq > n]) and last_seq(console) > n + 5
    pad.move("lefty", 0.0)
    qtbot.wait(150)
    pad.move("lefty", -1.0)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)


def test_pad_stick_deflected_at_retake_after_stop_waits_for_neutral_once(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    pad.move("lefty", -1.0)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)
    qtbot.keyClick(console, K.Key_Space)
    qtbot.waitUntil(lambda: console.controller.stopped, timeout=2000)
    qtbot.waitUntil(lambda: len(stops(wire, console)) == 3, timeout=2000)   # the Stop repeats have arrived
    qtbot.keyClick(console, K.Key_T)
    qtbot.waitUntil(lambda: not console.controller.stopped, timeout=2000)
    n = last_seq(console)
    qtbot.wait(400)
    assert all_zero([m for m in mine(wire, console) if m.header.seq > n])
    pad.move("lefty", 0.0)
    qtbot.wait(150)
    pad.move("lefty", -1.0)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)


def test_pad_home_needs_no_other_button_and_rearms_motion(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    pan_to_50(qtbot, wire, console)
    pad.move("lefty", -1.0)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)
    pad.press("y")                     # the one press, nothing else held but the stick
    qtbot.waitUntil(lambda: len(homes(wire, console)) == 1, timeout=2000)
    n = last_seq(console)
    qtbot.wait(400)
    assert all_zero([m for m in mine(wire, console) if m.header.seq > n])
    assert len(homes(wire, console)) == 1
    pad.release("y")
    pad.move("lefty", 0.0)
    qtbot.wait(150)
    pad.move("lefty", -1.0)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)


def test_old_settings_with_a_dead_man_key_still_drive_without_a_button(qtbot, wire, tmp_path, monkeypatch):
    cfg = tmp_path / "cfg"
    cfg.mkdir()
    (cfg / "rover.json").write_text('{"mapping": {"deadman": "rightshoulder", "deadzone": 0.2}}')
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(cfg))
    pads = FakePadBackend()
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=pads,
                        settings=Settings("rover", cfg), usb_scanner=UsbScanner(enabled=False))
    try:
        assert not hasattr(win.mapping, "deadman") and win.mapping.deadzone == 0.2
        win.show()
        win.activateWindow()
        qtbot.waitUntil(lambda: win.controller.control_state is not None and win._state is not None, timeout=8000)
        win.pads = pads
        pad = bound_pad(qtbot, win)
        take(qtbot, win)
        pad.move("lefty", -1.0)
        qtbot.waitUntil(lambda: mine(wire, win)[-1].channels["linear"] > 0, timeout=2000)
        win.setup_tab.mapping_changed.emit()
        assert "deadman" not in win.settings.get("mapping")
    finally:
        win.shutdown()
        win.close()
        win.deleteLater()


def test_pad_pan_is_the_pan_buttons_only(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    qtbot.waitUntil(lambda: len(mine(wire, console)) > 0, timeout=2000)
    start = next(a.applied for a in console.controller.state.actuators if a.name == "pan")
    for axis in ("rightx", "righty", "leftx", "lefty"):
        pad.move(axis, -1.0)
    qtbot.wait(400)
    assert all("pan" not in m.channels for m in mine(wire, console)), "no stick moves the pan"
    pad.press("dpleft")
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["pan"] > start + 5, timeout=2000)
    pad.release("dpleft")
    seq = last_seq(console)
    held = next_intent_after(qtbot, wire, console, seq).channels["pan"]
    qtbot.wait(200)
    assert mine(wire, console)[-1].channels["pan"] == held, "the pan holds between presses"
    pad.press("dpright")
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["pan"] < held - 5, timeout=2000)


def test_pan_inputs_before_taking_control_are_not_sent(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    pad.press("dpleft")
    qtbot.wait(600)                    # 90 deg/s: this would be some 50 degrees
    for _ in range(6):
        console.mixer.nudge_aim(1)     # Q, 5 degrees a press
    pad.release("dpleft")
    qtbot.wait(100)
    take(qtbot, console)
    qtbot.waitUntil(lambda: len(mine(wire, console)) > 3, timeout=2000)
    assert all("pan" not in m.channels for m in mine(wire, console)), "no pan setpoint was built up"


def test_pad_unplug_zeroes_and_warns(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    pad.move("lefty", -1.0)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)
    seq = last_seq(console)
    console.pads.unplug("p1")
    nxt = next_intent_after(qtbot, wire, console, seq)
    assert nxt.channels["linear"] == 0
    qtbot.waitUntil(console.pad_notice.isVisible, timeout=1000)
    assert "unplugged" in console.pad_notice.label.text()


def test_pad_stop_button_and_take(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    pad.press("start")
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    pad.press("b")
    qtbot.waitUntil(lambda: len(stops(wire, console)) == 3, timeout=2000)


@pytest.mark.parametrize("how", ["button", "space", "escape"])
def test_stop_sent_three_times_without_holding_control(qtbot, wire, console, how):
    assert not console.controller.holds_control
    if how == "button":
        qtbot.mouseClick(console.bar.stop, Qt.MouseButton.LeftButton)
    else:
        qtbot.keyClick(console, K.Key_Space if how == "space" else K.Key_Escape)
    qtbot.waitUntil(lambda: len(stops(wire, console)) == 3, timeout=2000)
    qtbot.wait(200)
    assert len(stops(wire, console)) == 3
    assert wire.adapter.stopped


def test_after_stop_intents_dropped_until_take(qtbot, wire, console):
    take(qtbot, console)
    qtbot.keyPress(console, K.Key_W)
    qtbot.waitUntil(lambda: any(r.channels["linear"] > 0 for r in wire.adapter.relayed), timeout=2000)
    qtbot.keyClick(console, K.Key_Space)
    qtbot.waitUntil(lambda: console.controller.stopped, timeout=2000)
    qtbot.waitUntil(console.stop_notice.isVisible, timeout=1000)
    assert "STOPPED" in console.stop_notice.label.text()
    n = len(wire.adapter.relayed)
    qtbot.wait(400)
    assert len(wire.adapter.relayed) == n
    assert wire.adapter.firmware[-1] == ("S",) or all(c[0] != "V" for c in wire.adapter.firmware[-3:])
    qtbot.keyClick(console, K.Key_T)                  # W still held: re-take, but not re-armed
    qtbot.waitUntil(lambda: not console.controller.stopped, timeout=2000)
    qtbot.wait(300)
    assert all(r.channels["linear"] == 0 for r in wire.adapter.relayed[n:])
    assert not console.stop_notice.isVisible()
    qtbot.keyRelease(console, K.Key_W)
    qtbot.wait(120)
    qtbot.keyPress(console, K.Key_W)
    qtbot.waitUntil(lambda: any(r.channels["linear"] > 0 for r in wire.adapter.relayed[n:]), timeout=2000)
    qtbot.keyRelease(console, K.Key_W)


def test_human_preemption_stops_this_console(qtbot, wire, console):
    take(qtbot, console)
    other = Controller(wire.bus(), wire.description, label="second console")
    other.take()
    qtbot.waitUntil(lambda: not console.controller.holds_control, timeout=3000)
    qtbot.wait(150)     # an Intent already in flight may land
    n = len(mine(wire, console))
    qtbot.wait(500)
    assert len(mine(wire, console)) == n
    assert wire.adapter.holder_id == other.id
    qtbot.waitUntil(lambda: console.bar.holder.text() == "second console", timeout=2000)
    assert console.preempt_notice.isVisible()


def test_agent_cannot_take_from_console(qtbot, wire, console):
    take(qtbot, console)
    agent = Controller(wire.bus(), wire.description, role=pb.ROLE_AGENT, label="agent")
    agent.take()
    qtbot.waitUntil(lambda: any(e.code == "CONTROL_DENIED" for e in wire.adapter.events), timeout=3000)
    assert wire.adapter.holder_id == console.controller.id
    n = len(mine(wire, console))
    qtbot.wait(300)
    assert len(mine(wire, console)) > n
    assert console.controller.holds_control


def test_close_publishes_stop_then_release(qtbot, wire, console):
    take(qtbot, console)
    cid = console.controller.id
    console.close()
    qtbot.waitUntil(lambda: wire.adapter.holder_id == "", timeout=3000)
    seq = [r.msg for r in wire.adapter.received
           if (r.topic == "cmd/stop" and r.msg.sender_id == cid)
           or (r.topic == "control/request" and r.msg.controller_id == cid)]
    kinds = ["stop" if isinstance(m, pb.Stop) else m.action for m in seq]
    assert kinds == [pb.ControlRequest.ACTION_TAKE, "stop", "stop", "stop", pb.ControlRequest.ACTION_RELEASE]
    assert wire.adapter.stopped


def test_shift_full_scale_and_max_speed_slider(qtbot, wire, console):
    take(qtbot, console)
    qtbot.keyPress(console, K.Key_S, Qt.KeyboardModifier.ShiftModifier)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] == pytest.approx(-1.0), timeout=2000)
    qtbot.keyRelease(console, K.Key_S, Qt.KeyboardModifier.ShiftModifier)
    console.setup_tab.speed.setValue(30)
    qtbot.keyPress(console, K.Key_S)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] == pytest.approx(-0.3), timeout=2000)
    qtbot.keyRelease(console, K.Key_S)
    assert console.settings.get("max_speed") == pytest.approx(0.3)


def test_pan_setpoint_persists_across_ticks(qtbot, wire, console):
    take(qtbot, console)
    qtbot.keyClick(console, K.Key_Q)
    qtbot.keyClick(console, K.Key_Q)
    qtbot.wait(400)
    pans = [m.channels["pan"] for m in mine(wire, console)[-6:]]
    assert pans == [10.0] * 6
    for _ in range(40):
        qtbot.keyClick(console, K.Key_Q)
    qtbot.wait(150)
    assert mine(wire, console)[-1].channels["pan"] == 90.0       # clamped to the description


def test_typing_in_the_note_field_never_drives(qtbot, wire, console):
    notes = []
    wire.adapter_bus.subscribe(busmod.session_key("note"), lambda k, m: notes.append(m))
    take(qtbot, console)
    console.tabs.setCurrentWidget(console.events_tab)
    field = console.events_tab.note
    field.setFocus()
    qtbot.waitUntil(field.hasFocus, timeout=1000)
    qtbot.keyClicks(field, "wasd went well ")
    qtbot.keyPress(field, K.Key_W)
    qtbot.wait(400)
    qtbot.keyRelease(field, K.Key_W)
    assert all(m.channels["linear"] == 0 and m.channels["angular"] == 0 for m in mine(wire, console))
    assert stops(wire, console) == []            # Space typed a space, it did not stop
    assert field.text() == "wasd went well w"
    qtbot.keyClick(field, K.Key_Return)
    qtbot.waitUntil(lambda: any(n.text == "wasd went well w" for n in notes), timeout=2000)
    qtbot.keyClick(field, K.Key_Escape)          # Esc stops even while typing
    qtbot.waitUntil(lambda: len(stops(wire, console)) == 3, timeout=2000)
    qtbot.mouseClick(console.bar.stop, Qt.MouseButton.LeftButton)   # the button works with a focused field
    qtbot.waitUntil(lambda: len(stops(wire, console)) == 6, timeout=2000)


def test_safety_bar_shows_state(qtbot, wire, console):
    qtbot.waitUntil(lambda: console.bar.mode.text() == "IDLE", timeout=2000)
    qtbot.waitUntil(console.bar.sim.isVisible, timeout=3000)   # Info comes every 2 s
    assert console.bar.pack.text() == "11.80 V"
    assert console.bar.rec.text() == "NO LOGGER"
    # The Info said where the firmware's slow zone is: the schematic's legend names it, not a refusal.
    qtbot.waitUntil(lambda: "forward slows inside 80 cm, creeps inside 10 cm"
                    in console.state_tab.schematic.slow_zone_label(), timeout=3000)
    wire.adapter.set_range(15)
    take(qtbot, console)
    qtbot.keyPress(console, K.Key_W)
    qtbot.waitUntil(lambda: console.bar.mode.text() == "MOVING", timeout=2000)
    qtbot.waitUntil(lambda: "SLOWED" in console.bar._flags, timeout=2000)   # capped: a flag in amber, not a mode
    assert console.bar.mode.text() == "MOVING"
    [pill] = [w for w in console.bar.findChildren(Pill) if w.text() == "SLOWED"]
    assert f"background:{theme.WARN}" in pill.styleSheet()
    cap = 60 + 90 * (15 - 10) / 70
    qtbot.waitUntil(lambda: all(abs(a - cap) < 1.0 for a in wire.adapter.applied), timeout=2000)
    qtbot.keyRelease(console, K.Key_W)
    qtbot.waitUntil(lambda: all(a == 0 for a in wire.adapter.applied), timeout=2000)


def test_the_range_overlay_tags_SLOWED_in_amber(qtbot, console):
    """The camera overlay follows the firmware's SLOWED flag (the cap acting), in amber, never a refusal."""

    class View(QWidget):                               # what perception.set_overlay needs of a camera view
        overlay, overlay_colour = "", theme.TEXT

        def set_overlay(self, text, colour):
            self.overlay, self.overlay_colour = text, colour

    view = View()
    console.state_tab.perception.stage.main = view       # no camera in this fixture: a stand-in takes the overlay
    st = pb.State(mode="MOVING")
    st.sensors.add(name="range", value=100, valid=True)
    console.state_tab.show_state(st)
    assert (view.overlay, view.overlay_colour) == ("RANGE  100 cm", theme.TEXT)
    st.sensors[0].value = 15
    console.state_tab.show_state(st)
    assert (view.overlay, view.overlay_colour) == ("RANGE  15 cm", theme.WARN)    # the description's warn_below
    st.flags.append("SLOWED")
    console.state_tab.show_state(st)
    assert (view.overlay, view.overlay_colour) == ("RANGE  15 cm  ·  SLOWED", theme.WARN)


# -- the Setup tab: input is tested there, never sent ------------------------------------------------
def to_setup(qtbot, win):
    win.tabs.setCurrentWidget(win.setup_tab)
    qtbot.wait(120)


def leave_setup(qtbot, win):
    win.tabs.setCurrentWidget(win.state_tab)
    qtbot.wait(120)


def all_zero(msgs):
    return all(m.channels["linear"] == 0 and m.channels["angular"] == 0 for m in msgs)


def test_setup_zeroes_a_held_key_on_the_next_tick_and_rearms_on_leaving(qtbot, wire, console):
    take(qtbot, console)
    qtbot.keyPress(console, K.Key_W)
    qtbot.waitUntil(lambda: any(m.channels["linear"] > 0 for m in mine(wire, console)), timeout=2000)
    seq = last_seq(console)
    console.tabs.setCurrentWidget(console.setup_tab)
    assert next_intent_after(qtbot, wire, console, seq).channels["linear"] == 0
    qtbot.wait(400)
    assert all_zero([m for m in mine(wire, console) if m.header.seq > seq]) and mine(wire, console)[-1].header.seq > seq + 5
    leave_setup(qtbot, console)
    n = last_seq(console)
    qtbot.wait(400)                                         # W is still held: not re-armed
    assert all_zero([m for m in mine(wire, console) if m.header.seq > n])
    qtbot.keyRelease(console, K.Key_W)
    qtbot.wait(120)
    qtbot.keyPress(console, K.Key_W)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)
    qtbot.keyRelease(console, K.Key_W)


def test_setup_pad_stick_sends_only_zero_then_rearms(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    to_setup(qtbot, console)
    seq = last_seq(console)
    pad.move("lefty", -1.0)
    pad.move("rightx", -0.5)
    qtbot.wait(500)
    new = [m for m in mine(wire, console) if m.header.seq > seq]
    assert len(new) >= 5 and all_zero(new)
    assert console.setup_tab.pad_view.snap.axes["lefty"] == -1.0              # still shown in the live view
    leave_setup(qtbot, console)
    n = last_seq(console)
    qtbot.wait(400)
    assert all_zero([m for m in mine(wire, console) if m.header.seq > n])
    pad.move("lefty", 0.0)
    pad.move("rightx", 0.0)
    qtbot.wait(120)
    pad.move("lefty", -1.0)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)


def test_setup_pad_stop_and_take_do_nothing(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    to_setup(qtbot, console)
    pad.press("start")
    qtbot.wait(400)
    assert not console.controller.wants_control
    assert not [r for r in wire.adapter.received
                if r.topic == "control/request" and r.msg.controller_id == console.controller.id]
    pad.press("start", False)
    take(qtbot, console)
    pad.press("b")
    qtbot.wait(500)
    assert stops(wire, console) == []
    assert console.setup_tab.pad_view.snap.buttons["b"]
    leave_setup(qtbot, console)
    pad.press("b", False)
    qtbot.wait(100)
    pad.press("b")                                          # outside Setup the same button stops
    qtbot.waitUntil(lambda: len(stops(wire, console)) == 3, timeout=2000)


def test_setup_stop_still_reachable_and_take_release_keys_do_nothing(qtbot, wire, console):
    to_setup(qtbot, console)
    qtbot.keyClick(console, K.Key_T)
    qtbot.wait(200)
    assert not console.controller.wants_control
    qtbot.keyClick(console, K.Key_Space)
    qtbot.waitUntil(lambda: len(stops(wire, console)) == 3, timeout=2000)
    qtbot.keyClick(console, K.Key_Escape)
    qtbot.waitUntil(lambda: len(stops(wire, console)) == 6, timeout=2000)
    qtbot.mouseClick(console.bar.stop, Qt.MouseButton.LeftButton)
    qtbot.waitUntil(lambda: len(stops(wire, console)) == 9, timeout=2000)
    qtbot.mouseClick(console.bar.take, Qt.MouseButton.LeftButton)       # the bar's buttons still work
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    qtbot.keyClick(console, K.Key_R)
    qtbot.wait(200)
    assert console.controller.holds_control


def test_setup_pan_does_not_change(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    qtbot.keyClick(console, K.Key_Q)
    qtbot.wait(150)
    pan = mine(wire, console)[-1].channels["pan"]
    to_setup(qtbot, console)
    seq = last_seq(console)
    for _ in range(5):
        qtbot.keyClick(console, K.Key_Q)
        qtbot.keyClick(console, K.Key_E)
        qtbot.keyClick(console, K.Key_E)
    pad.press("dpleft")
    qtbot.wait(500)
    pad.press("dpleft", False)
    new = [m for m in mine(wire, console) if m.header.seq > seq]
    assert new and all(m.channels["pan"] == pan for m in new)


# -- HOME: a motion command, beside STOP -------------------------------------------------------------
def homes(wire, win):
    return [m for m in wire.adapter.messages("cmd/home") if m.controller_id == win.controller.id]


def event_codes(win):
    m = win.events_tab.model
    return [m.item(r, 3).text() for r in range(m.rowCount())]


def test_firmware_restart_is_a_visible_notice(qtbot, wire, console):
    """The adapter's FIRMWARE_RESTART (the rover's roverd says the controller restarted, and why) is a strip
    over the tabs and an error row in the Events tab, with the cause; a dismiss clears the strip."""
    assert not console.restart_notice.isVisible()
    text = "the controller restarted (cause: external reset), restart 3 since roverd started"
    wire.adapter._event(pb.SEVERITY_WARNING, "FIRMWARE_RESTART", text)
    qtbot.waitUntil(console.restart_notice.isVisible, timeout=3000)
    shown = console.restart_notice.label.text()
    assert "controller restarted" in shown and "external reset" in shown and "restart 3" in shown
    m = console.events_tab.model
    rows = [r for r in range(m.rowCount()) if m.item(r, 3).text() == "FIRMWARE_RESTART"]
    assert len(rows) == 1
    assert m.item(rows[0], 1).text() == "error" and m.item(rows[0], 4).text() == text
    # Other events are no notice.
    wire.adapter._event(pb.SEVERITY_WARNING, "NO_LINK", "no telemetry for 500 ms")
    qtbot.waitUntil(lambda: "NO_LINK" in event_codes(console), timeout=3000)
    assert console.restart_notice.label.text() == shown
    # A second restart replaces the text, and the strip goes away with its Dismiss button.
    wire.adapter._event(pb.SEVERITY_WARNING, "FIRMWARE_RESTART", text.replace("restart 3", "restart 4"))
    qtbot.waitUntil(lambda: "restart 4" in console.restart_notice.label.text(), timeout=3000)
    dismiss = [b for b in console.restart_notice.findChildren(QPushButton) if b.text() == "Dismiss"][0]
    qtbot.mouseClick(dismiss, Qt.MouseButton.LeftButton)
    assert not console.restart_notice.isVisible()


def pan_to_50(qtbot, wire, win):
    for _ in range(10):
        qtbot.keyClick(win, K.Key_Q)                 # 5 degrees a press, from 0
    qtbot.waitUntil(lambda: mine(wire, win)[-1].channels["pan"] == 50, timeout=2000)
    qtbot.waitUntil(lambda: not win.controller.at_home, timeout=2000)


def test_home_button_disabled_without_control(qtbot, wire, console):
    qtbot.waitUntil(lambda: console.controller.at_home, timeout=2000)
    qtbot.wait(150)
    assert not console.bar.home.isEnabled()
    assert "take control" in console.bar.home.toolTip().lower()
    assert console.bar.at_home.isVisibleTo(console.bar)    # the fake starts stopped with the pan centred
    qtbot.mouseClick(console.bar.home, Qt.MouseButton.LeftButton)
    qtbot.keyClick(console, K.Key_H)
    qtbot.wait(300)
    assert homes(wire, console) == [] and console.controller.homes_sent == 0


def test_home_button_returns_pan_and_rearms_motion(qtbot, wire, console):
    take(qtbot, console)
    qtbot.waitUntil(console.bar.home.isEnabled, timeout=1000)
    pan_to_50(qtbot, wire, console)
    qtbot.waitUntil(lambda: not console.bar.at_home.isVisibleTo(console.bar), timeout=1000)
    qtbot.keyPress(console, K.Key_W)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)
    seq = last_seq(console)
    qtbot.mouseClick(console.bar.home, Qt.MouseButton.LeftButton)
    qtbot.waitUntil(lambda: len(homes(wire, console)) == 1, timeout=2000)
    after = next_intent_after(qtbot, wire, console, seq)
    assert after.channels["pan"] == 0 and after.channels["linear"] == 0
    qtbot.wait(400)                                       # W still held: not re-armed
    later = [m for m in mine(wire, console) if m.header.seq > seq]
    assert all(m.channels["pan"] == 0 and m.channels["linear"] == 0 for m in later)
    assert len(homes(wire, console)) == 1
    qtbot.waitUntil(lambda: console.bar.at_home.isVisibleTo(console.bar), timeout=3000)
    qtbot.waitUntil(lambda: {"HOME", "HOMED"} <= set(event_codes(console)), timeout=2000)
    assert wire.adapter.pan_applied == pytest.approx(0, abs=0.5)
    qtbot.keyRelease(console, K.Key_W)
    qtbot.wait(120)
    qtbot.keyPress(console, K.Key_W)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)
    qtbot.keyRelease(console, K.Key_W)


def test_h_key_homes_but_not_while_typing_or_in_setup(qtbot, wire, console):
    take(qtbot, console)
    pan_to_50(qtbot, wire, console)
    console.tabs.setCurrentWidget(console.events_tab)
    field = console.events_tab.note
    field.setFocus()
    qtbot.waitUntil(field.hasFocus, timeout=1000)
    qtbot.keyClick(field, K.Key_H)
    assert field.text() == "h"
    to_setup(qtbot, console)
    qtbot.keyClick(console, K.Key_H)
    qtbot.wait(300)
    assert homes(wire, console) == []
    assert mine(wire, console)[-1].channels["pan"] == 50
    leave_setup(qtbot, console)
    qtbot.keyClick(console, K.Key_H)
    qtbot.waitUntil(lambda: len(homes(wire, console)) == 1, timeout=2000)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["pan"] == 0, timeout=2000)


def test_home_button_works_in_setup(qtbot, wire, console):
    take(qtbot, console)
    to_setup(qtbot, console)
    qtbot.mouseClick(console.bar.home, Qt.MouseButton.LeftButton)        # like TAKE / RELEASE
    qtbot.waitUntil(lambda: len(homes(wire, console)) == 1, timeout=2000)


def test_pad_home_button_and_ignored_in_setup(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    assert console.mapping.home == "y"
    assert console.setup_tab.pad_view.role_names.get("y") == "home"
    take(qtbot, console)
    pan_to_50(qtbot, wire, console)
    to_setup(qtbot, console)
    pad.press("y")
    qtbot.wait(300)
    assert homes(wire, console) == []
    assert console.setup_tab.pad_view.snap.buttons["y"]                 # still lit in the live view
    pad.release("y")
    leave_setup(qtbot, console)
    pad.press("y")
    qtbot.waitUntil(lambda: len(homes(wire, console)) == 1, timeout=2000)
    qtbot.wait(300)                                                     # held: one edge, one Home
    pad.release("y")
    assert len(homes(wire, console)) == 1
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["pan"] == 0, timeout=2000)


def test_home_after_stop_publishes_nothing(qtbot, wire, console):
    take(qtbot, console)
    qtbot.keyClick(console, K.Key_Space)
    qtbot.waitUntil(lambda: console.controller.stopped, timeout=2000)
    qtbot.waitUntil(lambda: not console.bar.home.isEnabled(), timeout=1000)
    assert "stop" in console.bar.home.toolTip().lower()
    qtbot.keyClick(console, K.Key_H)
    qtbot.mouseClick(console.bar.home, Qt.MouseButton.LeftButton)
    qtbot.wait(300)
    assert homes(wire, console) == []
    qtbot.keyClick(console, K.Key_T)
    qtbot.waitUntil(console.bar.home.isEnabled, timeout=2000)


def test_another_controllers_home_is_denied(qtbot, wire, console):
    take(qtbot, console)
    pan_to_50(qtbot, wire, console)
    other = Controller(wire.bus(), wire.description, role=pb.ROLE_AGENT, label="agent")
    other.bus.publish(busmod.robot_key("rover", "cmd/home"), pb.Home(controller_id=other.id))
    qtbot.waitUntil(lambda: "HOME_DENIED" in event_codes(console), timeout=3000)
    assert "HOME" not in event_codes(console)
    assert wire.adapter.pan_cmd == 50 and console.controller.holds_control
