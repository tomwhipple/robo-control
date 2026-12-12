"""The game controller's take button toggles control (robo-control#171): press while this window does not hold control
takes it, press while it does releases it (motion zeroed, as R does), a held button or a bounce acts once, and nothing
happens while the pad is inhibited. Asserted on what the fake adapter receives, as the safety rules are (AGENTS.md)."""
import os

import pytest
from PyQt6.QtWidgets import QLabel

import robo_v1_pb2 as pb
from robo.console import gamepad
from robo.console.window import PAD_TOGGLE_DEBOUNCE_S
from tests.test_console import (K, all_zero, bound_pad, console, last_seq, mine, stops, take,  # noqa: F401  (fixtures)
                                wire)

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(60)

TAKE = pb.ControlRequest.ACTION_TAKE
RELEASE = pb.ControlRequest.ACTION_RELEASE


def requests(wire, win, action):
    return [r for r in wire.adapter.received
            if r.topic == "control/request" and r.msg.controller_id == win.controller.id and r.msg.action == action]


def press_and_let_go(qtbot, pad, button="start"):
    pad.press(button)
    qtbot.wait(150)
    pad.press(button, False)
    qtbot.wait(150)


def test_the_take_button_keeps_its_key_and_the_label_says_both(qtbot, console):
    assert gamepad.PadMapping().take == "start"
    assert gamepad.PadMapping.from_dict({"take": "back"}).take == "back"          # a saved mapping keeps working
    form_texts = [w.text() for w in console.setup_tab.findChildren(QLabel)]
    assert "Take / release control" in form_texts
    assert "Take control" not in form_texts
    assert console.setup_tab.pad_view.role_names[console.setup_tab.mapping.take] == "take / release control"
    assert "release control" in console.setup_tab.combos["take"].toolTip()


def test_the_pad_cell_names_the_button(qtbot, wire, console):
    bound_pad(qtbot, console)
    qtbot.waitUntil(lambda: "take control" in console.bar.pad_cell.toolTip(), timeout=2000)
    tip = console.bar.pad_cell.toolTip()
    assert "start" in tip and "release" in tip


def test_a_press_while_not_holding_takes_and_a_press_while_holding_releases(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    assert not console.controller.holds_control
    press_and_let_go(qtbot, pad)
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    assert len(requests(wire, console, TAKE)) == 1 and requests(wire, console, RELEASE) == []
    qtbot.wait(int(PAD_TOGGLE_DEBOUNCE_S * 1000) + 100)
    press_and_let_go(qtbot, pad)
    qtbot.waitUntil(lambda: not console.controller.holds_control, timeout=3000)
    qtbot.waitUntil(lambda: wire.adapter.holder_id == "", timeout=3000)
    assert len(requests(wire, console, TAKE)) == 1 and len(requests(wire, console, RELEASE)) == 1
    qtbot.wait(int(PAD_TOGGLE_DEBOUNCE_S * 1000) + 100)
    press_and_let_go(qtbot, pad)                                                    # and again: take
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    assert len(requests(wire, console, TAKE)) == 2


def test_a_held_button_acts_once(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    pad.press("start")
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    qtbot.wait(900)                                                                 # held: no second edge, however long
    assert console.controller.holds_control
    assert len(requests(wire, console, TAKE)) == 1 and requests(wire, console, RELEASE) == []
    pad.press("start", False)


def test_a_bounce_within_the_debounce_time_is_ignored(qtbot, wire, console):
    """The method, with times given: a press 0.1 s after the one that acted does nothing; 0.31 s after, it acts."""
    t = 1000.0
    assert console.pad_toggle_control(t) is True
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    assert console.pad_toggle_control(t + 0.1) is False
    assert console.pad_toggle_control(t + PAD_TOGGLE_DEBOUNCE_S - 0.01) is False
    qtbot.wait(150)
    assert console.controller.holds_control and requests(wire, console, RELEASE) == []
    assert console.pad_toggle_control(t + PAD_TOGGLE_DEBOUNCE_S + 0.01) is True      # a later press releases
    qtbot.waitUntil(lambda: len(requests(wire, console, RELEASE)) == 1, timeout=3000)
    assert not console.controller.holds_control and len(requests(wire, console, TAKE)) == 1
    assert console.pad_toggle_control(t + 0.45) is False                              # (an ignored press does not extend the wait)
    assert console.pad_toggle_control(t + 0.7) is True


def test_a_fast_double_press_on_the_pad_takes_once_and_does_not_release(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    pad.press("start")
    qtbot.waitUntil(lambda: len(requests(wire, console, TAKE)) == 1, timeout=3000)
    pad.press("start", False)
    qtbot.wait(80)
    pad.press("start")                                                              # about 0.1 to 0.2 s after the first
    qtbot.wait(100)
    pad.press("start", False)
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    assert requests(wire, console, RELEASE) == [] and len(requests(wire, console, TAKE)) == 1


def test_a_press_with_a_stick_out_releases_and_leaves_the_robot_stopped(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    pad.move("lefty", -1.0)
    qtbot.waitUntil(lambda: mine(wire, console)[-1].channels["linear"] > 0, timeout=2000)
    pad.press("start")                                                              # the stick is still out
    qtbot.waitUntil(lambda: not console.controller.holds_control, timeout=3000)
    qtbot.waitUntil(lambda: wire.adapter.holder_id == "", timeout=3000)
    assert len(requests(wire, console, RELEASE)) == 1
    n = len(mine(wire, console))
    qtbot.wait(500)
    assert all_zero(mine(wire, console)[n:]), "no motion goes out once control is released"
    assert wire.adapter.holder_id == ""
    pad.press("start", False)
    # taking again with the stick still out waits for neutral once, as every take does
    qtbot.wait(int(PAD_TOGGLE_DEBOUNCE_S * 1000) + 100)
    pad.press("start")
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    seq = last_seq(console)
    qtbot.wait(400)
    assert all_zero([m for m in mine(wire, console) if m.header.seq > seq])
    pad.press("start", False)


def test_a_press_in_setup_does_nothing_even_while_holding(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    console.tabs.setCurrentWidget(console.setup_tab)
    qtbot.waitUntil(lambda: console.input_inhibited, timeout=1000)
    before = (len(requests(wire, console, TAKE)), len(requests(wire, console, RELEASE)))
    press_and_let_go(qtbot, pad)
    qtbot.wait(400)
    assert console.controller.holds_control
    assert (len(requests(wire, console, TAKE)), len(requests(wire, console, RELEASE))) == before
    console.tabs.setCurrentIndex(0)


def test_after_a_latched_stop_the_press_takes_again_instead_of_releasing(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    qtbot.keyClick(console, K.Key_Space)
    qtbot.waitUntil(lambda: console.controller.stopped, timeout=2000)
    qtbot.waitUntil(lambda: len(stops(wire, console)) == 3, timeout=2000)
    pad.press("start")
    qtbot.waitUntil(lambda: not console.controller.stopped, timeout=3000)
    assert console.controller.holds_control and requests(wire, console, RELEASE) == []
    assert len(requests(wire, console, TAKE)) == 2
    pad.press("start", False)


def test_after_another_controller_took_control_the_press_takes_it_back(qtbot, wire, console):
    from robo.controller import Controller
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    other = Controller(wire.bus(), wire.description, role=pb.ROLE_HUMAN, label="person")
    other.take()
    qtbot.waitUntil(lambda: not console.controller.holds_control, timeout=3000)
    pad.press("start")
    qtbot.waitUntil(lambda: console.controller.holds_control, timeout=3000)
    assert requests(wire, console, RELEASE) == []
    pad.press("start", False)
    other.shutdown("test over")


def test_stop_and_home_on_the_pad_do_not_toggle_control(qtbot, wire, console):
    pad = bound_pad(qtbot, console)
    take(qtbot, console)
    pad.press("b")
    qtbot.waitUntil(lambda: len(stops(wire, console)) == 3, timeout=2000)
    assert console.controller.holds_control and requests(wire, console, RELEASE) == []
    pad.press("b", False)
    pad.press("y")
    qtbot.wait(300)
    assert console.controller.holds_control and requests(wire, console, RELEASE) == []
    assert len(requests(wire, console, TAKE)) == 1
    pad.press("y", False)
