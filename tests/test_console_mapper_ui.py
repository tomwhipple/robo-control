"""The Map tab's mapper controls (Explore, Stop, New map, Save, the status line) against the fake robot's mapper
(robo/testing/slam_fake.py FakeMapper), alone and in the console window."""
from __future__ import annotations

import os

import pytest

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.console.settings import Settings
from robo.console.tabs.map import MapTab
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_pad import FakePadBackend
from robo.testing.slam_fake import FakeMapper
from robo.testing.wire import Wire
from tests.test_schematic import description

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)

FREE = pb.ControlState(holder_id="")


@pytest.fixture
def tab(qtbot):
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08))
    qtbot.addWidget(t)
    t.resize(1180, 640)
    t.show()
    return t


def idle(**kw) -> pb.MapStatus:
    return pb.MapStatus(map_id="m", explore_state=pb.EXPLORE_IDLE, **kw)


def test_buttons_are_off_until_the_mapper_is_heard_and_say_why(tab):
    assert not any(b.isEnabled() for b in (tab.explore_button, tab.stop_button, tab.new_map_button, tab.save_button))
    assert "not online" in tab.explore_button.toolTip() and tab.mapper_status.text() == "mapper: not heard from"
    tab.set_control_context(True, FREE, False)
    assert "not been heard" in tab.explore_button.toolTip()
    tab.show_status(idle())
    assert tab.explore_button.isEnabled() and tab.new_map_button.isEnabled()
    assert not tab.stop_button.isEnabled() and "not exploring" in tab.stop_button.toolTip()
    assert not tab.save_button.isEnabled() and "name" in tab.save_button.toolTip()
    tab.map_name.setText("hall")
    assert tab.save_button.isEnabled()


def test_explore_needs_free_control_and_a_robot_that_is_online(tab):
    tab.show_status(idle())
    tab.set_control_context(True, pb.ControlState(holder_id="me"), True)
    assert not tab.explore_button.isEnabled() and "release it first" in tab.explore_button.toolTip()
    tab.set_control_context(True, pb.ControlState(holder_id="pad", holder_label="the pad"), False)
    assert "the pad holds control" in tab.explore_button.toolTip()
    tab.set_control_context(True, pb.ControlState(stopped=True), False)
    assert "stop is latched" in tab.explore_button.toolTip()
    tab.set_control_context(False, FREE, False)
    assert not tab.explore_button.isEnabled() and "not online" in tab.explore_button.toolTip()
    tab.set_control_context(True, FREE, False)
    assert tab.explore_button.isEnabled()


def test_the_buttons_send_the_commands_with_the_fields_limits(tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.set_control_context(True, FREE, False)
    tab.show_status(idle())
    tab.time_limit.setValue(120)
    tab.speed_cap.setValue(0.1)
    tab.box_edit.setText("-1.5, -1 2 3")
    tab.explore_button.click()
    cmd = sent[-1]
    assert cmd.kind == pb.MAP_COMMAND_EXPLORE and cmd.limits.has_box and cmd.limits.time_limit_s == 120
    assert (cmd.limits.box_min_x_m, cmd.limits.box_min_y_m, cmd.limits.box_max_x_m, cmd.limits.box_max_y_m) == (-1.5, -1, 2, 3)
    assert cmd.limits.speed_cap_mps == pytest.approx(0.1)
    assert not tab.explore_button.isEnabled()                                  # waiting for the answer
    tab.show_status(idle(reply_to=cmd.request_id, reply_kind=pb.MAP_COMMAND_EXPLORE, reply_accepted=False,
                         reply_refusal=pb.REFUSAL_CONTROL_HELD, reply_text="control is held by pad"))
    assert tab.explore_button.isEnabled() and "refused: control is held by pad" == tab.mapper_note.text()
    tab.map_name.setText("kitchen")
    tab.save_button.click()
    assert sent[-1].kind == pb.MAP_COMMAND_SAVE_MAP and sent[-1].name == "kitchen"
    tab.show_status(idle(reply_to=sent[-1].request_id, reply_accepted=True, reply_text="saved"))
    tab.new_map_button.click()
    assert sent[-1].kind == pb.MAP_COMMAND_NEW_MAP


def test_limits_that_cannot_be_used_keep_explore_off(tab):
    tab.set_control_context(True, FREE, False)
    tab.show_status(idle())
    tab.box_edit.setText("1 2 3")
    assert not tab.explore_button.isEnabled() and "four numbers" in tab.explore_button.toolTip()
    tab.box_edit.setText("0 0 0.1 0.1")
    assert not tab.explore_button.isEnabled() and "box" in tab.explore_button.toolTip()
    tab.box_edit.setText("")
    assert tab.explore_button.isEnabled()


def test_the_status_line_follows_the_run(tab):
    tab.set_control_context(True, pb.ControlState(holder_id="x"), False)
    tab.show_status(pb.MapStatus(explore_state=pb.EXPLORE_EXPLORING, activity=pb.ACTIVITY_DRIVING, frontiers_known=True,
                                 frontiers_left=4, explore_time_s=30, limits=pb.ExploreLimits(time_limit_s=600)))
    assert tab.mapper_status.text() == "mapper: exploring, driving to a frontier, 4 frontiers left, 30 s of 600"
    assert tab.stop_button.isEnabled() and not tab.explore_button.isEnabled() and not tab.new_map_button.isEnabled()


# -- in the window, against the fake robot's mapper ---------------------------------------------------------
@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


@pytest.fixture
def rig(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    mapper = FakeMapper(wire.bus(), wire.description, speed=4.0).start()
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    qtbot.waitUntil(lambda: win._state is not None and win.tabs.indexOf(win.map_tab) >= 0, timeout=10000)
    win.tabs.setCurrentWidget(win.map_tab)
    qtbot.waitUntil(lambda: win.map_tab.explore_button.isEnabled(), timeout=10000)
    yield win, mapper
    win.shutdown()
    mapper.close()
    win.deleteLater()


def exploring(win) -> bool:
    return win.map_tab.control.status is not None and win.map_tab.control.status.explore_state == pb.EXPLORE_EXPLORING


def test_explore_from_the_window_and_the_consoles_stop_ends_it(qtbot, rig):
    win, _ = rig
    t = win.map_tab
    t.explore_button.click()
    qtbot.waitUntil(lambda: exploring(win) and t.control.status.activity in (pb.ACTIVITY_DRIVING, pb.ACTIVITY_SWEEPING),
                    timeout=10000)
    assert t.mapper_status.text().startswith("mapper: exploring") and t.stop_button.isEnabled()
    assert not t.explore_button.isEnabled()
    qtbot.waitUntil(lambda: t.model.revision > 0, timeout=10000)                 # the map grows
    win.stop("STOP button")                                                      # the ordinary Stop, not the tab's
    qtbot.waitUntil(lambda: t.control.status.explore_state == pb.EXPLORE_ENDED, timeout=5000)
    assert t.control.status.end_reason == pb.END_STOPPED_BY_PERSON
    assert "stopped by a person" in t.mapper_status.text()


def test_the_tabs_stop_ends_it_and_releases_control(qtbot, rig):
    win, _ = rig
    t = win.map_tab
    t.explore_button.click()
    qtbot.waitUntil(lambda: exploring(win), timeout=10000)
    qtbot.waitUntil(lambda: t.stop_button.isEnabled(), timeout=5000)
    t.stop_button.click()
    qtbot.waitUntil(lambda: t.control.status.explore_state == pb.EXPLORE_ENDED, timeout=8000)
    assert t.control.status.end_reason == pb.END_STOPPED_BY_REQUEST
    qtbot.waitUntil(lambda: win.controller.control_state is not None and not win.controller.control_state.holder_id,
                    timeout=5000)


def test_taking_control_ends_it_and_a_console_that_holds_control_cannot_start(qtbot, rig):
    win, _ = rig
    t = win.map_tab
    t.explore_button.click()
    qtbot.waitUntil(lambda: exploring(win) and win.controller.control_state.holder_id == "fake-mapper-explore", timeout=10000)
    win.take_control()
    qtbot.waitUntil(lambda: t.control.status.explore_state == pb.EXPLORE_ENDED, timeout=5000)
    assert t.control.status.end_reason == pb.END_STOPPED_BY_PERSON
    # This console holds control now. The button is already disabled while the explorer still holds it, so
    # wait for the tooltip that says this console's grant arrived, not just for the button.
    qtbot.waitUntil(lambda: not t.explore_button.isEnabled() and "release it first" in t.explore_button.toolTip(),
                    timeout=3000)
    win.release_control()
    qtbot.waitUntil(lambda: t.explore_button.isEnabled(), timeout=5000)
    assert t.control.status.explore_state == pb.EXPLORE_ENDED                     # it did not resume by itself
