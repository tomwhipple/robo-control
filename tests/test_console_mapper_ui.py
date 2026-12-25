"""The Map tab's mapper controls (Explore, Stop, New map, Save, the status line) against the fake robot's mapper
(robo/testing/slam_fake.py FakeMapper), alone and in the console window."""
from __future__ import annotations

import os

import pytest

from PyQt6.QtCore import QPoint, Qt

import robo_v1_pb2 as pb
from robo import mapcontrol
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


def test_go_home_button_is_beside_explore_and_is_not_the_servo_home(tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    assert tab.go_home_button.text() == "Go home" and not tab.go_home_button.isEnabled()
    tab.set_control_context(True, FREE, False)
    tab.show_status(idle())
    assert not tab.go_home_button.isEnabled() and "no map" in tab.go_home_button.toolTip()   # nothing loaded yet
    tab.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D()))
    assert tab.go_home_button.isEnabled()
    tab.time_limit.setValue(90)
    tab.go_home_button.click()
    cmd = sent[-1]
    assert cmd.kind == pb.MAP_COMMAND_GO_HOME and cmd.limits.time_limit_s == 90
    tab.show_status(idle(reply_to=cmd.request_id, reply_kind=pb.MAP_COMMAND_GO_HOME, reply_accepted=True))
    tab.show_status(pb.MapStatus(map_id="m", explore_state=pb.EXPLORE_EXPLORING, home_phase="search", explore_time_s=12,
                                 limits=pb.ExploreLimits(time_limit_s=90)))
    assert tab.mapper_status.text().startswith("mapper: going home: search") and not tab.go_home_button.isEnabled()
    tab.show_status(pb.MapStatus(map_id="m", explore_state=pb.EXPLORE_ENDED, end_reason=pb.END_DONE, home_phase="parked",
                                 home_seen=True, home_park_error_m=0.06, explore_time_s=40))
    assert "parked at home, marker seen, about 6 cm" in tab.mapper_status.text() and tab.go_home_button.isEnabled()


def test_confirm_position_is_there_only_when_it_is_needed_and_its_tick_is_for_one_confirmation(tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.set_control_context(True, FREE, False)
    tab.show_status(idle())
    assert not tab.confirm_pose_button.isVisible() and not tab.confirm_at_home.isVisible()     # nothing to confirm
    tab.show_status(idle(map_unverified=True))
    assert tab.confirm_pose_button.isVisible() and tab.confirm_pose_button.isEnabled()
    assert tab.confirm_at_home.isVisible() and tab.confirm_at_home.isEnabled() and not tab.confirm_at_home.isChecked()
    tab.confirm_at_home.click()
    tab.confirm_pose_button.click()
    assert sent[-1].kind == pb.MAP_COMMAND_CONFIRM_POSE and sent[-1].at_home
    assert not tab.confirm_at_home.isChecked() and not tab.confirm_pose_button.isEnabled()     # waiting for the answer
    tab.show_status(idle(map_unverified=True, reply_to=sent[-1].request_id, reply_kind=pb.MAP_COMMAND_CONFIRM_POSE,
                         reply_accepted=False, reply_refusal=pb.REFUSAL_BUSY, reply_text="the robot is moving"))
    assert tab.mapper_note.text() == "refused: the robot is moving" and tab.confirm_pose_button.isEnabled()
    tab.confirm_pose_button.click()
    assert len(sent) == 2 and sent[-1].kind == pb.MAP_COMMAND_CONFIRM_POSE and not sent[-1].at_home
    tab.show_status(idle(reply_to=sent[-1].request_id, reply_kind=pb.MAP_COMMAND_CONFIRM_POSE, reply_accepted=True))
    assert not tab.confirm_pose_button.isVisible() and not tab.confirm_at_home.isVisible()
    tab.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(), state=pb.POSE_LOST, flags=["LOST"]))              # a LOST pose brings it back
    tab.show_status(idle())
    assert tab.confirm_pose_button.isVisible() and tab.confirm_pose_button.isEnabled()


def test_the_at_home_tick_goes_with_one_load(tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.set_control_context(True, FREE, False)
    tab.show_status(idle(saved_maps=["kitchen"]))
    assert not tab.load_at_home.isEnabled()                                                    # no name yet, as Load
    tab.map_name.setText("kitchen")
    assert tab.load_at_home.isEnabled() and "ON THE HOME MARKER" in tab.load_at_home.toolTip()
    tab.load_at_home.click()
    tab.load_button.click()
    assert sent[-1].kind == pb.MAP_COMMAND_LOAD_MAP and sent[-1].name == "kitchen" and sent[-1].at_home
    assert not tab.load_at_home.isChecked()
    tab.show_status(idle(saved_maps=["kitchen"], reply_to=sent[-1].request_id, reply_kind=pb.MAP_COMMAND_LOAD_MAP,
                         reply_accepted=False, reply_refusal=pb.REFUSAL_BUSY, reply_text="busy"))
    tab.load_button.click()
    assert len(sent) == 2 and sent[-1].kind == pb.MAP_COMMAND_LOAD_MAP and not sent[-1].at_home
    tab.show_status(pb.MapStatus(map_id="m", explore_state=pb.EXPLORE_EXPLORING))
    assert not tab.load_at_home.isEnabled()


def drag(qtbot, canvas, a, b) -> None:
    """A left-button drag on the canvas from map point a to map point b."""
    pa, pb_ = canvas.to_screen(*a).toPoint(), canvas.to_screen(*b).toPoint()
    qtbot.mousePress(canvas, Qt.MouseButton.LeftButton, pos=pa)
    mid = QPoint((pa.x() + pb_.x()) // 2, (pa.y() + pb_.y()) // 2)
    qtbot.mouseMove(canvas, mid)
    qtbot.mouseMove(canvas, pb_)
    qtbot.mouseRelease(canvas, Qt.MouseButton.LeftButton, pos=pb_)


def answer(tab, cmd: pb.MapCommand, accepted: bool = True, **kw) -> None:
    """The robot's status that answers cmd; when accepted, the list it sent is the one in force."""
    rects = list(cmd.off_limits) if accepted else list(tab.control.status.off_limits)
    tab.show_status(idle(reply_to=cmd.request_id, reply_kind=cmd.kind, reply_accepted=accepted, off_limits=rects, **kw))


def test_a_joined_map_not_continued_is_not_called_refused(tab):
    tab.set_control_context(True, FREE, False)
    tab.show_status(idle())
    cmd = tab.control.join_and_continue("lab")
    answer(tab, cmd, accepted=False, reply_refusal=pb.REFUSAL_NOT_CONTINUED, reply_text="the rover moved 0.20 m",
           join=pb.MapJoinReport(request_id=cmd.request_id, continue_here=True, joined=True, result_name="join-lab-m"))
    assert tab.mapper_note.text() == "joined, not continued: the rover moved 0.20 m"


def test_a_drag_in_marking_mode_marks_a_rectangle_and_undo_takes_it_back(qtbot, tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.set_control_context(True, FREE, False)
    tab.show_status(idle())
    assert tab.mark_button.isEnabled() and not tab.undo_button.isEnabled() and not tab.clear_marks_button.isEnabled()
    centre = tab.canvas.centre
    drag(qtbot, tab.canvas, (0.12, 0.13), (0.61, -0.38))
    assert not sent and tab.canvas.centre != centre                  # not marking: a drag pans
    tab.mark_button.click()
    assert tab.mark_button.isChecked() and tab.canvas.marking
    centre = tab.canvas.centre
    drag(qtbot, tab.canvas, (0.12, 0.13), (0.61, -0.38))
    assert tab.canvas.centre == centre and len(sent) == 1           # marking: the drag is a rectangle, no pan
    first = sent[-1]
    assert first.kind == pb.MAP_COMMAND_SET_OFF_LIMITS
    (r,) = mapcontrol.rects_of(first.off_limits)
    assert r == (0.1, -0.4, 0.65, 0.15)                              # grown out to whole 0.05 m cells
    assert tab.canvas.off_limits_pending == [r] and "waiting" in tab.off_limits_text.text()
    answer(tab, first)
    assert tab.canvas.off_limits == [r] and tab.canvas.off_limits_pending is None
    assert tab.off_limits_text.text().startswith("1 rectangle") and tab.undo_button.isEnabled()
    drag(qtbot, tab.canvas, (-0.5, -0.5), (-0.3, -0.2))
    second = sent[-1]
    assert len(mapcontrol.rects_of(second.off_limits)) == 2 and mapcontrol.rects_of(second.off_limits)[0] == r
    answer(tab, second)
    qtbot.mouseClick(tab.canvas, Qt.MouseButton.LeftButton, pos=tab.canvas.to_screen(1.0, 1.0).toPoint())
    assert sent[-1] is second                                         # a click is not a rectangle
    tab.undo_button.click()
    assert mapcontrol.rects_of(sent[-1].off_limits) == [r]          # the list as it was before the last mark
    answer(tab, sent[-1])
    tab.clear_marks_button.click()
    assert list(sent[-1].off_limits) == []
    answer(tab, sent[-1])
    assert tab.off_limits_text.text().startswith("none") and not tab.clear_marks_button.isEnabled()
    tab.undo_button.click()                                           # Undo brings a cleared list back
    assert mapcontrol.rects_of(sent[-1].off_limits) == [r]
    answer(tab, sent[-1], accepted=False, reply_refusal=pb.REFUSAL_BUSY, reply_text="stop exploring first")
    assert "refused: stop exploring first" in tab.off_limits_text.text() and tab.mapper_note.text() == ""
    tab.set_control_context(False, FREE, False)
    assert not tab.mark_button.isEnabled() and not tab.mark_button.isChecked() and not tab.canvas.marking


def test_a_rectangle_the_robot_could_not_take_is_not_sent(qtbot, tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.set_control_context(True, FREE, False)
    tab.show_status(idle(off_limits=[pb.MapRect(min_x_m=0, min_y_m=0, max_x_m=0.05, max_y_m=0.05)] * 64))
    tab.mark_button.click()
    drag(qtbot, tab.canvas, (0.12, 0.13), (0.61, -0.38))
    assert not sent and "more than 64" in tab.off_limits_text.text()


def test_load_sends_the_name_and_the_field_offers_the_saved_maps(tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.set_control_context(True, FREE, False)
    tab.show_status(idle(saved_maps=["kitchen", "hall"]))
    assert not tab.load_button.isEnabled() and "name" in tab.load_button.toolTip()
    assert tab.map_name.completer().model().stringList() == ["kitchen", "hall"]
    assert "kitchen, hall" in tab.map_name.toolTip()
    tab.map_name.setText("kitchen")
    tab.load_button.click()
    assert sent[-1].kind == pb.MAP_COMMAND_LOAD_MAP and sent[-1].name == "kitchen"
    tab.show_status(idle(reply_to=sent[-1].request_id, reply_kind=pb.MAP_COMMAND_LOAD_MAP, reply_accepted=False,
                         reply_refusal=pb.REFUSAL_NO_SUCH_MAP, reply_text="no saved map called 'kitchen'"))
    assert tab.mapper_note.text() == "refused: no saved map called 'kitchen'"
    tab.show_status(pb.MapStatus(map_id="m", explore_state=pb.EXPLORE_EXPLORING))
    assert not tab.load_button.isEnabled() and "stop exploring" in tab.load_button.toolTip()


@pytest.mark.parametrize("width", [1180, 2560])
def test_the_area_field_holds_four_numbers_and_no_more_at_any_width(qtbot, tab, width):
    """At 2560 x 1440 the area field stretched across most of the strip; it stays the width of four numbers."""
    from robo.console.tabs.map import BOX_EDIT_MAX_W
    tab.resize(width, 1400)
    qtbot.waitUntil(lambda: tab.width() == width)
    tab.layout().activate()
    assert 150 <= tab.box_edit.width() <= BOX_EDIT_MAX_W
    assert tab.map_name.width() <= 220
    assert tab.new_map_button.geometry().right() <= tab.width()


def test_a_screenshot_can_tick_a_layer_box():
    """The screenshot options reach a widget through a dict by its key (map_tab.layer_boxes.surface_gain)."""
    from robo.console.__main__ import main, resolve

    class Win:
        class map_tab:
            layer_boxes = {"surface_gain": "the box"}

    assert resolve(Win, "map_tab.layer_boxes.surface_gain") == "the box"
    with pytest.raises(KeyError):
        resolve(Win, "map_tab.layer_boxes.nothing")
    with pytest.raises(SystemExit):
        main(["--help"])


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


def test_marking_from_the_window_reaches_the_robot_and_its_layer_comes_back(qtbot, rig):
    win, mapper = rig
    t = win.map_tab
    qtbot.waitUntil(lambda: t.mark_button.isEnabled(), timeout=5000)
    t.mark_button.click()
    drag(qtbot, t.canvas, (0.5, 0.5), (0.9, 0.7))
    qtbot.waitUntil(lambda: len(t.canvas.off_limits) == 1, timeout=5000)
    assert mapper.off_limits == t.canvas.off_limits
    qtbot.waitUntil(lambda: any(k[0] == "off_limits" and v[1].any() for k, v in t.model.tiles.items()), timeout=5000)
    t.undo_button.click()
    qtbot.waitUntil(lambda: t.canvas.off_limits == [] and mapper.off_limits == [], timeout=5000)


def test_the_box_field_is_empty_and_optional_and_nothing_is_sent_or_drawn_for_it(tab):
    """robo-control#172: no box typed, none sent, none drawn; a box from an earlier run is not typed in again."""
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.set_control_context(True, FREE, False)
    tab.show_status(idle())
    assert tab.box_edit.text() == "" and "optional" in tab.box_edit.placeholderText()
    tab.explore_button.click()
    assert sent[-1].kind == pb.MAP_COMMAND_EXPLORE and not sent[-1].limits.has_box
    assert tab.canvas.explore_box is None and tab.canvas.explore_box_draft is None
    # a run with no box: nothing in force, nothing drawn, and the words say so
    tab.show_status(pb.MapStatus(explore_state=pb.EXPLORE_EXPLORING, limits=pb.ExploreLimits(time_limit_s=600)))
    assert tab.canvas.explore_box is None and tab.canvas.explore_box_draft is None
    assert tab.force_note.text().endswith("no box (the whole map)")


def test_a_box_from_an_earlier_run_is_not_filled_in_or_sent_again(tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.set_control_context(True, FREE, False)
    box = pb.ExploreLimits(time_limit_s=600, has_box=True, box_min_x_m=-1, box_min_y_m=-1, box_max_x_m=2, box_max_y_m=3)
    tab.show_status(pb.MapStatus(explore_state=pb.EXPLORE_EXPLORING, limits=box))
    assert tab.canvas.explore_box == (-1, -1, 2, 3)                      # the box in force is drawn while it is on
    tab.show_status(idle(limits=box))                                    # the run ended; the status still carries its box
    assert tab.box_edit.text() == "" and tab.canvas.explore_box is None and tab.canvas.explore_box_draft is None
    tab.explore_button.click()
    assert not sent[-1].limits.has_box                                   # not re-sent: it is not in the field
    tab.show_status(idle(limits=box, reply_to=sent[-1].request_id, reply_kind=pb.MAP_COMMAND_EXPLORE, reply_accepted=True))
    tab.box_edit.setText("-1 -1 2 3")                                    # still typed: sent, and drawn as the draft
    assert tab.canvas.explore_box_draft == (-1, -1, 2, 3)
    tab.explore_button.click()
    assert sent[-1].limits.has_box and sent[-1].limits.box_max_y_m == 3
