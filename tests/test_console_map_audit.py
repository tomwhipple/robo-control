"""The Map tab audit (robo-control#124): what each readout says and each control does, against the fake mapper and
messages built by hand. The table of what was checked and how is in docs/console.md (Map tab audit)."""
from __future__ import annotations

import math
import os
import time

import numpy as np
import pytest
from PyQt6.QtCore import QPointF

import robo_v1_pb2 as pb
from robo import mapcontrol, slam
from robo.console.mapmodel import OCC_EDGE_RGB, MapModel
from robo.console.settings import Settings
from robo.console.tabs import map as maptab
from robo.console.tabs.map import ORIENTATIONS, MapTab
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_pad import FakePadBackend
from robo.testing.slam_fake import MAP_ID, FakeMapper, FakeSlam
from tests.test_console_map import OCC, T0, feed, pixels, run, tab, tile_msg  # noqa: F401  (tab, run are fixtures)
from tests.test_console_map_orientation import ALL, view
from tests.test_console_mapper_ui import FREE, drag, wire  # noqa: F401  (wire is a fixture)
from tests.test_schematic import description, state

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)


def status(map_id: str = "m", **kw) -> pb.MapStatus:
    return pb.MapStatus(map_id=map_id, explore_state=kw.pop("explore_state", pb.EXPLORE_IDLE), **kw)


def timed_tab(qtbot, start: float = 100.0):
    now = [start]
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08), clock=lambda: now[0])
    qtbot.addWidget(t)
    t.resize(1180, 640)
    t.show()
    return t, now


# -- the pose's sources: what the rover reports ------------------------------------------------------------------------
def test_the_sources_are_what_the_pose_says_never_a_constant(tab):
    tab.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(), sources=["camera", "imu"]))
    assert "from camera+imu" in tab.info_text.text() and "sonar" not in tab.info_text.text()
    tab.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(), sources=["wheels", "camera"]))
    assert "from wheels+camera" in tab.info_text.text()
    tab.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D()))
    assert "from nothing this frame" in tab.info_text.text()


def test_the_fake_rover_reports_no_sonar_either():
    poses = [m for _, m, _ in FakeSlam(robot="rover").messages(20.0, T0) if isinstance(m, pb.PoseEstimate)]
    assert poses and all("sonar" not in p.sources for p in poses)
    assert any("wheels" in p.sources for p in poses) and any("wheels" not in p.sources for p in poses)


# -- the range cone: only for a sensor that echoes --------------------------------------------------------------------
def test_a_range_sensor_without_an_echo_draws_no_cone_and_no_legend_row(qtbot):
    t, now = timed_tab(qtbot)
    t.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D()))
    for cm in (999.0, None, 0.0, 1500.0):                   # the firmware's no echo, invalid, zero, beyond the reach
        t.show_state(state(0, cm))
        assert t.canvas.cone is None, cm
    rows = _legend_rows(t)
    assert "sonar cone" not in rows
    t.show_state(state(0, 150))                              # a real echo: the cone, with its hit
    assert t.canvas.cone is not None and t.canvas.cone.hit_m == pytest.approx(1.5)
    assert "sonar cone" in _legend_rows(t)
    t.show_state(state(0, 999))                              # then none: the cone stays only a while
    assert t.canvas.cone is not None and t.canvas.cone.hit_m is None
    now[0] += maptab.ECHO_RECENT_S + 1
    t.tick()
    assert t.canvas.cone is None


def _legend_rows(t: MapTab) -> list[str]:
    """The words of the legend's rows (the canvas paints exactly these)."""
    return [text for _, text in t.canvas.legend_rows()]


def test_the_echo_helper_reads_a_real_reading_only():
    g = {"range_max_cm": 400}
    assert MapModel.echo_cm(state(0, 150), g) == 150.0
    assert MapModel.echo_cm(state(0, 999), g) is None and MapModel.echo_cm(state(0, None), g) is None
    assert MapModel.echo_cm(state(0, 401), g) is None and MapModel.echo_cm(None, g) is None


# -- a new map restarts the mapper -------------------------------------------------------------------------------------
def test_a_new_map_is_shown_as_a_restart_and_the_tab_recovers(qtbot):
    t, now = timed_tab(qtbot)
    sent: list[pb.MapCommand] = []
    t.command_requested.connect(sent.append)
    t.set_control_context(True, FREE, False)
    t.show_pose(pb.PoseEstimate(map_id="a", map_pose=pb.Pose2D(x_m=1.0)))
    t.show_status(status("a"))
    assert t.new_map_button.isEnabled()
    t.new_map_button.click()
    cmd = sent[-1]
    assert cmd.kind == pb.MAP_COMMAND_NEW_MAP
    t.show_status(status("a", reply_to=cmd.request_id, reply_kind=cmd.kind, reply_accepted=True,
                         reply_text="saving this map and starting a new one: roverslam restarts"))
    assert t.state_pill.text() == "RESTARTING" and "restarting for the new map" in t.mapper_status.text()
    assert not any(b.isEnabled() for b in (t.explore_button, t.new_map_button, t.save_button, t.load_button))
    assert "restarting" in t.explore_button.toolTip()
    for later in (5.0, 12.0, 30.0):                          # silence for longer than a pose or status may be
        now[0] = 100.0 + later
        t.tick()
        assert t.state_pill.text() == "RESTARTING", later    # never STALE, LOST or a dead tab
        assert "restarting" in t.info_text.text()
        assert all(p._key[2] is False for p in t.flag_pills.values())          # no flag lit: not LOST, not STUCK
    t.show_status(status("b"))                               # the new process speaks, on a new map
    t.show_pose(pb.PoseEstimate(map_id="b", map_pose=pb.Pose2D(), state=pb.POSE_TRACKING))
    assert t.state_pill.text() == "TRACKING" and t.model.map_id == "b"
    assert "restarting" not in t.mapper_status.text() and t.explore_button.isEnabled() and t.new_map_button.isEnabled()


def test_a_load_back_on_the_same_map_id_is_also_recognised_by_the_silence(qtbot):
    t, now = timed_tab(qtbot)
    sent: list[pb.MapCommand] = []
    t.command_requested.connect(sent.append)
    t.set_control_context(True, FREE, False)
    t.show_status(status("a", saved_maps=["kitchen"]))
    t.map_name.setText("kitchen")
    t.load_button.click()
    cmd = sent[-1]
    assert cmd.kind == pb.MAP_COMMAND_LOAD_MAP
    t.show_status(status("a", reply_to=cmd.request_id, reply_kind=cmd.kind, reply_accepted=True, reply_text="loading"))
    now[0] += 1.0
    t.show_status(status("a"))                               # the old process still talks for a moment
    assert "restarting for the loaded map" in t.mapper_status.text()
    now[0] += 9.0
    t.show_status(status("a"))                               # the new one: after a silence
    assert "restarting" not in t.mapper_status.text()


def test_a_mapper_that_does_not_come_back_is_said_to_be_gone(qtbot):
    t, now = timed_tab(qtbot)
    sent: list[pb.MapCommand] = []
    t.command_requested.connect(sent.append)
    t.set_control_context(True, FREE, False)
    t.show_status(status("a"))
    t.new_map_button.click()
    t.show_status(status("a", reply_to=sent[-1].request_id, reply_kind=pb.MAP_COMMAND_NEW_MAP, reply_accepted=True))
    now[0] += mapcontrol.RESTART_MAX_S + 5
    t.tick()
    assert t.state_pill.text() == "NO MAPPER" and "did not come back" in t.mapper_status.text()


def test_a_refused_new_map_is_not_a_restart(qtbot):
    t, _ = timed_tab(qtbot)
    sent: list[pb.MapCommand] = []
    t.command_requested.connect(sent.append)
    t.set_control_context(True, FREE, False)
    t.show_status(status("a"))
    t.new_map_button.click()
    t.show_status(status("a", reply_to=sent[-1].request_id, reply_kind=pb.MAP_COMMAND_NEW_MAP, reply_accepted=False,
                         reply_text="stop exploring first"))
    assert not t.control.restarting and "refused: stop exploring first" == t.mapper_note.text()


@pytest.fixture
def rig(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    mapper = FakeMapper(wire.bus(), wire.description, speed=4.0, restart_s=1.5).start()
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    qtbot.waitUntil(lambda: win._state is not None and win.tabs.indexOf(win.map_tab) >= 0, timeout=10000)
    win.tabs.setCurrentWidget(win.map_tab)
    qtbot.waitUntil(lambda: win.map_tab.new_map_button.isEnabled() and win.map_tab.explore_button.isEnabled(), timeout=20000)
    yield win, mapper
    win.shutdown()
    mapper.close()
    win.deleteLater()


def test_the_window_rides_out_the_fake_mappers_restart(qtbot, rig):
    win, mapper = rig
    tab = win.map_tab
    first = tab.model.map_id
    seen: list[str] = []
    tab.new_map_button.click()
    end = time.monotonic() + 20
    while time.monotonic() < end and not (tab.model.map_id != first and tab.control.restart()[0] == ""):
        seen.append(tab.state_pill.text())
        qtbot.wait(20)
    assert tab.model.map_id != first and tab.control.restart()[0] == ""
    assert "RESTARTING" in seen and "STALE" not in seen and "NO MAPPER" not in seen and "LOST" not in seen
    end = time.monotonic() + 10
    while time.monotonic() < end and not (tab.explore_button.isEnabled() and tab.state_pill.text() in ("TRACKING", "SLIPPING")):
        qtbot.wait(50)
    assert tab.state_pill.text() in ("TRACKING", "SLIPPING"), (tab.state_pill.text(), tab.info_text.text())
    assert tab.explore_button.isEnabled(), tab.explore_button.toolTip()


def test_default_and_typed_limits_both_reach_the_robot_and_the_tab_says_what_is_in_force(qtbot, rig):
    win, _ = rig
    t = win.map_tab
    t.explore_button.click()                                  # every field at its default
    qtbot.waitUntil(lambda: t.control.exploring and t.force_note.isVisible(), timeout=20000)
    assert t.force_note.text() == "in force: 600 s, at most 0.15 m/s, x -3..3, y -3..3 m"       # the robot's own defaults
    assert t.canvas.explore_box == (-3.0, -3.0, 3.0, 3.0)
    t.stop_button.click()
    qtbot.waitUntil(lambda: not t.control.exploring and t.explore_button.isEnabled(), timeout=20000)
    assert not t.force_note.isVisible() and t.canvas.explore_box is None
    t.time_limit.setValue(120)
    t.speed_cap.setValue(0.1)
    t.box_edit.setText("-1 -1.5 2, 2")
    t.explore_button.click()
    qtbot.waitUntil(lambda: t.control.exploring and t.force_note.isVisible(), timeout=20000)
    assert t.force_note.text() == "in force: 120 s, at most 0.1 m/s, x -1..2, y -1.5..2 m"
    assert t.canvas.explore_box == (-1.0, -1.5, 2.0, 2.0)
    t.stop_button.click()
    qtbot.waitUntil(lambda: not t.control.exploring, timeout=20000)


# -- layer boxes -------------------------------------------------------------------------------------------------------
def test_layers_the_mapper_does_not_publish_are_greyed_with_a_reason(tab):
    assert all(b.isEnabled() for b in tab.layer_boxes.values())            # nothing described yet: nothing to say
    tab.show_tiles(tile_msg(1, 0, [(0, 0, np.full((64, 64), 5, np.int8))], full=True))     # only occupancy is described
    assert tab.layer_boxes["occupancy"].isEnabled()
    for name in ("surface_gain", "seen", "stuck", "off_limits"):
        assert not tab.layer_boxes[name].isEnabled() and "does not publish" in tab.layer_boxes[name].toolTip(), name
    flat = tab.layers_note.text().replace("\n", " ")
    assert "surface gain" in flat and "not published" in flat and tab.layers_note.isVisible()
    # the layer arrives: described but with no cell yet, then with cells
    spec = slam.layer_spec("stuck")
    tab.show_tiles(slam.tile_messages(MAP_ID, 2, 1, [(0, 0, "stuck", np.zeros((64, 64), np.uint8))], [spec])[0])
    assert tab.layer_boxes["stuck"].isEnabled() and "no cell" in tab.layer_boxes["stuck"].toolTip()
    cells = np.zeros((64, 64), np.uint8)
    cells[3, 3] = 1
    tab.show_tiles(slam.tile_messages(MAP_ID, 3, 2, [(0, 0, "stuck", cells)], [spec])[0])
    assert tab.layer_boxes["stuck"].isEnabled() and tab.layer_boxes["stuck"].toolTip() == ""
    assert "stuck here" not in tab.layers_note.text().replace("\n", " ")


def test_a_new_map_forgets_which_layers_were_described(tab, ):
    tab.show_tiles(tile_msg(1, 0, [(0, 0, np.full((64, 64), 5, np.int8))], full=True))
    assert not tab.layer_boxes["seen"].isEnabled()
    tab.show_pose(pb.PoseEstimate(map_id="another", map_pose=pb.Pose2D()))
    assert tab.layer_boxes["seen"].isEnabled() and not tab.layers_note.isVisible()


# -- the explore box field ---------------------------------------------------------------------------------------------
@pytest.mark.parametrize("text,words", [("1 2 3", "four numbers"), ("1 2 3 4 5", "four numbers"), ("a b c d", "not a number"),
                                       ("0 0 nan 3", "not within"), ("-inf 0 3 3", "not within"), ("0 0 5000 3", "not within"),
                                       ("3 0 0 3", "wrong way round"), ("0 3 3 0", "wrong way round"),
                                       ("0 0 0.1 0.1", "at least")])
def test_a_malformed_box_is_refused_with_words_next_to_the_field(tab, text, words):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.set_control_context(True, FREE, False)
    tab.show_status(status())
    tab.box_edit.setText(text)
    assert tab.box_note.isVisible() and words in tab.box_note.text(), tab.box_note.text()
    assert not tab.explore_button.isEnabled()
    tab.explore_button.click()
    tab._explore()                                           # not even by a call
    assert not sent
    assert tab.canvas.explore_box_draft is None
    # the note sits right under the field, in the same strip
    assert tab.box_note.geometry().top() >= tab.box_edit.geometry().bottom() - 2 or tab.box_note.y() > tab.box_edit.y()
    tab.box_edit.setText("")
    assert not tab.box_note.isVisible() and tab.explore_button.isEnabled()


def test_the_parser_gives_the_numbers_back_for_commas_and_spaces():
    assert mapcontrol.parse_box("-1.5, -1 2 3") == ((-1.5, -1.0, 2.0, 3.0), "")
    assert mapcontrol.parse_box("  ") == (None, "")
    assert mapcontrol.parse_box("1 2")[0] is None


@pytest.mark.parametrize("name", ALL)
def test_the_typed_box_and_the_box_in_force_are_drawn_where_they_are(tab, name):
    view(tab, name)
    tab.set_control_context(True, FREE, False)
    tab.show_status(status())
    box = (0.4, -0.3, 1.2, 0.5)
    tab.box_edit.setText("0.4 -0.3 1.2 0.5")
    assert tab.canvas.explore_box_draft == box and tab.canvas.explore_box is None
    on = pixels(tab)
    c = tab.canvas
    for corner in ((0.4, -0.3), (1.2, 0.5), (0.4, 0.5), (1.2, -0.3)):
        p = c.to_screen(*corner)
        patch = on[int(p.y()) - 2:int(p.y()) + 3, int(p.x()) - 2:int(p.x()) + 3, :3].astype(int)
        assert (patch[..., 2] - patch[..., 0] > 60).any(), (name, corner)              # the box's blue line
    mid = c.to_screen(0.8, 0.1)
    assert on[int(mid.y()), int(mid.x()), 2] - on[int(mid.y()), int(mid.x()), 0] < 40   # an outline, no fill
    # the run starts: the robot's own statement of the box in force is drawn, the draft is gone
    tab.show_status(status(explore_state=pb.EXPLORE_EXPLORING,
                           limits=pb.ExploreLimits(has_box=True, box_min_x_m=-0.5, box_min_y_m=-0.5, box_max_x_m=0.2,
                                                   box_max_y_m=0.4, time_limit_s=600)))
    assert tab.canvas.explore_box == (-0.5, -0.5, 0.2, 0.4) and tab.canvas.explore_box_draft is None
    assert "in force: 600 s, its own speed, x -0.5..0.2, y -0.5..0.4 m" == tab.force_note.text() and tab.force_note.isVisible()


def changed(a: np.ndarray, b: np.ndarray) -> int:
    """How many pixels differ visibly between two grabs."""
    return int((np.abs(a.astype(int) - b.astype(int)).sum(axis=2) > 30).sum())


def test_the_explore_box_layer_box_is_on_by_default_and_hides_both_outlines(tab):
    """robo-control#124 / rover-bot#148: the box is a checkbox of the Layers panel, ticked, and it covers the typed box
    (a preview while idle) and the box the robot says it works in (while a run is on)."""
    tab.set_control_context(True, FREE, False)
    tab.show_status(status())
    assert tab.explore_box_check.isChecked() and tab.canvas.show_explore_box
    tab.box_edit.setText("0.4 -0.3 1.2 0.5")
    shown = pixels(tab)
    assert "explore box" in _legend_rows(tab)
    tab.explore_box_check.setChecked(False)
    hidden = pixels(tab)
    assert changed(shown, hidden) > 40 and "explore box" not in _legend_rows(tab)      # the outline is gone
    tab.explore_box_check.setChecked(True)
    assert changed(pixels(tab), shown) == 0
    tab.show_status(status(explore_state=pb.EXPLORE_EXPLORING,
                           limits=pb.ExploreLimits(has_box=True, box_min_x_m=-2.5, box_min_y_m=-2.5, box_max_x_m=3.5,
                                                   box_max_y_m=2.5, time_limit_s=600)))
    assert tab.canvas.explore_box == (-2.5, -2.5, 3.5, 2.5)
    on = pixels(tab)
    tab.explore_box_check.setChecked(False)
    assert changed(on, pixels(tab)) > 40


def test_screenshots_of_the_typed_box_and_the_box_in_force(tab, run):
    """Two pictures to look at (build/console-shots/explore-box-*.png): the typed box while idle, the box in force during a run."""
    from pathlib import Path
    feed(tab, run)
    out = Path("build/console-shots")
    out.mkdir(parents=True, exist_ok=True)
    tab.set_control_context(True, FREE, False)
    tab.show_status(status())
    tab.box_edit.setText("-0.5 -0.5 3.5 3")
    assert tab.grab().save(str(out / "explore-box-typed.png"))
    tab.box_edit.setText("")
    tab.show_status(status(explore_state=pb.EXPLORE_EXPLORING,
                           limits=pb.ExploreLimits(has_box=True, box_min_x_m=-1.5, box_min_y_m=-3, box_max_x_m=4.5,
                                                   box_max_y_m=3, time_limit_s=600)))
    assert tab.grab().save(str(out / "explore-box-in-force.png"))


def test_a_refusal_for_the_box_is_shown_whole_and_the_status_line_carries_it(tab):
    words = ("the robot is at (-7.7, 3.2), outside the explore box (-3 -3 3 3): clear the box or give one that "
             "contains it")
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.set_control_context(True, FREE, False)
    tab.show_status(status())
    tab.box_edit.setText("-3 -3 3 3")
    tab.explore_button.click()
    cmd = sent[-1]
    tab.show_status(status(reply_to=cmd.request_id, reply_kind=cmd.kind, reply_accepted=False,
                           reply_refusal=pb.REFUSAL_BAD_LIMITS, reply_text=words, explore_state=pb.EXPLORE_ENDED,
                           end_reason=pb.END_REFUSED, refusal=pb.REFUSAL_BAD_LIMITS, end_text=words))
    assert " ".join(tab.mapper_note.text().split()) == "refused: " + words        # every word, only wrapped
    assert tab.mapper_note.toolTip() == "refused: " + words
    assert words in tab.control.status_line() and "refused: the limits are not usable" in tab.control.status_line()


def test_the_status_says_the_box_in_force(tab):
    c = mapcontrol.MapControl(lambda _m: None)
    assert c.box_text() == ""
    c.apply_status(status(limits=pb.ExploreLimits(has_box=True, box_min_x_m=-3, box_min_y_m=-3, box_max_x_m=10.7,
                                                  box_max_y_m=3)))
    assert c.box_text() == "explore box (the last run's, or the default): x -3..10.7, y -3..3 m"
    c.apply_status(status(explore_state=pb.EXPLORE_EXPLORING,
                          limits=pb.ExploreLimits(has_box=True, box_min_x_m=-3, box_min_y_m=-4, box_max_x_m=10.7,
                                                  box_max_y_m=3)))
    assert c.box_text() == "explore box in force: x -3..10.7, y -4..3 m"


# -- off limits: where they are drawn, in every orientation ---------------------------------------------------------------
@pytest.mark.parametrize("name", ALL)
def test_a_dragged_rectangle_comes_back_drawn_where_it_was_dragged(qtbot, tab, name):
    view(tab, name)
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.set_control_context(True, FREE, False)
    tab.show_status(status())
    tab.mark_button.click()
    c = tab.canvas
    before = pixels(tab)
    a, b = (0.30, 0.20), (0.90, 0.70)
    drag(qtbot, c, a, b)
    cmd = sent[-1]
    assert cmd.kind == pb.MAP_COMMAND_SET_OFF_LIMITS
    tab.show_status(status(reply_to=cmd.request_id, reply_kind=cmd.kind, reply_accepted=True, off_limits=list(cmd.off_limits)))
    after = pixels(tab)
    changed = np.argwhere(np.abs(after.astype(int) - before.astype(int)).sum(axis=2) > 30)
    pa, pb_ = c.to_screen(*a), c.to_screen(*b)
    x0, x1 = sorted((pa.x(), pb_.x()))
    y0, y1 = sorted((pa.y(), pb_.y()))
    assert len(changed) > 500
    # the painted area is the dragged one, to a cell's width (5 cm = 5 px at this zoom) and a line's
    assert changed[:, 1].min() >= x0 - 8 and changed[:, 1].max() <= x1 + 8, name
    assert changed[:, 0].min() >= y0 - 8 and changed[:, 0].max() <= y1 + 8, name
    assert changed[:, 1].min() <= x0 + 1 and changed[:, 1].max() >= x1 - 1 and changed[:, 0].min() <= y0 + 1 and changed[:, 0].max() >= y1 - 1


@pytest.mark.parametrize("name", ALL)
def test_off_limits_the_robot_holds_are_drawn_at_their_map_place_in_every_orientation(tab, name):
    view(tab, name)
    before = pixels(tab)
    tab.show_status(status(off_limits=[pb.MapRect(min_x_m=-0.6, min_y_m=0.1, max_x_m=-0.1, max_y_m=0.9)]))
    after = pixels(tab)
    c = tab.canvas
    inside = c.to_screen(-0.35, 0.5)
    outside = c.to_screen(0.35, 0.5)
    d = np.abs(after.astype(int) - before.astype(int)).sum(axis=2)
    assert d[int(inside.y()) - 2:int(inside.y()) + 3, int(inside.x()) - 2:int(inside.x()) + 3].max() > 30
    assert d[int(outside.y()) - 8:int(outside.y()) + 9, int(outside.x()) - 8:int(outside.x()) + 9].max() == 0


def test_a_console_that_starts_later_draws_the_rectangles_the_robot_holds_and_a_load_changes_them(tab):
    tab.show_status(status(off_limits=[pb.MapRect(min_x_m=0, min_y_m=0, max_x_m=1, max_y_m=1)], saved_maps=["a", "b"]))
    assert tab.canvas.off_limits == [(0.0, 0.0, 1.0, 1.0)] and "1 rectangle" in tab.off_limits_text.text()
    tab.show_status(status(off_limits=[pb.MapRect(min_x_m=2, min_y_m=2, max_x_m=3, max_y_m=3)] * 2))        # after a load
    assert tab.canvas.off_limits == [(2.0, 2.0, 3.0, 3.0)] * 2 and "2 rectangles" in tab.off_limits_text.text()


# -- many objects ------------------------------------------------------------------------------------------------------
def many_objects(n: int = 120, seed: int = 4) -> list[pb.MapObject]:
    rng = np.random.default_rng(seed)
    names = ["chair", "table leg", "cable", "shoe", "backpack", "box", "bottle", "plant", "cat bed", "rug edge"]
    out = []
    for i in range(1, n + 1):
        out.append(pb.MapObject(id=i, label=names[i % len(names)], confidence=float(rng.uniform(0.3, 0.99)),
                                x_m=float(rng.uniform(-2.5, 2.5)), y_m=float(rng.uniform(-2.0, 2.0)),
                                size_x_m=float(rng.uniform(0.05, 0.3)), size_y_m=float(rng.uniform(0.05, 0.3)),
                                yaw_rad=float(rng.uniform(-3, 3)), height_m=0.2,
                                keyframe_ids=list(range(int(rng.integers(0, 8))))))
    return out


def with_objects(tab: MapTab, objs: list[pb.MapObject]) -> None:
    tab.show_pose(pb.PoseEstimate(map_id=MAP_ID, map_pose=pb.Pose2D(x_m=0.0, y_m=0.0)))
    for m in slam.object_messages(MAP_ID, 1, objs):
        tab.show_objects(m)


def test_a_long_run_of_labels_stays_readable(tab):
    objs = many_objects()
    with_objects(tab, objs)
    tab.canvas.auto_fit = False
    tab.canvas.scale, tab.canvas.centre = 60.0, (0.0, 0.0)
    labels = tab.canvas.object_labels()
    assert 5 <= len(labels) <= maptab.MAX_LABELS < len(objs)
    from PyQt6.QtGui import QFontMetrics
    fm = QFontMetrics(tab.canvas._label_font())
    boxes = [(oid, QPointF(at), fm.horizontalAdvance(text)) for oid, (at, text) in labels.items()]
    rects = [(at.x(), at.y() - fm.ascent(), w, fm.height()) for _, at, w in boxes]
    for i, (x, y, w, h) in enumerate(rects):
        assert x >= 0 and x + w <= tab.canvas.width() and y >= 0 and y + h <= tab.canvas.height()
        for x2, y2, w2, h2 in rects[i + 1:]:
            assert x + w <= x2 or x2 + w2 <= x or y + h <= y2 or y2 + h2 <= y, "two names overlap"
    from PyQt6.QtCore import QRectF
    for x, y, w, h in rects:                                  # and none under the legend or the compass
        assert not QRectF(x, y, w, h).intersects(tab.canvas._legend_rect())
        assert not QRectF(x, y, w, h).intersects(tab.canvas._compass_rect())
    # the ones named are the most seen first
    by_id = {o.id: o for o in objs}
    shown_seen = [len(by_id[i].keyframe_ids) for i in labels]
    assert max(len(o.keyframe_ids) for o in objs) in shown_seen
    assert np.mean(shown_seen) > np.mean([len(o.keyframe_ids) for o in objs])
    # zoomed in on one corner there is room for more of those that are in view
    in_view = lambda: sum(1 for o in objs if 0 <= tab.canvas.to_screen(o.x_m, o.y_m).x() <= tab.canvas.width()
                          and 0 <= tab.canvas.to_screen(o.x_m, o.y_m).y() <= tab.canvas.height())
    wide_share = len(labels) / in_view()
    tab.canvas.scale, tab.canvas.centre = 240.0, (1.0, 1.0)
    close = tab.canvas.object_labels()
    assert len(close) / max(in_view(), 1) > wide_share


def test_the_object_under_the_mouse_or_selected_is_always_named(tab):
    objs = many_objects()
    with_objects(tab, objs)
    tab.canvas.auto_fit = False
    tab.canvas.scale, tab.canvas.centre = 60.0, (0.0, 0.0)
    quiet = max((o for o in objs if len(o.keyframe_ids) == 0), key=lambda o: math.hypot(o.x_m, o.y_m))
    assert quiet.id not in tab.canvas.object_labels()
    tab.canvas.hovered = quiet.id
    assert quiet.id in tab.canvas.object_labels()
    tab.canvas.hovered, tab.canvas.selected = 0, quiet.id
    assert quiet.id in tab.canvas.object_labels()


def test_a_busy_map_paints_quickly(tab):
    """300 stations and 120 objects: a paint is a few milliseconds, not a pass over everything twice."""
    tab.show_stations(pb.MapStations(map_id=MAP_ID, revision=1, stations=[
        pb.Station(id=i, pose=pb.Pose2D(x_m=2.0 * math.cos(i / 20), y_m=1.5 * math.sin(i / 13))) for i in range(300)]))
    with_objects(tab, many_objects())
    tab.canvas.fit()
    tab.canvas.grab()
    t0 = time.perf_counter()
    for _ in range(10):
        tab.canvas.grab()
    per = (time.perf_counter() - t0) / 10
    assert per < 0.25, per


def test_a_silent_labeller_is_said_in_the_header(qtbot):
    t, now = timed_tab(qtbot)
    with_objects(t, many_objects(5))
    t.tick()
    assert "labels last updated" not in t.info_text.text()
    now[0] += maptab.LABELLER_SILENT_S + 5
    t.tick()
    assert "labels last updated 105 s ago" in t.info_text.text()
    with_objects(t, many_objects(6))                         # it is back
    t.tick()
    assert "labels last updated" not in t.info_text.text()


# -- the lab frame ----------------------------------------------------------------------------------------------------
def test_the_lab_pose_without_and_with_cameras_and_across_a_new_map(tab):
    assert tab.lab_text.text() == "none" and not tab.align_button.isEnabled()
    tab.show_pose(pb.PoseEstimate(map_id="a", map_pose=pb.Pose2D(x_m=1.0, y_m=2.0, yaw_rad=0.5)))
    assert not tab.align_button.isEnabled()                  # no lab pose: nothing to draw
    tab.show_lab_pose(pb.LabPose(x_m=3.0, y_m=1.0, yaw_deg=10.0))
    assert tab.align_button.isEnabled() and "not on the map" in tab.lab_text.text()
    tab.align_button.click()
    assert tab.model.lab_in_map() == pytest.approx((1.0, 2.0, 0.5), abs=1e-6)
    assert tab.align_button.text() == "Draw on the map (again)"
    tab.show_pose(pb.PoseEstimate(map_id="b", map_pose=pb.Pose2D()))      # another map: another frame
    assert tab.model.lab_in_map() is None and "not on the map" in tab.lab_text.text()
    assert tab.align_button.text() == "Draw on the map"


# -- the picture of the map -------------------------------------------------------------------------------------------
def tile_of(cells: np.ndarray) -> np.ndarray:
    m = MapModel()
    m.apply_tiles(tile_msg(1, 0, [(0, 0, cells)], full=True))
    return m.tile_rgba(0, 0, frozenset({"occupancy"}))


def test_occupied_regions_have_a_bright_outline_and_a_plain_inside():
    cells = np.full((64, 64), OCC.unknown_raw, dtype=np.int8)
    cells[10:20, 10:20] = -50                                  # free all round
    cells[12:18, 12:18] = 100                                  # a 6 x 6 block of sure-occupied cells
    rgba = tile_of(cells)                                      # image row 0 is the highest y
    row = lambda y: 63 - y
    edge, inner = rgba[row(12), 12, :3], rgba[row(14), 14, :3]
    assert tuple(edge) == OCC_EDGE_RGB
    assert int(inner.sum()) < int(np.array(OCC_EDGE_RGB).sum()) - 20 and inner.min() > 100       # solid, dimmer
    assert all(tuple(rgba[row(y), x, :3]) == OCC_EDGE_RGB for y, x in ((12, 17), (17, 12), (17, 17), (12, 15)))


def test_a_wall_across_a_tile_edge_has_no_outline_at_the_seam():
    cells = np.full((64, 64), OCC.unknown_raw, dtype=np.int8)
    cells[:, 20:30] = 100                                      # a band of occupied cells across the whole tile
    rgba = tile_of(cells)
    assert tuple(rgba[0, 25, :3]) != OCC_EDGE_RGB and tuple(rgba[63, 25, :3]) != OCC_EDGE_RGB       # top and bottom rows
    assert tuple(rgba[30, 20, :3]) == OCC_EDGE_RGB and tuple(rgba[30, 29, :3]) == OCC_EDGE_RGB      # its two long sides


def test_a_weak_cell_is_not_drawn_as_a_bright_edge():
    cells = np.full((64, 64), OCC.unknown_raw, dtype=np.int8)
    cells[30, 30] = 3                                          # log-odds 0.3: barely occupied
    rgba = tile_of(cells)
    assert int(rgba[63 - 30, 30, :3].sum()) < int(np.array(OCC_EDGE_RGB).sum()) - 120
