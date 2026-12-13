"""The robot's viewpoint in the Map tab (robo-control#125): the camera inset, the field-of-view wedge, and the frame
behind a clicked station or label."""
from __future__ import annotations

import math
import os
import time
import uuid

import numpy as np
import pytest
from PyQt6.QtCore import QPoint, QPointF, QRect, Qt
from PyQt6.QtGui import QColor, QImage

import robo_v1_pb2 as pb
from robo.console import mapmodel
from robo.console.camera import CameraView
from robo.console.mapmodel import DEFAULT_CAMERA_FOV_DEG, DEFAULT_VIEW_RANGE_M, MapModel
from robo.console.settings import Settings
from robo.console.tabs import map as maptab
from robo.console.tabs.map import MapTab
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_pad import FakePadBackend
from robo.testing.slam_fake import FakeSlam
from tests.test_console_map import T0, feed, frame, keyframe_server, pixels, run, tab  # noqa: F401
from tests.test_console_map_orientation import ALL, view
from tests.test_console_mapper_ui import wire  # noqa: F401  (wire is a fixture)
from tests.test_schematic import description, state

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)

GEOM = {"mast_x_m": 0.08, "pan_zero_deg": 0, "pan_positive": "left"}


def pose(x=0.0, y=0.0, yaw=0.0, map_id="m") -> pb.PoseEstimate:
    return pb.PoseEstimate(map_id=map_id, map_pose=pb.Pose2D(x_m=x, y_m=y, yaw_rad=yaw), state=pb.POSE_TRACKING)


def camera_tab(qtbot, **kw) -> tuple[MapTab, CameraView]:
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08), **kw)
    qtbot.addWidget(t)
    t.resize(1180, 640)
    t.show()
    mast = CameraView("mast")
    qtbot.addWidget(mast)
    t.set_cameras({"mast": mast})
    return t, mast


# -- the camera inset: on by default ----------------------------------------------------------------------------------
def test_the_inset_is_shown_by_default_for_a_robot_with_a_camera(qtbot):
    t, mast = camera_tab(qtbot)
    assert t.camera_box.isChecked() and t.canvas.inset.isVisible() and t.canvas.inset.source is mast


def test_what_the_operator_saved_wins_over_the_default(qtbot):
    t, _ = camera_tab(qtbot, camera_inset={"shown": False, "camera": "mast"})
    assert not t.camera_box.isChecked() and not t.canvas.inset.isVisible()
    t2, _ = camera_tab(qtbot, camera_inset={"shown": True, "camera": "mast"})
    assert t2.canvas.inset.isVisible()


def test_the_default_is_not_saved_until_the_operator_toggles(qtbot):
    t, _ = camera_tab(qtbot)
    saved = []
    t.camera_inset_changed.connect(saved.append)
    assert saved == []                                     # showing it by default saves nothing
    t.camera_box.setChecked(False)
    assert saved == [{"shown": False, "camera": "mast"}] and not t.canvas.inset.isVisible()
    t.set_cameras({"mast": t.cameras["mast"]})             # the robot's cameras announced again: the choice stays
    assert not t.camera_box.isChecked()


def test_a_robot_without_cameras_shows_no_inset_by_default(qtbot, tab):
    tab.set_cameras({})
    assert not tab.camera_box.isChecked() and not tab.canvas.inset.isVisible()


# -- the inset stays where the operator put it (#169) -------------------------------------------------------------------
def under(c, g: QRect) -> tuple[float, float]:
    """The map point under the centre of the screen rectangle g."""
    return c.to_map(QPointF(g.center().x(), g.center().y()))


@pytest.mark.parametrize("name", ALL)
@pytest.mark.parametrize("follow", [False, True])
def test_the_inset_never_moves_as_the_robot_turns_or_drives_under_any_corner(qtbot, name, follow):
    t, _ = camera_tab(qtbot)
    t.follow_box.setChecked(follow)
    view(t, name, 60.0)
    c = t.canvas
    t.show_pose(pose(0, 0))
    first = c.inset.geometry()
    assert first.right() == c.rect().right() - maptab.INSET_MARGIN and first.top() == maptab.INSET_MARGIN   # top right
    for k in range(25):                                               # a full turn, and the head sweeping with it
        t.show_pose(pose(0.0, 0.0, k * math.pi / 12))
        assert c.inset.geometry() == first
    for corner in maptab.INSET_CORNERS:                               # under each corner, whichever it is
        g = c.inset_spots(first.width(), first.height())[maptab.INSET_CORNERS.index(corner)]
        x, y = under(c, g)
        for yaw in (0.0, 1.0, 2.5):
            t.show_pose(pose(x, y, yaw))
            if follow:
                c.centre = (x, y)
            c.inset.place()
            assert c.inset.geometry() == first and c.rect().contains(first), (name, follow, corner)
    t.show_pose(pose(0, 0))
    assert c.inset.geometry() == first


def test_a_drag_snaps_the_inset_to_the_nearest_corner_and_it_stays(qtbot):
    t, _ = camera_tab(qtbot)
    c, inset = t.canvas, t.canvas.inset
    t.show_pose(pose(0, 0))
    placed = []
    t.camera_inset_changed.connect(placed.append)
    top_right = inset.geometry()
    # drag it to the lower left of the picture: it lands in the bottom-left corner
    start = inset.rect().center()
    by = QPoint(20 - top_right.left(), c.height())                    # far down and left; the inset stays inside the map
    qtbot.mousePress(inset, Qt.MouseButton.LeftButton, pos=start)
    qtbot.mouseMove(inset, start + by)
    assert inset.dragging and inset.geometry() != top_right          # it follows the mouse while held
    qtbot.mouseRelease(inset, Qt.MouseButton.LeftButton, pos=start + by)
    assert not inset.dragging
    assert inset.corner == "bottom_left" and inset.geometry() == c.inset_spots(inset.width(), inset.height())[2]
    assert placed[-1] == {"shown": True, "camera": "mast", "corner": "bottom_left", "size": "medium"}
    bottom_left = inset.geometry()
    for k in range(5):                                                # a redraw and the robot moving about
        t.show_pose(pose(0.1 * k, 0.0, k))
        c.update()
        assert inset.geometry() == bottom_left
    t.resize(900, 560)                                                # a smaller window: the same corner, re-sized
    t.resize(1180, 640)
    t.resize(900, 560)
    assert inset.corner == "bottom_left"
    assert inset.geometry() == c.inset_spots(inset.width(), inset.height())[2]
    assert inset.width() < bottom_left.width() and c.rect().contains(inset.geometry())


def test_a_press_without_a_drag_leaves_the_inset_where_it_is(qtbot):
    t, _ = camera_tab(qtbot)
    inset = t.canvas.inset
    g, saved = inset.geometry(), []
    t.camera_inset_changed.connect(saved.append)
    qtbot.mouseClick(inset, Qt.MouseButton.LeftButton, pos=inset.rect().center())
    qtbot.mousePress(inset, Qt.MouseButton.LeftButton, pos=inset.rect().center())
    qtbot.mouseMove(inset, inset.rect().center() + QPoint(2, 1))      # a jitter under the drag threshold
    qtbot.mouseRelease(inset, Qt.MouseButton.LeftButton, pos=inset.rect().center() + QPoint(2, 1))
    assert inset.geometry() == g and saved == []


def test_the_menu_sets_the_size_and_the_corner(qtbot):
    t, _ = camera_tab(qtbot)
    c, inset = t.canvas, t.canvas.inset
    widths = {}
    for name in ("small", "medium", "large"):
        next(a for a in inset.menu().actions() if a.text() == f"Size: {name}").trigger()
        assert inset.size_name == name
        widths[name] = inset.width()
        assert c.rect().contains(inset.geometry())
    assert widths["small"] < widths["medium"] < widths["large"]
    assert inset.geometry().right() == c.rect().right() - maptab.INSET_MARGIN        # still top right
    next(a for a in inset.menu().actions() if a.text() == "Corner: bottom right").trigger()
    assert inset.corner == "bottom_right" and inset.geometry() == c.inset_spots(inset.width(), inset.height())[3]
    checked = [a.text() for a in inset.menu().actions() if a.isChecked()]
    assert checked == ["Size: large", "Corner: bottom right"]


def test_place_and_size_survive_a_new_console_with_the_same_settings(qtbot, tmp_path):
    cfg = tmp_path / "cfg"
    settings = Settings("rover", cfg)
    t, _ = camera_tab(qtbot)
    t.camera_inset_changed.connect(lambda v: settings.set("map_camera_inset", v))
    next(a for a in t.canvas.inset.menu().actions() if a.text() == "Size: small").trigger()
    next(a for a in t.canvas.inset.menu().actions() if a.text() == "Corner: top left").trigger()
    saved = Settings("rover", cfg).get("map_camera_inset")
    assert saved == {"shown": True, "camera": "mast", "corner": "top_left", "size": "small"}
    t2, _ = camera_tab(qtbot, camera_inset=saved)
    i2 = t2.canvas.inset
    assert i2.corner == "top_left" and i2.size_name == "small" and i2.isVisible()
    assert i2.geometry() == t.canvas.inset.geometry()
    t3, _ = camera_tab(qtbot, camera_inset={"shown": True, "camera": "mast", "corner": "nowhere", "size": "huge"})
    assert t3.canvas.inset.corner == "top_right" and t3.canvas.inset.size_name == "medium"   # junk falls back


def test_the_inset_turns_translucent_under_the_robot_and_opaque_again_without_moving(qtbot):
    t, _ = camera_tab(qtbot)
    c, inset = t.canvas, t.canvas.inset
    t.show_pose(pose(0, 0))
    g = inset.geometry()
    assert inset.opacity == 1.0 and inset.graphicsEffect() is None
    x, y = under(c, g)
    t.show_pose(pose(x, y))                                           # the robot's marker is under the inset
    assert inset.opacity == maptab.INSET_FADED == 0.35
    assert inset.graphicsEffect().opacity() == pytest.approx(0.35) and inset.geometry() == g
    # just outside the edge, inside the hysteresis band: still translucent
    edge = c.to_map(QPointF(g.left() - maptab.INSET_HYSTERESIS / 2, g.center().y()))
    t.show_pose(pose(*edge))
    assert inset.opacity == 0.35
    far = c.to_map(QPointF(g.left() - maptab.INSET_HYSTERESIS * 2, g.center().y()))
    t.show_pose(pose(*far))                                           # clear of it: opaque again
    assert inset.opacity == 1.0 and inset.graphicsEffect() is None and inset.geometry() == g
    # and once opaque it needs the marker inside the rectangle itself, not the band, to fade again
    t.show_pose(pose(*edge))
    assert inset.opacity == 1.0
    t.show_pose(pose(x, y))
    assert inset.opacity == 0.35


# -- the inset mirrors, shows its age, survives ------------------------------------------------------------------------
def test_the_inset_mirrors_the_state_tabs_view_and_opens_no_stream_of_its_own(qtbot):
    t, mast = camera_tab(qtbot)
    inset = t.canvas.inset
    assert inset.reader is None and inset.source is mast
    mast._on_frame(frame("#336699"), time.time() - 0.4, time.time())
    assert inset.image == mast.image and inset.reader is None
    assert inset.age_s() == pytest.approx(0.4, abs=0.3)


def test_the_inset_paints_the_frame_age(qtbot):
    t, mast = camera_tab(qtbot)
    mast._on_frame(frame("#336699"), time.time() - 3.0, time.time())
    img = t.canvas.inset.grab().toImage()
    # the age tag is the red/amber chip at the top right of the inset: darker than the picture, with text pixels
    assert t.canvas.inset.age_s() > 2.5 and not img.isNull()
    top_right = img.copy(img.width() - 90, 4, 86, 24)
    colours = {top_right.pixelColor(x, y).name() for x in range(top_right.width()) for y in range(top_right.height())}
    assert len(colours) > 4                                  # a chip with text, not a flat picture


def test_the_inset_survives_a_new_map_and_a_tab_switch(qtbot):
    t, mast = camera_tab(qtbot)
    t.show_pose(pose(0, 0, map_id="a"))
    mast._on_frame(frame("#ff0000"), time.time(), time.time())
    t.show_pose(pose(0, 0, map_id="b"))                      # the mapper restarted on another map
    inset = t.canvas.inset
    assert inset.isVisible() and inset.source is mast and inset.image == mast.image
    mast._on_frame(frame("#00ff00"), time.time(), time.time())
    assert inset.image == mast.image
    t.hide()
    t.show()                                                  # the operator was on another tab and came back
    assert inset.isVisible() and inset.source is mast


def test_the_inset_survives_the_mappers_restart_in_the_window(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    from robo.testing import mjpeg_source
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("mast"), fps=20, path=f"/mast-{uuid.uuid4().hex}").start()
    wire.adapter.cameras = {"mast": src.url}
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    try:
        win.show()
        win.show_map_tab(True)
        win.tabs.setCurrentWidget(win.map_tab)
        tab = win.map_tab
        qtbot.waitUntil(lambda: tab.canvas.inset.isVisible() and tab.canvas.inset.image is not None, timeout=10000)
        assert tab.canvas.inset.source is win.state_tab.perception.views["mast"]
        assert src.connections == 1, f"other requests to the camera's port: {src.strays}"
        tab.show_pose(pose(map_id="a"))
        tab.show_pose(pose(map_id="b"))                      # the mapper came back on another map
        tab._header()
        win.tabs.setCurrentWidget(win.state_tab)
        win.tabs.setCurrentWidget(win.map_tab)
        assert tab.canvas.inset.isVisible() and tab.canvas.inset.source is win.state_tab.perception.views["mast"]
        assert src.connections == 1, f"other requests to the camera's port: {src.strays}"
    finally:
        win.shutdown()
        win.deleteLater()
        src.close()


def test_the_window_shows_the_inset_without_a_saved_choice(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    from robo.testing import mjpeg_source
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("mast"), fps=20).start()
    wire.adapter.cameras = {"mast": src.url}
    settings = Settings("rover", tmp_path / "cfg")
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=settings, usb_scanner=UsbScanner(enabled=False))
    try:
        win.show()
        win.show_map_tab(True)
        qtbot.waitUntil(lambda: win.map_tab.camera_box.isChecked(), timeout=10000)
        assert settings.get("map_camera_inset") is None            # shown by default, nothing saved
        win.map_tab.view_range.setValue(1.5)
        assert Settings("rover", tmp_path / "cfg").get("map_view_wedge") == {"shown": True, "range_m": 1.5}
    finally:
        win.shutdown()
        win.deleteLater()
        src.close()


# -- the field of view: the model ---------------------------------------------------------------------------------------
def model_with_pose(**kw) -> MapModel:
    m = MapModel()
    m.apply_pose(pose(**kw))
    return m


def test_the_default_field_of_view_is_the_rovers_54_degrees():
    # 648 x 486 px at f = 632 px (the rover's camera, calibrated in rover-bot): 2 atan(324 / 632)
    assert DEFAULT_CAMERA_FOV_DEG == pytest.approx(math.degrees(2 * math.atan(648 / 2 / 632)), abs=0.5)
    fov, source = model_with_pose().camera_fov({})
    assert fov == 54.0 and "default" in source


def test_the_field_of_view_comes_from_the_cameras_own_model_first():
    m = model_with_pose()
    assert m.camera_fov({"mast_fov_deg": 62})[0] == 62.0 and "description" in m.camera_fov({"mast_fov_deg": 62})[1]
    m.apply_keyframe(pb.Keyframe(id=1, map_id="m", camera=pb.CameraModel(width=648, height=486, fx=632.0, fy=632.0)))
    fov, source = m.camera_fov({"mast_fov_deg": 62})
    assert fov == pytest.approx(54.3, abs=0.1) and "keyframe" in source


def test_the_wedge_starts_at_the_lens_and_points_along_heading_plus_pan():
    m = model_with_pose(x=1.0, y=2.0, yaw=math.pi / 2)
    w = m.view_wedge(GEOM, state(30, None), True)
    assert (w.x, w.y) == pytest.approx((1.0, 2.0 + 0.08))      # the mast is 0.08 m ahead, the robot faces +y
    assert w.yaw == pytest.approx(math.pi / 2 + math.radians(30))   # pan + is to the left
    assert w.reach_m == DEFAULT_VIEW_RANGE_M == 1.0 and w.half_angle == pytest.approx(math.radians(27))
    right = m.view_wedge({**GEOM, "pan_positive": "right"}, state(30, None), True)
    assert right.yaw == pytest.approx(math.pi / 2 - math.radians(30))
    assert m.view_wedge(GEOM, state(30, None), False).yaw == pytest.approx(math.pi / 2)    # no pan: straight ahead
    assert m.view_wedge(GEOM, None, True).yaw == pytest.approx(math.pi / 2)                # no State yet
    assert MapModel().view_wedge(GEOM, None, True) is None                                 # no pose


# -- the field of view: on the canvas ---------------------------------------------------------------------------------
def colour_at(img: np.ndarray, p: QPointF) -> tuple[int, ...]:
    return tuple(int(v) for v in img[int(p.y()), int(p.x()), :3])


@pytest.mark.parametrize("name", ALL)
def test_the_wedge_is_drawn_ahead_of_the_robot_in_every_orientation(qtbot, name):
    t, _ = camera_tab(qtbot)
    t.camera_box.setChecked(False)                             # nothing over the map
    view(t, name, 100.0)
    t.show_pose(pose(0, 0, 0.0))
    t.show_state(state(0, None))
    c = t.canvas
    assert c.wedge is not None
    img = pixels(t)
    background = colour_at(img, c.to_screen(-0.6, 0.0))        # behind the robot
    inside = colour_at(img, c.to_screen(0.08 + 0.6, 0.0))      # 0.6 m down the heading
    beside = colour_at(img, c.to_screen(0.08 + 0.3, 0.7))      # well outside +-27 degrees at 0.3 m ahead
    beyond = colour_at(img, c.to_screen(0.08 + 1.3, 0.0))      # past the reach
    def green(px) -> bool:
        return px[1] > px[2] + 8 and px[1] > px[0] + 4

    assert green(inside) and not green(background), (name, inside, background)               # the wedge's green
    assert not green(beside) and not green(beyond), (name, beside, beyond)
    # panned 90 degrees to the left: the wedge swings with it
    t.show_state(state(90, None))
    img = pixels(t)
    assert green(colour_at(img, c.to_screen(0.08, 0.6)))
    assert not green(colour_at(img, c.to_screen(0.08 + 0.6, 0.0)))


def test_the_wedge_replaces_the_sonar_cone_without_an_echo(qtbot):
    t, _ = camera_tab(qtbot)
    t.show_pose(pose())
    t.show_state(state(0, 999))
    assert t.canvas.cone is None and t.canvas.wedge is not None
    assert any("camera view" in r[1] for r in t.canvas.legend_rows()) and not any("sonar" in r[1] for r in t.canvas.legend_rows())


def test_the_wedge_follows_the_setting_and_the_description(qtbot):
    t, _ = camera_tab(qtbot)
    t.show_pose(pose())
    t.show_state(state(0, None))
    saved = []
    t.view_wedge_changed.connect(saved.append)
    t.view_range.setValue(2.0)
    assert t.canvas.wedge.reach_m == 2.0 and saved[-1] == {"shown": True, "range_m": 2.0}
    t.view_box.setChecked(False)
    assert t.canvas.wedge is None and saved[-1] == {"shown": False, "range_m": 2.0}
    t2, _ = camera_tab(qtbot, view_wedge={"shown": True, "range_m": 0.7})
    assert t2.view_range.value() == 0.7
    t3, _ = camera_tab(qtbot, view_wedge={"range_m": "far"})                  # a bad saved value: the default
    assert t3.view_range.value() == DEFAULT_VIEW_RANGE_M


def test_a_robot_with_no_camera_has_no_wedge(qtbot):
    t = MapTab(description(range_on="pan", mast_fov_deg=0))
    qtbot.addWidget(t)
    t.show_pose(pose())
    t.show_state(state(0, None))
    assert t.canvas.wedge is None


# -- the frame behind a station or a label ------------------------------------------------------------------------------
def click(tab: MapTab, x: float, y: float) -> None:
    tab.canvas.click_at(tab.canvas.to_screen(x, y))


def test_a_clicked_label_opens_its_keyframe_with_the_objects_box(qtbot, tab, keyframe_server):
    feed(tab, FakeSlam(robot="rover", image_base=keyframe_server.base).messages(40.0, T0))
    crate = next(o for o in tab.model.objects.values() if o.label == "crate")
    before = keyframe_server.requests
    wide = tab.side_scroll.horizontalScrollBar().maximum()
    click(tab, crate.x_m, crate.y_m)
    assert tab.canvas.selected == crate.id and tab.frame_panel.isVisible()
    qtbot.waitUntil(lambda: tab.frame_panel.image is not None, timeout=8000)
    assert not tab.frame_panel.box.isEmpty() and not tab.frame_note.isVisible()
    assert tab.frame_panel.image.width() == 640
    first = tab.frame_url
    assert tab.side_scroll.horizontalScrollBar().value() == 0         # the panel never slides sideways
    assert tab.side_scroll.horizontalScrollBar().maximum() == wide    # and the keyframes' long addresses do not widen it
    assert keyframe_server.requests == before + 1
    # the box is on the crate: its orange, not the floor
    r = tab.frame_panel.box
    c = tab.frame_panel.image.pixelColor(int(r.center().x()), int(r.center().y()))
    assert c.red() > c.blue() + 40
    if tab.frame_nav.isVisible():
        tab._step_frame(1)
        assert tab.frame_url != first or len(tab._frames) == 1
        tab._step_frame(-1)
    click(tab, crate.x_m, crate.y_m)                           # again: cached, nothing fetched
    assert keyframe_server.requests <= before + len(crate.keyframe_ids)
    click(tab, -0.8, -0.8)                                     # empty floor clears it
    assert tab.canvas.selected == 0 and not tab.frame_panel.isVisible()


def test_a_clicked_station_opens_its_keyframes(qtbot, tab, keyframe_server):
    feed(tab, FakeSlam(robot="rover", image_base=keyframe_server.base).messages(40.0, T0))
    st = next(s for s in tab.model.stations.values() if tab.model.station_keyframes(s))
    # a spot that is a station and not under an object
    click(tab, st.pose.x_m, st.pose.y_m)
    if tab.canvas.selected:                                    # an object lies on it: the object wins, take another
        pytest.skip("object over the first station")
    assert tab.canvas.selected_station == st.id and "station" in tab.selected_text.text()
    assert tab.frame_panel.isVisible()
    qtbot.waitUntil(lambda: tab.frame_panel.image is not None, timeout=8000)
    assert tab.frame_panel.box.isEmpty()                       # a station has no object to box
    assert tab.frame_nav.isVisible() and "1/" in tab.frame_caption.text()
    tab._step_frame(1)
    assert "2/" in tab.frame_caption.text()


def test_the_frame_fails_soft_when_the_rover_is_off(qtbot, tab, run):
    feed(tab, run)                                             # keyframes at rover.local, which does not answer here
    crate = next(o for o in tab.model.objects.values() if o.label == "crate")
    for kid in crate.keyframe_ids:
        tab.model.keyframes[kid].image_url = f"http://127.0.0.1:9/keyframes/{kid}.jpg"      # nothing listens there
    click(tab, crate.x_m, crate.y_m)
    assert tab.frame_panel.isVisible() and tab.frame_note.text() == "loading the picture"
    qtbot.waitUntil(lambda: "did not answer" in tab.frame_note.text().replace("\n", " "), timeout=8000)
    assert tab.frame_panel.image is None and tab.frame_note.isVisible()
    assert tab.selected_text.text()                            # the object's description is still there


def test_an_object_in_no_received_keyframe_says_so(tab, run):
    feed(tab, run)
    crate = next(o for o in tab.model.objects.values() if o.label == "crate")
    tab.model.keyframes.clear()
    click(tab, crate.x_m, crate.y_m)
    assert not tab.frame_panel.isVisible() and "no keyframe of it received" in tab.frame_note.text()


def test_a_missing_picture_reports_the_http_status(qtbot, tab, keyframe_server):
    feed(tab, FakeSlam(robot="rover", image_base=keyframe_server.base).messages(40.0, T0))
    crate = next(o for o in tab.model.objects.values() if o.label == "crate")
    for kid in crate.keyframe_ids:
        tab.model.keyframes[kid].image_url = f"{keyframe_server.base}/nothing-here/{kid}.jpg"
    click(tab, crate.x_m, crate.y_m)
    qtbot.waitUntil(lambda: "HTTP 404" in tab.frame_note.text().replace("\n", " "), timeout=8000)


def test_a_new_map_clears_the_selected_frame(qtbot, tab, keyframe_server):
    feed(tab, FakeSlam(robot="rover", image_base=keyframe_server.base).messages(40.0, T0))
    crate = next(o for o in tab.model.objects.values() if o.label == "crate")
    click(tab, crate.x_m, crate.y_m)
    assert tab.frame_panel.isVisible()
    tab.show_pose(pose(map_id="another"))
    assert not tab.frame_panel.isVisible() and tab.canvas.selected == 0 and tab.canvas.selected_station == 0


# keep the unused imports honest
_ = (QColor, QImage, QPoint, QRect, Qt, mapmodel)
