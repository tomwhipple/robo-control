"""The Map tab against the fake publisher (robo/testing/slam_fake.py): what it shows, when it shows, what it redraws."""
from __future__ import annotations

import os
import time
import uuid

import numpy as np
import pytest
from PyQt6.QtCore import QEvent, QPoint, QPointF, QSize, Qt
from PyQt6.QtGui import QColor, QImage
from PyQt6.QtWidgets import QApplication

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import slam
from robo.console.camera import CameraView
from robo.console.settings import Settings
from robo.console.tabs.map import MapTab
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_pad import FakePadBackend
from robo.testing import mjpeg_source
from robo.testing.slam_fake import MAP_ID, OBJECTS, FakeSlam
from robo.testing.wire import Wire
from tests.test_schematic import description, state

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)
T0 = 1_700_000_000_000_000_000
OCC = slam.layer_spec("occupancy")


@pytest.fixture(scope="module")
def run():
    return FakeSlam(robot="rover").messages(40.0, T0)


def feed(tab: MapTab, msgs) -> None:
    for _, msg, _ in msgs:
        {pb.PoseEstimate: tab.show_pose, pb.MapTiles: tab.show_tiles, pb.MapStations: tab.show_stations,
         pb.Keyframe: tab.show_keyframe, pb.MapObjects: tab.show_objects}[type(msg)](msg)


@pytest.fixture
def tab(qtbot):
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08))
    qtbot.addWidget(t)
    t.resize(1180, 640)
    t.show()
    return t


def noise(seed: int) -> np.ndarray:
    return np.random.default_rng(seed).integers(-100, 100, (64, 64)).astype(np.int8)


def tile_msg(revision, base, tiles, full=False, map_id=MAP_ID):
    return slam.tile_messages(map_id, revision, base, [(tx, ty, "occupancy", c) for tx, ty, c in tiles], [OCC],
                              full=full)[0]


def pixels(tab: MapTab) -> np.ndarray:
    img = tab.canvas.grab().toImage().convertToFormat(QImage.Format.Format_RGBA8888)
    return np.frombuffer(img.constBits().asstring(img.sizeInBytes()), dtype=np.uint8).reshape(
        img.height(), img.width(), 4).copy()


# -- what it draws ----------------------------------------------------------------------------------------
def test_the_fake_room_is_drawn_with_its_path_and_objects(tab, run):
    feed(tab, run)
    px = pixels(tab)
    bg = px[2, px.shape[1] - 3]
    assert (np.abs(px.astype(int) - bg.astype(int)).sum(axis=2) > 40).mean() > 0.12      # the room fills the picture
    assert len(tab.model.stations) == 7 and len(tab.model.objects) == len(OBJECTS)
    assert tab.model.path()[0] == pytest.approx((1.2, 0.0))
    assert tab.canvas.atlas.image is not None


def test_nothing_shows_until_something_is_published(tab):
    assert not tab.model.has_data
    assert tab.state_pill.text() == "NO POSE"


def test_the_robot_is_drawn_where_the_pose_says(tab, run):
    feed(tab, [m for m in run if isinstance(m[1], pb.MapTiles)][:1])
    tab.canvas.auto_fit = False
    tab.canvas.scale, tab.canvas.centre = 100.0, (0.0, 0.0)
    tab.view_box.setChecked(False)                  # the field-of-view wedge reaches a metre out: not the robot's own mark
    before = pixels(tab)
    tab.show_pose(pb.PoseEstimate(map_id=MAP_ID, map_pose=pb.Pose2D(x_m=0.5, y_m=0.25, yaw_rad=0.0),
                                  covariance=[0.0025, 0, 0, 0, 0.0025, 0, 0, 0, 0.01]))
    after = pixels(tab)
    c = tab.canvas.to_screen(0.5, 0.25)
    changed = np.argwhere(np.abs(after.astype(int) - before.astype(int)).sum(axis=2) > 60)
    assert len(changed) > 200
    assert abs(changed[:, 1].mean() - c.x()) < 8 and abs(changed[:, 0].mean() - c.y()) < 8


def test_the_sonar_cone_follows_the_pan(tab):
    tab.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D()))
    tab.show_state(state(0, 150))
    straight = tab.canvas.cone
    tab.show_state(state(40, 150))
    assert tab.canvas.cone.yaw == pytest.approx(np.radians(40)) and straight.yaw == 0.0


def test_a_correction_that_moves_the_stations_redraws_the_path(tab, run):
    feed(tab, run)
    tab.canvas.auto_fit = False
    stations = [m for _, m, _ in run if isinstance(m, pb.MapStations)][-1]
    before, path = pixels(tab), tab.model.path()
    moved = pb.MapStations()
    moved.CopyFrom(stations)
    moved.revision = stations.revision + 1
    for s in moved.stations:
        s.pose.x_m += 0.15 * s.id
        s.pose.y_m -= 0.05 * s.id
    tab.show_stations(moved)
    assert tab.model.path() != path
    assert tab.model.path()[3] == pytest.approx((path[3][0] + 0.6, path[3][1] - 0.2), abs=1e-5)
    assert np.abs(pixels(tab).astype(int) - before.astype(int)).sum() > 0
    tab.show_stations(stations)                       # the older snapshot arriving late changes nothing
    assert tab.model.path()[3][0] == pytest.approx(path[3][0] + 0.6, abs=1e-5)


def test_tiles_out_of_order_and_an_old_revision_do_not_undo_the_newer(tab):
    a, b = noise(1), noise(2)
    tab.show_tiles(tile_msg(1, 0, [(0, 0, noise(0)), (1, 0, noise(0))], full=True))
    tab.show_tiles(tile_msg(3, 2, [(0, 0, b)]))                  # revision 3 first
    tab.show_tiles(tile_msg(2, 1, [(0, 0, a), (1, 0, a)]))       # then 2: its tile (0, 0) is old, (1, 0) is new
    assert np.array_equal(tab.model.tiles[("occupancy", 0, 0)][1], b)
    assert np.array_equal(tab.model.tiles[("occupancy", 1, 0)][1], a)
    # and the picture has the newer tile: compare the atlas to what the model paints for it
    want = tab.model.tile_rgba(0, 0, tab.canvas.layers)
    atlas = tab.canvas.atlas
    got = atlas.image.copy((0 - atlas.tx0) * 64, (atlas.ty1 - 0) * 64, 64, 64)
    got = np.frombuffer(got.constBits().asstring(got.sizeInBytes()), dtype=np.uint8).reshape(64, 64, 4)
    assert np.array_equal(got, want)


def test_only_a_changed_tile_is_painted_again_and_a_pose_paints_none(tab, run):
    tiles = [m for _, m, _ in run if isinstance(m, pb.MapTiles)]
    full = next(m for m in tiles if m.full)
    tab.show_tiles(full)
    painted = tab.canvas.atlas.painted
    assert painted >= 4
    for _, msg, _ in [m for m in run if isinstance(m[1], pb.PoseEstimate)][:60]:
        tab.show_pose(msg)
    assert tab.canvas.atlas.painted == painted
    tab.show_tiles(tile_msg(full.revision + 1, full.revision, [(0, 0, noise(7))]))
    assert tab.canvas.atlas.painted == painted + 1
    tab.show_tiles(tile_msg(full.revision + 1, full.revision, [(0, 0, noise(7))]))      # the same again
    assert tab.canvas.atlas.painted == painted + 1


def test_the_atlas_grows_when_the_map_does(tab):
    tab.show_tiles(tile_msg(1, 0, [(0, 0, noise(1))], full=True))
    first = (tab.canvas.atlas.cols, tab.canvas.atlas.rows)
    tab.show_tiles(tile_msg(2, 1, [(-4, 3, noise(2))]))
    assert tab.canvas.atlas.cols > first[0] and tab.canvas.atlas.rows > first[1]
    assert np.array_equal(tab.model.tiles[("occupancy", 0, 0)][1], noise(1))
    assert tab.model.tile_rgba(-4, 3, tab.canvas.layers) is not None


def test_layer_toggles_change_the_picture(tab, run):
    feed(tab, run)
    base = pixels(tab)
    tab.layer_boxes["surface_gain"].setChecked(True)
    gain = pixels(tab)
    assert np.abs(gain.astype(int) - base.astype(int)).sum() > 0
    tab.layer_boxes["seen"].setChecked(True)
    assert np.abs(pixels(tab).astype(int) - gain.astype(int)).sum() > 0
    tab.layer_boxes["surface_gain"].setChecked(False)
    tab.layer_boxes["seen"].setChecked(False)
    assert np.array_equal(pixels(tab), base)
    tab.layer_boxes["occupancy"].setChecked(False)
    assert tab.canvas.layers == frozenset({"stuck", "off_limits"})


def test_a_click_on_an_object_shows_label_confidence_and_keyframe(tab, run):
    feed(tab, run)
    crate = next(o for o in tab.model.objects.values() if o.label == "crate")
    tab.canvas.click_at(tab.canvas.to_screen(crate.x_m, crate.y_m))
    text = tab.selected_text.text()
    assert "crate" in text and "93%" in text and f"keyframe {crate.keyframe_ids[0]}" in text
    assert tab.canvas.selected == crate.id
    tab.canvas.click_at(QPointF(3, 3))                  # on nothing
    assert tab.canvas.selected == 0 and "click an object" in tab.selected_text.text()


def test_pan_zoom_and_follow(qtbot, tab, run):
    feed(tab, run)
    c = tab.canvas
    s0, c0 = c.scale, c.centre
    mid = QPointF(c.width() / 2, c.height() / 2)
    at = c.to_map(mid)
    c.zoom_at(2.0, mid)
    assert c.scale == pytest.approx(2 * s0) and c.to_map(mid) == pytest.approx(at)
    tab.follow_box.setChecked(True)
    assert c.follow and not c.auto_fit
    tab.show_pose(pb.PoseEstimate(map_id=MAP_ID, map_pose=pb.Pose2D(x_m=2.2, y_m=1.1)))
    assert c.centre == pytest.approx((2.2, 1.1))
    end = mid.toPoint() + QPoint(40, 0)
    qtbot.mousePress(c, Qt.MouseButton.LeftButton, pos=mid.toPoint())
    qtbot.mouseMove(c, end)
    qtbot.mouseRelease(c, Qt.MouseButton.LeftButton, pos=end)
    assert not c.follow and not tab.follow_box.isChecked()          # dragging the view lets go of the robot
    assert c.centre[1] < 1.1             # (the default view has map +y to the right, so a drag right moves the centre's y)
    tab.fit_button.click()
    assert c.auto_fit and c.scale == pytest.approx(s0, rel=0.3)


# -- the header -------------------------------------------------------------------------------------------
def test_the_header_shows_the_pose_state_and_its_flags(tab):
    def pose(flags, st):
        return pb.PoseEstimate(map_id="m", state=st, flags=flags, map_pose=pb.Pose2D(x_m=1.0, y_m=-2.0, yaw_rad=1.5708),
                               sources=["wheels", "camera"])
    tab.show_pose(pose([], pb.POSE_TRACKING))
    assert tab.state_pill.text() == "TRACKING"
    assert all(not p.styleSheet().count("background:#") or "transparent" in p.styleSheet()
               for p in tab.flag_pills.values())
    assert "x +1.00 m" in tab.pose_text.text() and "y -2.00 m" in tab.pose_text.text() \
           and "heading +90 deg" in tab.pose_text.text()
    assert "wheels+camera" in tab.info_text.text()
    tab.show_pose(pose(["STUCK", "SLIP", "VISION_LOST"], pb.POSE_STUCK))
    assert tab.state_pill.text() == "STUCK"
    lit = {f for f, p in tab.flag_pills.items() if "transparent" not in p.styleSheet()}
    assert lit == {"STUCK", "SLIP", "VISION_LOST"}
    tab.show_pose(pose(["TILTED"], pb.POSE_TRACKING))
    assert tab.state_pill.text() == "TRACKING"
    assert {f for f, p in tab.flag_pills.items() if "transparent" not in p.styleSheet()} == {"TILTED"}
    tab.show_pose(pose(["LOST"], pb.POSE_LOST))
    assert tab.state_pill.text() == "LOST"
    assert {f for f, p in tab.flag_pills.items() if "transparent" not in p.styleSheet()} == {"LOST"}


def test_a_pose_that_stops_arriving_is_marked_stale(qtbot):
    now = [100.0]
    t = MapTab(description(), clock=lambda: now[0])
    qtbot.addWidget(t)
    t.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(), state=pb.POSE_TRACKING, flags=["SLIP"]))
    t.tick()
    assert t.state_pill.text() == "TRACKING"
    now[0] += 5
    t.tick()
    assert t.state_pill.text() == "STALE"
    assert all("transparent" in p.styleSheet() for p in t.flag_pills.values())


def test_a_gap_asks_for_the_whole_map_once_in_a_while(qtbot):
    now = [100.0]
    t = MapTab(description(), clock=lambda: now[0])
    qtbot.addWidget(t)
    asked = []
    t.full_requested.connect(lambda: asked.append(now[0]))
    t.show_tiles(tile_msg(5, 4, [(0, 0, noise(1))]))
    t.show_tiles(tile_msg(9, 8, [(0, 0, noise(2))]))
    assert asked == [100.0]
    now[0] += 11
    t.show_tiles(tile_msg(12, 11, [(0, 0, noise(3))]))
    assert asked == [100.0, 111.0]
    t.show_tiles(tile_msg(20, 0, [(0, 0, noise(4))], full=True))
    assert not t.model.needs_full


def test_the_lab_pose_draws_once_related_to_the_map(tab, run):
    feed(tab, run)
    tab.set_simulated(True)
    tab.show_lab_pose(pb.LabPose(x_m=5.0, y_m=5.0, yaw_deg=10.0))
    assert "twin" in tab.lab_text.text() and "not on the map" in tab.lab_text.text()
    assert tab.align_button.isEnabled() and tab.model.lab_in_map() is None
    before = pixels(tab)
    tab.align_button.click()
    assert tab.model.lab_in_map() is not None and "not on the map" not in tab.lab_text.text()
    assert np.abs(pixels(tab).astype(int) - before.astype(int)).sum() > 0


def test_a_new_map_clears_the_picture(tab, run):
    feed(tab, run)
    tab.show_pose(pb.PoseEstimate(map_id="another", map_pose=pb.Pose2D()))
    assert not tab.model.tiles and tab.canvas.atlas.image is None and not tab.model.stations


@pytest.mark.parametrize("size", [(1180, 640), (2400, 1250)])
def test_it_paints_at_the_smallest_and_the_largest_size(qtbot, run, size):
    t = MapTab(description(range_on="pan", pan_zero_deg=0))
    qtbot.addWidget(t)
    t.resize(*size)
    t.show()
    feed(t, run)
    t.show_state(state(20, 120))
    t.show_lab_pose(pb.LabPose(x_m=1, y_m=1))
    t.align_button.click()
    px = pixels(t)
    assert px.shape[1] > 400 and (np.abs(px.astype(int) - px[2, -3].astype(int)).sum(axis=2) > 40).mean() > 0.05
    # the header's text and the side panel are not cut off
    for label in (t.pose_text, t.info_text):
        assert label.fontMetrics().horizontalAdvance(label.text()) <= label.width()
    assert t.canvas.width() >= 360 and t.canvas.height() >= 300


# -- the camera inset ------------------------------------------------------------------------------------
def frame(colour, w=320, h=240) -> QImage:
    img = QImage(w, h, QImage.Format.Format_RGB32)
    img.fill(QColor(colour))
    return img


def test_the_camera_inset_mirrors_a_camera_and_can_be_turned_off_and_on(qtbot, tab, run):
    feed(tab, run)
    mast, side = CameraView("mast"), CameraView("overview")
    qtbot.addWidget(mast)
    qtbot.addWidget(side)
    tab.set_cameras({"overview": side, "mast": mast})
    inset = tab.canvas.inset
    assert tab.camera_box.isEnabled() and tab.camera_box.isChecked() and inset.isVisible()    # on by default (#125)
    tab.camera_box.setChecked(False)
    assert not inset.isVisible()
    assert tab.camera_combo.currentText() == "mast"               # the mast first, as on the State tab
    saved = []
    tab.camera_inset_changed.connect(saved.append)
    mast._on_frame(frame("#ff0000"), time.time(), time.time())
    tab.camera_box.setChecked(True)
    assert inset.isVisible() and inset.image is mast.image and inset.name == "mast"
    assert saved[-1] == {"shown": True, "camera": "mast"}
    # the top-right corner, within its share of the picture, clear of the legend and the scale bar at the bottom
    g, c = inset.geometry(), tab.canvas.rect()
    assert g.right() == c.right() - 10 and g.top() == 10
    assert g.width() <= c.width() * 0.32 + 1 and g.height() <= c.height() * 0.45 + 1
    assert g.width() / g.height() == pytest.approx(4 / 3, abs=0.02)
    later = frame("#00ff00")
    mast._on_frame(later, time.time(), time.time())
    assert inset.image == later                                   # a frame reaches the inset as it arrives
    tab.camera_combo.setCurrentText("overview")
    assert inset.name == "overview" and inset.image is None and saved[-1]["camera"] == "overview"
    mast._on_frame(frame("#0000ff"), time.time(), time.time())
    assert inset.image is None                                    # the camera it no longer shows reaches it no more
    side._on_frame(frame("#ffffff", 640, 360), time.time(), time.time())
    assert inset.geometry().width() / inset.geometry().height() == pytest.approx(16 / 9, abs=0.02)
    tab.camera_box.setChecked(False)
    assert not inset.isVisible() and saved[-1] == {"shown": False, "camera": "overview"}


def test_a_drag_or_click_on_the_inset_leaves_the_map_alone(qtbot, tab, run):
    feed(tab, run)
    mast = CameraView("mast")
    qtbot.addWidget(mast)
    tab.set_cameras({"mast": mast})
    tab.camera_box.setChecked(True)
    inset, canvas = tab.canvas.inset, tab.canvas
    before = canvas.centre
    assert canvas.childAt(inset.geometry().center()) is inset
    centre = inset.rect().center()
    qtbot.mousePress(inset, Qt.MouseButton.LeftButton, pos=centre)
    qtbot.mouseMove(inset, centre + QPoint(-40, 30))
    qtbot.mouseRelease(inset, Qt.MouseButton.LeftButton, pos=centre + QPoint(-40, 30))
    assert canvas.centre == before and canvas.auto_fit
    qtbot.mouseClick(inset, Qt.MouseButton.LeftButton, pos=centre)
    assert canvas.selected == 0
    # the same drag beside the inset pans the map
    qtbot.mousePress(canvas, Qt.MouseButton.LeftButton, pos=QPoint(200, 300))
    qtbot.mouseMove(canvas, QPoint(260, 330))
    qtbot.mouseRelease(canvas, Qt.MouseButton.LeftButton, pos=QPoint(260, 330))
    assert canvas.centre != before


def test_without_cameras_the_inset_cannot_be_turned_on(tab):
    tab.set_cameras({})
    assert not tab.camera_box.isEnabled() and not tab.camera_combo.isEnabled()
    assert "no cameras" in tab.camera_box.toolTip()
    tab.camera_box.setChecked(True)
    assert not tab.canvas.inset.isVisible()


def test_the_inset_shows_a_live_stream_without_a_second_connection(qtbot, tab):
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("mast"), fps=20, path=f"/mast-{uuid.uuid4().hex}").start()
    view = CameraView("mast")
    qtbot.addWidget(view)
    try:
        view.set_url(src.url)
        tab.set_cameras({"mast": view})
        tab.camera_box.setChecked(True)
        qtbot.waitUntil(lambda: tab.canvas.inset.image is not None, timeout=10000)
        first = tab.canvas.inset.image
        qtbot.waitUntil(lambda: tab.canvas.inset.image is not first, timeout=5000)
        assert tab.canvas.inset.status == "live"
        assert src.connections == 1, f"other requests to the camera's port: {src.strays}"
    finally:
        view.close_stream()
        src.close()


# -- the picture of the object under the mouse -------------------------------------------------------------
@pytest.fixture(scope="module")
def keyframe_server():
    from robo.testing.keyframe_server import KeyframeServer
    srv = KeyframeServer().start()
    yield srv
    srv.close()


def test_the_fake_keyframes_show_the_objects_where_the_camera_puts_them(keyframe_server):
    import urllib.request

    from robo.console.mapmodel import project
    msgs = FakeSlam(robot="rover", image_base=keyframe_server.base).messages(40.0, T0)
    kfs = {m.id: m for _, m, _ in msgs if isinstance(m, pb.Keyframe)}
    crate = next(o for _, m, _ in msgs if isinstance(m, pb.MapObjects) for o in m.objects if o.label == "crate")
    kf = next(kfs[k] for k in crate.keyframe_ids
              if (q := project(kfs[k], crate.x_m, crate.y_m, 0.1)) and 0 < q[0] < 640 and 0 < q[1] < 480)
    img = QImage.fromData(urllib.request.urlopen(kf.image_url, timeout=5).read())
    u, v = project(kf, crate.x_m, crate.y_m, 0.1)
    c = img.pixelColor(int(u), int(v))
    assert c.red() > c.blue() + 60                       # the crate's orange, not the floor or the wall


def hover(tab: MapTab, x: float, y: float) -> None:
    tab.canvas.hover_at(tab.canvas.to_screen(x, y))


def test_the_mouse_over_an_object_shows_its_picture(qtbot, tab, keyframe_server):
    feed(tab, FakeSlam(robot="rover", image_base=keyframe_server.base).messages(40.0, T0))
    crate = next(o for o in tab.model.objects.values() if o.label == "crate")
    before = keyframe_server.requests
    hover(tab, crate.x_m, crate.y_m)
    peek = tab.peek
    assert tab.canvas.hovered == crate.id and peek.isVisible() and peek.object.id == crate.id
    qtbot.waitUntil(lambda: peek.image is not None, timeout=8000)
    assert peek.note == "" and not peek.crop.isEmpty() and not peek.box.isEmpty()
    assert peek.crop.contains(peek.box.center())
    assert keyframe_server.requests == before + 1
    g, c = peek.geometry(), tab.canvas.rect()
    assert c.contains(g)                                 # beside the mouse, inside the map
    hover(tab, crate.x_m + 0.01, crate.y_m)               # moving over it again fetches nothing more
    assert keyframe_server.requests == before + 1 and peek.image is not None
    hover(tab, -0.8, -0.8)                                # an empty corner of the room
    assert tab.canvas.hovered == 0 and not peek.isVisible()
    tab.mark_button.setEnabled(True)
    tab.canvas.set_marking(True)                          # marking: the mouse draws rectangles, no pictures
    hover(tab, crate.x_m, crate.y_m)
    assert not peek.isVisible()


def test_an_object_without_a_picture_says_why(qtbot, tab, run):
    feed(tab, run)                                        # keyframes at rover.local: not fetched here
    crate = next(o for o in tab.model.objects.values() if o.label == "crate")
    for kid in crate.keyframe_ids:
        kf = tab.model.keyframes[kid]
        kf.image_url = f"http://127.0.0.1:9/keyframes/{kid}.jpg"     # nothing listens there
    hover(tab, crate.x_m, crate.y_m)
    assert tab.peek.isVisible() and tab.peek.note == "loading the picture"
    qtbot.waitUntil(lambda: tab.peek.note.startswith("no picture: could not fetch"), timeout=8000)
    tab.model.keyframes.clear()
    hover(tab, crate.x_m, crate.y_m)
    assert tab.peek.note == "no picture: no keyframe of it received"


# -- in the window ----------------------------------------------------------------------------------------
@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


@pytest.fixture
def console(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    qtbot.waitUntil(lambda: win._state is not None, timeout=8000)
    yield win
    win.shutdown()
    win.deleteLater()


@pytest.fixture
def console_no_mapper(qtbot, wire, tmp_path, monkeypatch):
    """A console for a robot whose description says it has no mapper (`"mapper": false`)."""
    wire.description.raw["mapper"] = False
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    qtbot.waitUntil(lambda: win._state is not None, timeout=8000)
    yield win
    win.shutdown()
    win.deleteLater()


def test_the_tab_is_there_from_the_start_for_a_robot_with_a_mapper(console):
    assert console.tabs.indexOf(console.map_tab) == 1 and console.tabs.tabText(1) == "Map"


def test_the_tab_appears_when_the_robot_publishes_a_pose_or_a_map(qtbot, wire, console_no_mapper):
    console = console_no_mapper
    assert console.tabs.indexOf(console.map_tab) < 0
    rid = wire.description.id
    msgs = FakeSlam(robot=rid).messages(8.0, T0)
    first_pose = next(m for _, m, _ in msgs if isinstance(m, pb.PoseEstimate))
    wire.adapter_bus.publish(busmod.pose_key(rid), first_pose)
    qtbot.waitUntil(lambda: console.tabs.indexOf(console.map_tab) == 1, timeout=5000)
    assert console.tabs.tabText(1) == "Map"
    for key, msg, _ in msgs:
        if not isinstance(msg, pb.PoseEstimate):
            msg.header.Clear()
            wire.adapter_bus.publish(key, msg)
    qtbot.waitUntil(lambda: console.map_tab.model.revision > 0 and bool(console.map_tab.model.stations), timeout=5000)
    assert console.map_tab.model.map_id == MAP_ID


def test_a_robot_that_publishes_only_a_map_gets_the_tab_too(qtbot, wire, console_no_mapper):
    console = console_no_mapper
    assert console.tabs.indexOf(console.map_tab) < 0
    rid = wire.description.id
    tiles = next(m for _, m, _ in FakeSlam(robot=rid).messages(8.0, T0) if isinstance(m, pb.MapTiles))
    tiles.header.Clear()
    wire.adapter_bus.publish(busmod.map_tiles_key(rid), tiles)
    qtbot.waitUntil(lambda: console.tabs.indexOf(console.map_tab) >= 0, timeout=5000)


def test_the_lab_pose_and_the_state_reach_the_tab(qtbot, wire, console):
    rid = wire.description.id
    wire.adapter_bus.publish(busmod.lab_pose_key(rid), pb.LabPose(robot_id=rid, x_m=1.5, y_m=2.5, yaw_deg=30.0))
    qtbot.waitUntil(lambda: console.map_tab.model.lab is not None, timeout=5000)
    assert console.map_tab.model.lab.x_m == 1.5
    assert console.map_tab._state is not None               # the adapter's State, for the sonar cone


def test_a_gap_fetches_the_whole_map_from_the_robot(qtbot, wire, console):
    rid = wire.description.id
    fake = FakeSlam(robot=rid)
    msgs = fake.messages(12.0, T0)
    full = [m for _, m, _ in msgs if isinstance(m, pb.MapTiles) and m.full]
    assert full
    last_full = pb.MapTiles()
    last_full.CopyFrom(full[-1])
    last_full.revision = full[-1].revision + 5                         # the robot is at revision +5 by now
    wire.adapter_bus.serve(busmod.map_tiles_key(rid), lambda req: [last_full], pb.MapRequest)
    time.sleep(1.0)                                                    # the queryable reaches the console's session
    delta = pb.MapTiles()
    delta.CopyFrom(last_full)
    delta.full, delta.base_revision, delta.revision = False, last_full.revision - 1, last_full.revision
    del delta.tiles[1:]
    delta.header.Clear()
    wire.adapter_bus.publish(busmod.map_tiles_key(rid), delta)         # the console missed revisions: it asks
    qtbot.waitUntil(lambda: not console.map_tab.model.needs_full and bool(console.map_tab.model.tiles), timeout=8000)
    assert len(console.map_tab.model.tile_keys()) >= 3 and console.map_tab.model.revision == last_full.revision


def settled_minimum(qtbot, win: ConsoleWindow) -> QSize:
    """The window's minimum once its layout has caught up with its tabs. The first states fill the State tab, which then
    needs a little more height; the window raises its minimum on the LayoutRequest that follows (`_fit_minimum`), and
    under load that request can still be queued when the first state is in."""
    seen: list[QSize] = []

    def steady() -> bool:
        QApplication.sendPostedEvents(None, QEvent.Type.LayoutRequest.value)
        seen.append(win.minimumSize())
        return len(seen) > 1 and seen[-1] == seen[-2]
    qtbot.waitUntil(steady, timeout=5000)
    return seen[-1]


def test_the_tab_does_not_raise_the_windows_minimum_size(qtbot, console):
    """The window is never smaller than its biggest tab needs (`_fit_minimum`); the Map tab fits where the others do."""
    before = settled_minimum(qtbot, console)
    console.show_map_tab(True)
    qtbot.wait(100)
    console.tabs.setCurrentWidget(console.map_tab)
    qtbot.wait(100)
    after = settled_minimum(qtbot, console)
    assert after == before, (before, after, console.map_tab.minimumSizeHint())


def test_the_robots_cameras_reach_the_inset_and_the_choice_is_kept(qtbot, wire, tmp_path, monkeypatch):
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("overview"), fps=20, path=f"/overview-{uuid.uuid4().hex}").start()
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    settings = Settings("rover", tmp_path / "cfg")
    settings.set("map_camera_inset", {"shown": True, "camera": "overview"})
    wire.adapter.cameras = {"mast": "http://127.0.0.1:9/none", "overview": src.url}
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=settings, usb_scanner=UsbScanner(enabled=False))
    try:
        win.show()
        win.show_map_tab(True)
        win.tabs.setCurrentWidget(win.map_tab)
        tab = win.map_tab
        qtbot.waitUntil(lambda: tab.camera_combo.count() == 2, timeout=8000)
        assert tab.camera_box.isChecked() and tab.camera_combo.currentText() == "overview"
        qtbot.waitUntil(lambda: tab.canvas.inset.image is not None, timeout=10000)
        assert tab.canvas.inset.isVisible() and tab.canvas.inset.name == "overview"
        assert tab.canvas.inset.source is win.state_tab.perception.views["overview"]
        # the State tab's stream, shown twice
        assert src.connections == 1, f"other requests to the camera's port: {src.strays}"
        tab.camera_combo.setCurrentText("mast")
        tab.camera_box.setChecked(False)
        assert Settings("rover", tmp_path / "cfg").get("map_camera_inset") == {"shown": False, "camera": "mast"}
    finally:
        win.shutdown()
        win.deleteLater()
        src.close()


def test_the_map_orientation_is_kept_per_robot(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))

    def window(settings):
        return ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                             settings=settings, usb_scanner=UsbScanner(enabled=False))

    win = window(Settings("rover", tmp_path / "cfg"))
    try:
        assert win.map_tab.canvas.orientation == "down"                 # the default
        win.map_tab.orientation_combo.setCurrentIndex(win.map_tab.orientation_combo.findData("left"))
        assert Settings("rover", tmp_path / "cfg").get("map_orientation") == "left"
    finally:
        win.shutdown()
        win.deleteLater()
    win = window(Settings("rover", tmp_path / "cfg"))
    try:
        assert win.map_tab.canvas.orientation == "left" and win.map_tab.orientation_combo.currentData() == "left"
    finally:
        win.shutdown()
        win.deleteLater()
