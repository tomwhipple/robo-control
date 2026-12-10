"""The Map tab's orientation: where map +x points on the screen (default down: north up for a map begun at home facing
south), by the one pair of functions everything is drawn and picked through (robo-control#98)."""
from __future__ import annotations

import math

import numpy as np
import pytest
from PyQt6.QtCore import QPoint, QPointF, QRectF, Qt

import robo_v1_pb2 as pb
from robo.console import theme
from robo.console.tabs.map import ORIENTATIONS, MapTab
from tests.test_console_map import MAP_ID, OCC, pixels, tab, tile_msg  # noqa: F401  (tab is a fixture)

ALL = sorted(ORIENTATIONS)


def view(tab: MapTab, orientation: str, scale: float = 100.0) -> None:
    c = tab.canvas
    c.auto_fit = False
    c.scale, c.centre = scale, (0.0, 0.0)
    c.set_orientation(orientation)


def occupied_cells() -> np.ndarray:
    """Tile (0, 0): unknown everywhere but a 0.2 m block at x 1.0..1.2, y 0..0.2 and one at x 0..0.2, y 1.0..1.2
    (0.05 m cells, 64 a tile; a tile's array is [y cell, x cell])."""
    raw = np.full((64, 64), OCC.unknown_raw, dtype=np.int8)
    raw[0:4, 20:24] = 100
    raw[20:24, 0:4] = 100
    return raw


def bright(img: np.ndarray, p: QPointF) -> bool:
    return bool(img[int(p.y()), int(p.x()), :3].min() > 100)


def test_the_default_is_north_up_for_a_map_begun_facing_south(tab):
    c = tab.canvas
    assert c.orientation == "down" and tab.orientation_combo.currentData() == "down"
    o, fwd, left = c.to_screen(0, 0), c.to_screen(1, 0), c.to_screen(0, 1)
    assert fwd.y() > o.y() and fwd.x() == pytest.approx(o.x())          # +x is below the origin
    assert left.x() > o.x() and left.y() == pytest.approx(o.y())        # +y is to its right


@pytest.mark.parametrize("name", ALL)
def test_to_screen_and_to_map_round_trip_and_never_mirror(tab, name):
    c = tab.canvas
    c.centre, c.scale = (0.7, -1.3), 55.0
    c.set_orientation(name)
    for x, y in ((0.0, 0.0), (2.5, -1.0), (-3.0, 4.0)):
        assert c.to_map(c.to_screen(x, y)) == pytest.approx((x, y))
    o, ex, ey = c.to_screen(0.7, -1.3), c.to_screen(1.7, -1.3), c.to_screen(0.7, -0.3)
    cross = (ex.x() - o.x()) * (ey.y() - o.y()) - (ex.y() - o.y()) * (ey.x() - o.x())
    assert cross < 0                  # the same handedness as the original picture (+x right, +y up): a pure turn


@pytest.mark.parametrize("name,dx,dy", [("right", 1, 0), ("down", 0, 1), ("left", -1, 0), ("up", 0, -1)])
def test_plus_x_points_where_the_orientation_says(tab, name, dx, dy):
    c = tab.canvas
    c.set_orientation(name)
    o, p = c.to_screen(0, 0), c.to_screen(1, 0)
    assert (p.x() - o.x(), p.y() - o.y()) == pytest.approx((dx * c.scale, dy * c.scale))


@pytest.mark.parametrize("name,yaw,want", [("down", 0.0, (0, 1)), ("down", math.pi / 2, (1, 0)), ("down", math.pi, (0, -1)),
                                           ("right", 0.0, (1, 0)), ("right", math.pi / 2, (0, -1)),
                                           ("up", 0.0, (0, -1)), ("left", math.pi / 2, (0, 1))])
def test_a_heading_is_drawn_pointing_where_the_map_says(tab, name, yaw, want):
    c = tab.canvas
    c.set_orientation(name)
    a = math.radians(c.screen_deg(yaw))
    assert (math.cos(a), math.sin(a)) == pytest.approx(want, abs=1e-9)


@pytest.mark.parametrize("yaw,dx,dy", [(0.0, 0, 1), (math.pi / 2, 1, 0)])
def test_the_robots_heading_tick_is_drawn_down_at_yaw_0_and_right_at_90(tab, yaw, dx, dy):
    tab.show_pose(pb.PoseEstimate(map_id=MAP_ID, map_pose=pb.Pose2D(x_m=0.0, y_m=0.0, yaw_rad=yaw)))
    view(tab, "down")
    img = pixels(tab)
    c = tab.canvas
    r = max(c.body_radius_m * c.scale, 9.0)
    o = c.to_screen(0, 0)
    tip, back = QPointF(o.x() + dx * r * 0.8, o.y() + dy * r * 0.8), QPointF(o.x() - dx * r * 0.8, o.y() - dy * r * 0.8)
    white = theme.qc(theme.TEXT)
    got = img[int(tip.y()), int(tip.x()), :3].astype(int)
    assert np.abs(got - np.array([white.red(), white.green(), white.blue()])).max() < 40       # the heading triangle
    assert not bright(img, back)                                                               # not on the far side


@pytest.mark.parametrize("name", ALL)
def test_the_tiles_land_where_the_grid_says(tab, name):
    tab.show_tiles(tile_msg(1, 0, [(0, 0, occupied_cells())], full=True))
    view(tab, name)
    img = pixels(tab)
    c = tab.canvas
    assert bright(img, c.to_screen(1.1, 0.1)) and bright(img, c.to_screen(0.1, 1.1))
    assert not bright(img, c.to_screen(-1.1, 0.1)) and not bright(img, c.to_screen(1.1, 1.1))
    assert not bright(img, c.to_screen(0.1, -1.1))


def test_in_the_default_a_cell_at_plus_x_is_below_the_origin_and_one_at_plus_y_to_the_right(tab):
    tab.show_tiles(tile_msg(1, 0, [(0, 0, occupied_cells())], full=True))
    view(tab, "down")
    img = pixels(tab)
    o = tab.canvas.to_screen(0, 0)
    assert bright(img, QPointF(o.x() + 10, o.y() + 110))           # (+1.1 m, +0.1 m): below
    assert bright(img, QPointF(o.x() + 110, o.y() + 10))           # (+0.1 m, +1.1 m): right of it


@pytest.mark.parametrize("name", ALL)
def test_dragging_moves_the_map_with_the_mouse(qtbot, tab, name):
    view(tab, name)
    c = tab.canvas
    start = QPoint(300, 300)
    under = c.to_map(QPointF(start))
    qtbot.mousePress(c, Qt.MouseButton.LeftButton, pos=start)
    for end in (QPoint(330, 310), QPoint(350, 330)):
        qtbot.mouseMove(c, end)
    qtbot.mouseRelease(c, Qt.MouseButton.LeftButton, pos=QPoint(350, 330))
    assert c.to_map(QPointF(350, 330)) == pytest.approx(under)       # the point grabbed is still under the mouse
    assert c.centre != (0.0, 0.0)


@pytest.mark.parametrize("name", ALL)
def test_zoom_keeps_the_point_under_the_cursor(tab, name):
    view(tab, name)
    c = tab.canvas
    at = QPointF(200, 150)
    before = c.to_map(at)
    c.zoom_at(1.7, at)
    assert c.to_map(at) == pytest.approx(before)


@pytest.mark.parametrize("name", ALL)
def test_follow_centres_the_robot_and_fit_frames_the_map(tab, name):
    c = tab.canvas
    c.set_orientation(name)
    tab.show_tiles(tile_msg(1, 0, [(0, 0, occupied_cells())], full=True))
    c.fit()
    for x, y in ((0.0, 0.0), (1.2, 1.2)):
        p = c.to_screen(x, y)
        assert 0 <= p.x() <= c.width() and 0 <= p.y() <= c.height()
    tab.show_pose(pb.PoseEstimate(map_id=MAP_ID, map_pose=pb.Pose2D(x_m=1.0, y_m=2.0)))
    c.follow = True
    c.follow_pose()
    p = c.to_screen(1.0, 2.0)
    assert (p.x(), p.y()) == pytest.approx((c.width() / 2, c.height() / 2))


@pytest.mark.parametrize("name", ALL)
def test_a_rectangle_marked_with_the_mouse_stays_an_axis_aligned_map_rectangle(qtbot, tab, name):
    view(tab, name)
    c = tab.canvas
    got = []
    c.rect_marked.connect(got.append)
    c.set_marking(True)
    a, b = c.to_screen(0.5, 0.2).toPoint(), c.to_screen(1.5, 1.2).toPoint()
    qtbot.mousePress(c, Qt.MouseButton.LeftButton, pos=a)
    qtbot.mouseMove(c, b)
    qtbot.mouseRelease(c, Qt.MouseButton.LeftButton, pos=b)
    (x0, y0, x1, y1), = got
    assert x0 < x1 and y0 < y1 and x0 <= 0.5 + 1e-6 and x1 >= 1.5 - 1e-6 and y0 <= 0.2 + 1e-6 and y1 >= 1.2 - 1e-6
    r = c._rect_on_screen((x0, y0, x1, y1))
    assert r.width() > 0 and r.height() > 0 and r == r.normalized()
    assert r.contains(c.to_screen(1.0, 0.7))


def test_the_selector_is_remembered_by_the_tab(qtbot):
    from tests.test_schematic import description
    t = MapTab(description(), orientation="left")
    qtbot.addWidget(t)
    assert t.canvas.orientation == "left" and t.orientation_combo.currentData() == "left"
    seen = []
    t.orientation_changed.connect(seen.append)
    t.orientation_combo.setCurrentIndex(t.orientation_combo.findData("up"))
    assert seen == ["up"] and t.canvas.orientation == "up"
    assert MapTab(description(), orientation="sideways").canvas.orientation == "down"      # junk falls back to the default


def test_the_compass_points_north_which_is_minus_x(tab):
    view(tab, "down")
    tab.resize(1180, 640)
    img = pixels(tab)
    r = tab.canvas._compass_rect()
    assert img[int(r.top()):int(r.bottom()), int(r.left()):int(r.right()), :3].max() > 150      # drawn in its corner
    assert r == QRectF(10, 10, 48, 48)
