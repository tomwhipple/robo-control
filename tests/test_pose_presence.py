"""A `PoseEstimate` without a `map_pose` is no pose (docs/interfaces.md section 9), not a robot at (0, 0, 0): every reader
draws and reports nothing from it and keeps what it had. A `map_pose` that is present and all zero is a pose, at the origin.
Each reader gets both, as they come off the wire (serialised and parsed)."""
from __future__ import annotations

import io
import os
import threading

import numpy as np
import pytest
from PIL import Image

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import maprun
from robo.console.mapmodel import MapModel
from robo.console.tabs.map import STALE_S, MapTab
from robo.director import questions, render
from robo.director.service import Director, Settings
from robo.logger import to_rerun
from robo.maps.archiver import Archiver
from robo.maps.store import Archive
from robo.testing.slam_fake import FakeSlam
from tests.test_schematic import description

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)
T0 = 1_796_900_000_000_000_000
S = 1_000_000_000
POSE_KEY = robo_bus.robot_key("rover", "pose")


def message(at: tuple[float, float, float] | None, map_id: str = "m", state=pb.POSE_TRACKING, t_ns: int = T0) -> pb.PoseEstimate:
    msg = pb.PoseEstimate(map_id=map_id, state=state, stamp_ns=t_ns, stamp_clock=pb.TIME_BASE_UTC, sources=["camera"])
    if at is not None:
        msg.map_pose.CopyFrom(pb.Pose2D(x_m=at[0], y_m=at[1], yaw_rad=at[2]))
    return pb.PoseEstimate.FromString(msg.SerializeToString())


ABSENT, ORIGIN, AWAY = None, (0.0, 0.0, 0.0), (1.0, 2.0, 0.5)


def test_a_pose_at_the_origin_is_told_from_none_after_the_wire():
    assert message(ORIGIN).HasField("map_pose") and not message(ABSENT).HasField("map_pose")


# -- the Map tab --------------------------------------------------------------------------------------------
def test_the_map_model_keeps_its_pose_and_trail_when_a_message_has_none():
    m = MapModel()
    assert m.apply_pose(message(ABSENT)) and m.map_id == "m", "the message still names the map"
    assert m.pose is None and m.trail == [] and not m.has_data and m.bounds_m() is None
    m.apply_pose(message(AWAY))
    held, trail = m.pose, [list(s.points) for s in m.trail]
    assert not m.apply_pose(message(ABSENT))
    assert m.pose is held and [list(s.points) for s in m.trail] == trail == [[(1.0, 2.0)]]
    m.apply_pose(message((1.1, 2.0, 0.5)))
    assert len(m.trail) == 1, "the line was not broken by a jump to (0, 0) and back"


def test_the_map_model_takes_a_pose_at_the_origin():
    m = MapModel()
    m.apply_pose(message(ORIGIN))
    assert m.pose is not None and m.trail[0].points == [(0.0, 0.0)] and m.has_data


@pytest.fixture
def tab(qtbot):
    t = MapTab(description())
    qtbot.addWidget(t)
    t.resize(1180, 640)
    t.show()
    return t


def picture(tab: MapTab) -> bytes:
    img = tab.canvas.grab().toImage()
    return img.constBits().asstring(img.sizeInBytes())


def test_the_map_tab_draws_and_says_nothing_from_a_message_without_a_pose(tab):
    now = [100.0]
    tab.clock = lambda: now[0]
    before = picture(tab)
    tab.show_pose(message(ABSENT, map_id=""))
    assert tab.state_pill.text() == "NO POSE" and tab.pose_text.text() == "" and picture(tab) == before
    tab.show_pose(message(AWAY))
    text, drawn, centre = tab.pose_text.text(), picture(tab), tab.canvas.centre
    assert "x +1.00 m" in text and tab.state_pill.text() == "TRACKING"
    tab.show_pose(message(ABSENT))
    assert tab.pose_text.text() == text and tab.canvas.centre == centre and picture(tab) == drawn
    now[0] += STALE_S + 0.1
    tab.show_pose(message(ABSENT))
    assert tab.state_pill.text() == "STALE", "messages without a pose do not keep the last one fresh"


def test_the_map_tab_shows_a_pose_at_the_origin(tab):
    before = picture(tab)
    tab.show_pose(message(ORIGIN))
    assert "x +0.00 m   y +0.00 m" in tab.pose_text.text() and tab.state_pill.text() == "TRACKING"
    assert picture(tab) != before


# -- the director -------------------------------------------------------------------------------------------
@pytest.fixture
def director():
    return Director(object(), Settings(picture=False))       # type: ignore[arg-type]   # nothing here publishes


def test_the_director_keeps_its_pose_and_trail_when_a_message_has_none(director):
    rb = director._robot("rover")
    director._on_pose(POSE_KEY, message(ABSENT))
    assert rb.pose is None and rb.trail == [] and rb.pose_at == 0.0
    director._on_pose(POSE_KEY, message(AWAY))
    held, at = rb.pose, rb.pose_at
    director._on_pose(POSE_KEY, message(ABSENT))
    assert rb.pose is held and rb.pose_at == at and rb.trail == [(1.0, 2.0)], "the last pose ages"


def test_the_director_takes_a_pose_at_the_origin(director):
    director._on_pose(POSE_KEY, message(ORIGIN))
    rb = director._robot("rover")
    assert rb.pose is not None and rb.trail == [(0.0, 0.0)]


def test_the_measured_lines_have_no_pose_when_there_is_none():
    assert questions.measured_lines(message(ABSENT), 0.1, None, None, None) == []
    (line,) = questions.measured_lines(message(ORIGIN), 0.1, None, None, None)
    assert "x 0.00 m, y 0.00 m" in line and "0.00 m from the map's origin" in line


def rover_pixels(png: bytes) -> int:
    px = np.asarray(Image.open(io.BytesIO(png)).convert("RGB")).astype(int)
    return int((np.abs(px - np.array(render.ROVER)).sum(axis=2) < 12).sum())


def test_the_directors_map_picture_has_the_rover_only_when_its_pose_is_known(director):
    tiles = next(m for _, m, _ in FakeSlam().messages(3.0, T0) if isinstance(m, pb.MapTiles) and m.full)
    director._on_tiles(robo_bus.map_tiles_key("rover"), tiles)
    rb = director._robot("rover")
    assert rb.mirror.revision
    director._on_pose(POSE_KEY, message(ABSENT, map_id=tiles.map_id))
    pic = director._map_picture("rover", rb, 0.2)
    assert pic.data is not None and rover_pixels(pic.data) == 0
    director._on_pose(POSE_KEY, message(ORIGIN, map_id=tiles.map_id))
    pic = director._map_picture("rover", rb, 0.2)
    assert rover_pixels(pic.data) > 50


def test_a_picture_of_nothing_at_all_is_still_a_picture():
    assert rover_pixels(render.render_png(None, 0.05, None, [])) == 0


# -- History -----------------------------------------------------------------------------------------------
class Spy:
    """The Emitter's calls that a pose makes."""

    def __init__(self) -> None:
        self.scalars: list[tuple[str, float]] = []
        self.states: list[str] = []

    def scalar(self, path, _src, _log, value, *_a) -> None:
        self.scalars.append((path.rsplit("/", 1)[-1], value))

    def state(self, _path, _src, _log, value) -> None:
        self.states.append(value)


def test_history_draws_only_the_poses_there_are(monkeypatch):
    drawn: list[str] = []
    monkeypatch.setattr(to_rerun.Converter, "_log_at", staticmethod(lambda _s, _l, *items: drawn.extend(p for p, _ in items)))
    monkeypatch.setattr(to_rerun.rr, "log", lambda path, *_a, **_k: drawn.append(path))
    spy = Spy()
    conv = to_rerun.Converter(spy, raw_messages=False)        # type: ignore[arg-type]
    conv._slam_pose("rover", message(ABSENT, state=pb.POSE_LOST), T0, T0)
    assert drawn == [] and spy.scalars == [] and conv._map_path == {}
    assert spy.states == ["LOST"], "its state is what the robot said, and is kept"
    conv._slam_pose("rover", message(AWAY, t_ns=T0 + S // 10), T0, T0)
    conv._slam_pose("rover", message(ABSENT, t_ns=T0 + 2 * S // 10), T0, T0)
    assert [p[:2] for p in conv._map_path["rover"][1]] == [(1.0, 2.0)] and len(spy.scalars) == 3
    n = len(drawn)
    conv._slam_pose("rover", message(ORIGIN, t_ns=T0 + 3 * S // 10), T0, T0)
    assert [p[:2] for p in conv._map_path["rover"][1]] == [(1.0, 2.0), (0.0, 0.0)]
    assert spy.scalars[3:] == [("x_m", 0.0), ("y_m", 0.0), ("yaw_rad", 0.0)] and len(drawn) > n


# -- the map archive ----------------------------------------------------------------------------------------
def test_the_archiver_keeps_its_pose_when_a_message_has_none(tmp_path):
    arc = Archiver(Archive(tmp_path / "archive"), "robo")
    key = "robo/robot/rover/pose"
    arc.feed(key, message(ABSENT), T0)
    (r,) = arc.r.values()
    assert r.pose is None and r.cur is not None, "no pose, but the message names the map"
    arc.feed(key, message(AWAY), T0 + S)
    held = dict(r.pose)
    arc.feed(key, message(ABSENT), T0 + 2 * S)
    assert r.pose == held and (held["x"], held["y"], held["t_ns"]) == (1.0, 2.0, T0 + S)
    arc.feed(key, message(ORIGIN), T0 + 3 * S)
    assert (r.pose["x"], r.pose["y"], r.pose["yaw"], r.pose["t_ns"]) == (0.0, 0.0, 0.0, T0 + 3 * S)


# -- the map run tool --------------------------------------------------------------------------------------
class QuietBus:
    def subscribe(self, *_a, **_k) -> None:
        pass

    def publish(self, *_a, **_k) -> None:
        pass


def test_the_map_run_line_has_a_pose_only_when_there_is_one():
    run = maprun.MapRun(QuietBus(), "rover", lambda _s: None, threading.Event(), requester="test")   # type: ignore[arg-type]

    def hear(kind, msg) -> str:
        run._inbox.put((kind, msg))
        assert run._pump()
        return run.line()

    hear("status", pb.MapStatus(map_id="m", explore_state=pb.EXPLORE_IDLE))
    assert "pose" not in hear("pose", message(ABSENT))
    assert "pose x 0.00 y 0.00 yaw 0 deg" in hear("pose", message(ORIGIN))
    assert "pose x 1.00 y 2.00" in hear("pose", message(AWAY))
    assert "pose x 1.00 y 2.00" in hear("pose", message(ABSENT)), "the last pose stays"
