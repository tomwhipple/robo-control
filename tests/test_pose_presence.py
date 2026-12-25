"""A `PoseEstimate` without a `map_pose` is no pose (docs/interfaces.md section 9), not a robot at (0, 0, 0), and so is a
station, a keyframe or an offer of frontiers without its `pose`: every reader draws and reports nothing from it and keeps what it had. A `map_pose` that is present and all zero is a pose, at the origin.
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
from robo.console.mapmodel import MapModel, project
from robo.console.tabs.map import STALE_S, MapTab
from robo.director import ask, brief, ollama, questions, render
from robo.director.service import Director, Settings
from robo.frontiers import FrontierBoard
from robo.logger import to_rerun
from robo.maps.archiver import Archiver
from robo.maps.store import Archive
from robo.testing.slam_fake import FakeSlam
from tests import test_labeller_joined as maps
from tests import test_labeller_old as old
from tests.test_director_brief import offer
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


# -- the stations -------------------------------------------------------------------------------------------
def graph() -> pb.MapStations:
    """Station 1 at the origin, 2 without a pose, 3 away; 1 and 2, and 1 and 3, recognised as one place."""
    msg = pb.MapStations(map_id="m", revision=1, part=1, parts=1, stations=[
        pb.Station(id=1, pose=pb.Pose2D()), pb.Station(id=2, keyframe_ids=[7]), pb.Station(id=3, pose=pb.Pose2D(x_m=1.0, y_m=2.0))],
        edges=[pb.StationEdge(from_id=1, to_id=2, kind="match"), pb.StationEdge(from_id=1, to_id=3, kind="match")])
    return pb.MapStations.FromString(msg.SerializeToString())


def test_the_map_model_places_only_the_stations_that_say_where_they_are():
    m = MapModel()
    m.apply_stations(graph())
    assert len(m.stations) == 3 and m.path() == [(0.0, 0.0), (1.0, 2.0)]
    assert m.match_edges() == [((0.0, 0.0), (1.0, 2.0))] and m.bounds_m() == (0.0, 0.0, 1.0, 2.0)
    assert m.station_at(0.0, 0.0, 0.1).id == 1
    alone = MapModel()
    alone.apply_stations(pb.MapStations(map_id="m", revision=1, part=1, parts=1, stations=[pb.Station(id=2)]))
    assert alone.bounds_m() is None and alone.station_at(0.0, 0.0, 0.1) is None


def test_the_map_tab_draws_no_station_without_a_place_and_says_so_when_shown(tab):
    msg = graph()
    tab.show_stations(msg)
    drawn = picture(tab)
    assert "3 stations" in tab.info_text.text()
    tab._show_station(2)
    assert tab.selected_text.text() == "station 2: place not known, 0 picture(s)"
    tab._show_station(1)
    assert tab.selected_text.text().startswith("station 1: 0.00, 0.00 m")
    del msg.stations[1], msg.edges[0]
    msg.revision = 2
    tab.show_stations(msg)
    assert "2 stations" in tab.info_text.text() and picture(tab) == drawn


def test_history_draws_only_the_stations_that_say_where_they_are(monkeypatch):
    drawn: dict[str, object] = {}
    monkeypatch.setattr(to_rerun.Converter, "_log_at", staticmethod(lambda _s, _l, *items: drawn.update(items)))
    monkeypatch.setattr(to_rerun.rr, "log", lambda *_a, **_k: None)
    to_rerun.Converter(Spy(), raw_messages=False)._slam_stations("rover", graph(), T0, T0)      # type: ignore[arg-type]
    points, edges = (drawn[to_rerun.ep("map", "rover", n)] for n in ("stations", "edges"))
    assert points.labels.as_arrow_array().to_pylist() == ["station 1", "station 3"]
    assert len(edges.strips.as_arrow_array()) == 1


def test_the_archiver_keeps_only_the_stations_that_say_where_they_are(tmp_path):
    arc = Archiver(Archive(tmp_path / "archive"), "robo")
    arc.feed("robo/robot/rover/map/stations", graph(), T0)
    (r,) = arc.r.values()
    (mp,) = r.maps.values()
    assert [(s["id"], s["x"], s["y"]) for s in mp.stations] == [(1, 0.0, 0.0), (3, 1.0, 2.0)]


# -- the keyframes -------------------------------------------------------------------------------------------
def test_nothing_is_framed_in_a_keyframe_that_does_not_say_where_it_was_taken():
    cam = pb.CameraModel(width=648, height=486, fx=632, fy=632, cx=324, cy=243, mount_height_m=0.165)
    kf = pb.Keyframe(map_id="m", id=1, camera=cam, image_url="http://x/1.jpg", pose=pb.Pose2D())
    thing = pb.MapObject(id=1, x_m=1.0, size_x_m=0.2, size_y_m=0.2, height_m=0.1, keyframe_ids=[1])
    m = MapModel()
    m.apply_keyframe(kf)
    assert project(kf, 1.0, 0.0) is not None and m.object_view(thing).box is not None
    kf.ClearField("pose")
    assert project(kf, 1.0, 0.0) is None
    assert m.object_view(thing).keyframe.id == 1 and m.object_view(thing).box is None, "the picture is shown whole"


def test_the_labeller_refuses_a_keyframe_without_a_pose_and_keeps_it_off_the_driven_line(tmp_path):
    m = old.one_map()
    first, second, third = (kf for kf, _ in m.keyframes[:3])
    first.pose.CopyFrom(pb.Pose2D())
    second.ClearField("pose")
    rover = old.Rover(m)
    with old.running(rover, tmp_path, ask_rover=False) as lab:
        for kf in (first, second, third):
            lab.submit("rover", kf)
        old.wait_until(lambda: len(rover.labelled) == 3 and lab.idle(), "all three taken")
        assert lab.status()["counts"]["bad_keyframes"] == 1
        assert old.kept(tmp_path, "map-a") == {first.id, third.id}
        poses = maps.joined.read_rows(tmp_path / "map-a", "poses.jsonl")
    assert [(p["id"], p["x"], p["y"]) for p in poses] == [(k.id, k.pose.x_m, k.pose.y_m) for k in (first, third)]
    assert second.id not in [k for _, k in rover.fetched]


def test_an_old_keyframe_without_a_pose_is_given_up_not_labelled(tmp_path):
    m = old.one_map()
    m.keyframes[2][0].ClearField("pose")
    lost = m.keyframes[2][0].id
    rover = old.Rover(m)
    with old.running(rover, tmp_path, reask_s=0.05) as lab:
        old.stations(lab, m)
        old.wait_until(lambda: old.kept(tmp_path, "map-a") == old.station_ids(m) - {lost}, "the others labelled")
        assert lab.status()["old_keyframes"]["given_up"] == 1
        assert lost not in {p["id"] for p in maps.joined.read_rows(tmp_path / "map-a", "poses.jsonl")}


def test_keyframes_of_a_joined_maps_station_without_a_pose_are_left_out(tmp_path):
    lab = maps.make(tmp_path)
    a, b = maps.two_maps()
    maps.label(lab, a, [maps.CHAIR])
    maps.label(lab, b, [maps.CHAIR])
    j, g = maps.join("join-map-a--map-b", (0.0, 0.0, 0.0), a, b)
    g.stations[1].ClearField("pose")
    lost = set(g.stations[1].keyframe_ids)
    rb = maps.on(lab, g)
    assert rb.history.labelled and not lost & rb.history.labelled
    assert "5 keyframes not in the joined map" in maps.notes(lab)[-1]
    (chair,) = maps.near(rb, *maps.CHAIR[1:], reach=0.15)
    assert not lost & set(chair.kfs) and len(rb.store.tracks) == 1, "nothing was put round the origin"


# -- the offers of frontiers -----------------------------------------------------------------------------------
def unplaced_offer() -> pb.ExploreCandidates:
    msg = offer()
    msg.ClearField("pose")
    return msg


def test_the_brief_of_an_offer_without_a_pose_gives_places_not_directions():
    text = brief.brief_text(unplaced_offer(), [], [])
    assert "Rover: where it is on the map is not known. Run so far: 95 s of 600 s (505 s left), 6.4 m driven." in text
    assert "from home" not in text and "straight-line from the rover" not in text
    assert "#1: x 1.0, y 0.0, edge 0.6 m long" in text and "#2: x 0.0, y -2.0, edge" in text
    at_home = brief.brief_text(offer(), [], [])
    assert "Rover: x 0.00, y 0.00, facing S; 0.0 m from home." in at_home and "#1: S 1.0 m, edge" in at_home


def test_the_decisions_picture_has_the_rover_only_when_the_offer_says_where_it_is():
    class Model:
        def ask(self, *_a):
            raise ollama.ModelError("not asked here")
    pngs = [ask.ask(Model(), m, occupancy=None, cell_m=0.05, timeout_s=1.0).png for m in (unplaced_offer(), offer())]   # type: ignore[arg-type]
    assert rover_pixels(pngs[0]) == 0 and rover_pixels(pngs[1]) > 50


def test_the_frontier_board_says_where_the_robot_was_only_when_told():
    board = FrontierBoard()
    board.apply_candidates(offer())
    assert "robot at x 0.00 y 0.00" in board.lines()[0]
    board.apply_candidates(unplaced_offer())
    assert board.pose is None and "robot at" not in board.lines()[0]


def test_the_question_says_the_rover_is_a_blue_arrow_only_when_it_is_drawn(director):
    tiles = next(m for _, m, _ in FakeSlam().messages(3.0, T0) if isinstance(m, pb.MapTiles) and m.full)
    director._on_tiles(robo_bus.map_tiles_key("rover"), tiles)
    rb = director._robot("rover")
    text = questions.prompt_text("Where?", "rover", [director._map_picture("rover", rb, 0.2)], T0)
    assert "blue arrow" not in text and "the rover not drawn (where it is on this map is not known)" in text
    director._on_pose(POSE_KEY, message(ORIGIN, map_id=tiles.map_id))
    text = questions.prompt_text("Where?", "rover", [director._map_picture("rover", rb, 0.2)], T0)
    assert "dark slate unknown, the rover a blue arrow, its path a blue line, home an" in text and "not drawn" not in text
