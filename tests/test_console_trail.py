"""The rover's path history and the home marker reach the Map tab (robo-control#148, rover-bot#163): `MapTrail`, its key and its
query, how the console's model takes it, the home layer's data in `MapStatus`, and a console that connects late to a fake
mapper that has been driving for a while."""
from __future__ import annotations

import math
import os

import pytest

import robo_v1_pb2 as pb
from robo import bus
from robo.console.mapmodel import MapModel
from robo.console.settings import Settings
from robo.console.tabs.map import MapTab
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_pad import FakePadBackend
from robo.testing.slam_fake import FakeMapper, FakeTrail
from robo.testing.wire import Wire
from tests.test_schematic import description

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)
T0 = 1_700_000_000_000_000_000
S = 1_000_000_000


def trail_msg(points, *, map_id="m", revision=1, hand=(), starts=(0,), t0=T0, step_s=1):
    """A MapTrail of `points` (metres); `starts`, `hand`: indices that carry TRAIL_SEGMENT_START and TRAIL_BY_HAND."""
    flags = [(pb.TRAIL_SEGMENT_START if i in starts else 0) | (pb.TRAIL_BY_HAND if i in hand else 0) for i in range(len(points))]
    return pb.MapTrail(map_id=map_id, revision=revision, spacing_m=0.05, x_mm=[round(x * 1000) for x, _ in points],
                       y_mm=[round(y * 1000) for _, y in points], flags=flags, first_stamp_ns=t0,
                       last_stamp_ns=t0 + (len(points) - 1) * step_s * S, stamp_clock=pb.TIME_BASE_UTC)


def pose(x, y, t_ns, map_id="m", yaw=0.0):
    return pb.PoseEstimate(map_id=map_id, map_pose=pb.Pose2D(x_m=x, y_m=y, yaw_rad=yaw), stamp_ns=t_ns,
                           stamp_clock=pb.TIME_BASE_UTC, state=pb.POSE_TRACKING)


# -- the schema, the key, the delivery -------------------------------------------------------------------
def test_the_message_its_key_and_its_delivery(monkeypatch):
    monkeypatch.setenv("ROBO_NS", "t42")
    assert bus.map_trail_key("rover") == "t42/robot/rover/map/trail" == bus.robot_key("rover", "map/trail")
    assert bus.topic_of(bus.map_trail_key("rover")) == ("rover", "map/trail")
    assert bus.message_type(bus.map_trail_key("rover")) is pb.MapTrail
    assert "map/trail" in bus.DROP_ON_CONGESTION and "map/trail" not in bus.BEST_EFFORT     # reliable, dropped on congestion
    f = {x.name: x.number for x in pb.MapTrail.DESCRIPTOR.fields}
    assert f == {"header": 1, "map_id": 2, "revision": 3, "spacing_m": 4, "x_mm": 5, "y_mm": 6, "flags": 7,
                 "first_stamp_ns": 8, "last_stamp_ns": 9, "stamp_clock": 10}
    assert pb.TRAIL_SEGMENT_START == 1 and pb.TRAIL_BY_HAND == 2          # bits 0 and 1


def test_a_full_trail_is_one_small_message():
    n = 2048
    m = pb.MapTrail(map_id="map-20261211-070000", revision=99999, spacing_m=0.4, x_mm=[(-30000 + 31 * i) for i in range(n)],
                    y_mm=[(25000 - 17 * i) for i in range(n)], flags=[(i % 7 == 0) * 3 for i in range(n)],
                    first_stamp_ns=T0, last_stamp_ns=T0 + 3600 * S, stamp_clock=pb.TIME_BASE_UTC)
    from robo import slam
    assert len(m.SerializeToString()) < slam.MAX_MESSAGE_BYTES, len(m.SerializeToString())
    back = pb.MapTrail()
    back.ParseFromString(m.SerializeToString())
    assert list(back.x_mm) == list(m.x_mm) and list(back.flags) == list(m.flags)


def test_the_status_says_where_a_go_home_run_is_heading():
    st = pb.MapStatus(home_phase="approach", home_stage_x_m=0.6, home_stage_y_m=-0.6, home_stage_valid=True)
    back = pb.MapStatus()
    back.ParseFromString(st.SerializeToString())
    assert (back.home_stage_x_m, back.home_stage_y_m, back.home_stage_valid) == (pytest.approx(0.6), pytest.approx(-0.6), True)
    assert not pb.MapStatus().home_stage_valid                                          # a mapper that says nothing: nothing drawn


# -- the container the fake mapper keeps (the rover's rules) ----------------------------------------------
def test_the_fake_trail_thins_breaks_and_counts_revisions():
    t = FakeTrail()
    for i in range(101):
        t.add(0.01 * i, 0.0, 0.0, T0 + i * S)                    # a metre in 1 cm steps: a point every 5 cm
    m = t.message("m")
    assert 17 <= len(m.x_mm) <= 21 and m.flags[0] == pb.TRAIL_SEGMENT_START and set(m.flags[1:]) == {0}
    rev = t.revision
    t.break_segment()
    t.add(1.001, 0.0, 0.0, T0 + 200 * S)                         # a correction was applied: the next point starts a stretch
    m = t.message("m")
    assert m.flags[-1] == pb.TRAIL_SEGMENT_START and t.revision == rev + 1 and m.last_stamp_ns == T0 + 200 * S
    t.add(3.0, 0.0, 0.0, T0 + 300 * S)                           # a jump over 25 cm is a correction as well
    assert t.message("m").flags[-1] == pb.TRAIL_SEGMENT_START
    t.clear()
    assert t.points() == 0 and t.revision > rev


# -- the console's model ---------------------------------------------------------------------------------
def test_a_trail_gives_a_console_that_joined_late_the_whole_path():
    m = MapModel()
    pts = [(0.05 * i, 0.0) for i in range(41)]                       # 2 m, the rover's own history
    assert m.apply_trail(trail_msg(pts))
    assert len(m.trail) == 1 and m.trail_points() == 41 and m.map_id == "m"
    assert m.trail[0].points[0] == (0.0, 0.0) and m.trail[0].points[-1] == pytest.approx((2.0, 0.0))


def test_the_console_keeps_what_it_heard_after_the_trails_last_point_and_replaces_the_rest():
    m = MapModel()
    for i in range(0, 101):                                          # the console heard 0 .. 6 m itself, one pose a second
        m.apply_pose(pose(0.06 * i, 0.0, T0 + i * S))               # (6 cm a pose: every one is kept)
    own = m.trail_points()
    assert own == 101
    rover = [(0.06 * i, 0.001) for i in range(61)]                  # the rover's trail ends at 3.6 m (t0 + 60 s); y differs by 1 mm
    assert m.apply_trail(trail_msg(rover, step_s=1))
    assert len(m.trail) == 1
    pts = m.trail[0].points
    assert pts[:61] == [(round(x, 3), round(y, 3)) for x, y in rover]                 # its history replaces the console's up to 3.6 m
    assert pts[61:] and pts[61][0] > 3.6 and pts[-1][0] == pytest.approx(6.0)         # what came after stays
    assert m.trail_points() == 61 + 40                                                # poses 61 .. 100
    m.apply_pose(pose(6.2, 0.0, T0 + 101 * S))                                        # and live poses go on from there
    assert m.trail[-1].points[-1] == pytest.approx((6.2, 0.0)) and len(m.trail) == 1


def test_segment_starts_break_the_line_and_by_hand_stretches_keep_their_style():
    m = MapModel()
    pts = [(0, 0), (0.1, 0), (0.2, 0), (5, 5), (5.1, 5), (5.2, 5), (5.3, 5)]
    m.apply_trail(trail_msg(pts, starts=(0, 3), hand=(5, 6)))
    assert [(s.hand, len(s.points)) for s in m.trail] == [(False, 3), (False, 2), (True, 3)]
    assert m.trail[0].points[-1] == (0.2, 0.0) and m.trail[1].points[0] == (5.0, 5.0)         # nothing joins (0.2, 0) to (5, 5)
    assert m.trail[2].points[0] == m.trail[1].points[-1]                                      # the style changes, the line goes on


def test_a_trail_of_another_map_or_an_older_one_is_not_taken():
    m = MapModel()
    m.apply_pose(pose(0.0, 0.0, T0, map_id="a"))
    assert not m.apply_trail(trail_msg([(1, 1), (2, 2)], map_id="b"))
    assert m.trail_points() == 1 and m.map_id == "a"
    assert m.apply_trail(trail_msg([(0, 0), (1, 0), (2, 0)], map_id="a", t0=T0 + 100 * S))
    assert not m.apply_trail(trail_msg([(9, 9), (9, 8)], map_id="a", t0=T0))                  # a reply that came after a newer push
    assert m.trail[0].points[-1] == (2.0, 0.0)
    assert not m.apply_trail(pb.MapTrail(map_id="a", x_mm=[1, 2], y_mm=[1]))                  # parallel arrays of different length
    m.reset("c")
    assert m.trail == [] and m.trail_stamp_ns == 0


# -- the tab ---------------------------------------------------------------------------------------------
@pytest.fixture
def tab(qtbot):
    clock = [100.0]
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08), clock=lambda: clock[0])
    t.clock_now = clock
    qtbot.addWidget(t)
    t.resize(1180, 640)
    t.show()
    return t


def test_the_tab_asks_for_the_trail_once_it_knows_the_map_and_gives_up_after_a_while(tab):
    asked = []
    clock = tab.clock_now
    tab.trail_requested.connect(lambda: asked.append(clock[0]))          # (no `tab` in the lambda: that would be a cycle)
    tab.tick()
    assert asked == []                                             # no map yet
    tab.show_pose(pose(0.0, 0.0, T0))
    tab.tick()
    tab.tick()
    assert asked == [100.0]                                        # once, not at every tick
    for _ in range(12):
        tab.clock_now[0] += 11.0
        tab.tick()
    assert len(asked) == 6                                         # TRAIL_REQUESTS_MAX for this map
    tab.show_trail(trail_msg([(0, 0), (1, 0)]))
    assert tab.model.trail_stamp_ns


def test_the_tab_draws_the_home_marker_with_its_fixes_and_the_staging_spot(tab):
    c = tab.canvas
    c.auto_fit = False
    c.scale, c.centre = 100.0, (0.0, 0.0)
    tab.show_pose(pose(0.5, 0.5, T0))
    tab.show_status(pb.MapStatus(map_id="m", home_map=True, home_fixes=2, home_fix_age_s=31.0, home_fix_shift_m=0.12))
    assert c.home_shown() and not c.stage_shown()
    tip = c.home_tip(c.to_screen(0.0, 0.0))
    assert "31 s ago" in tip and "12 cm" in tip and "2 applied" in tip
    tab.show_status(pb.MapStatus(map_id="m", home_map=False))
    assert not c.home_shown() and c.home_tip(c.to_screen(0.0, 0.0)) == ""                       # nothing assumed
    tab.show_status(pb.MapStatus(map_id="m", home_map=True, home_phase="approach", home_stage_x_m=0.6, home_stage_y_m=0.6,
                                 home_stage_valid=True))
    assert c.stage_shown()
    assert "staging spot" in c.home_tip(c.to_screen(0.6, 0.6)) and "0.85 m" in c.home_tip(c.to_screen(0.6, 0.6))
    assert any("staging" in t for _, t in c.legend_rows())
    assert not c.grab().toImage().isNull()                                                      # it paints
    tab.show_status(pb.MapStatus(map_id="m", home_map=True, home_phase="parked"))
    assert not c.stage_shown()


# -- a console that connects late -------------------------------------------------------------------------
@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


def test_a_console_that_connects_late_gets_the_home_marker_and_the_path_so_far(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    # the mapper has been exploring before any console exists; its one push (after the first poses) is long gone
    mapper = FakeMapper(wire.bus(), wire.description, speed=6.0, trail_period_s=1000.0).start()
    win = None
    try:
        qtbot.waitUntil(lambda: mapper.controller.control_state is not None, timeout=8000)
        wire.adapter_bus.publish(bus.map_command_key(wire.description.id), pb.MapCommand(
            requester="test", request_id=1, kind=pb.MAP_COMMAND_EXPLORE,
            limits=pb.ExploreLimits(time_limit_s=300, speed_cap_mps=0.1)))
        qtbot.waitUntil(lambda: mapper.trail.points() >= 60, timeout=30000)
        held = mapper.trail.points()
        win = ConsoleWindow(wire.description, wire.bus(), label="late console", pad_backend=FakePadBackend(),
                            settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
        win.show()
        model = win.map_tab.model
        qtbot.waitUntil(lambda: model.trail_stamp_ns > 0, timeout=20000)                      # the answer to its query
        first = model.trail[0].points[0]
        assert math.hypot(*first) < 0.1, "the history begins where the rover began, before this console existed"
        assert model.trail_points() >= held * 0.9
        qtbot.waitUntil(lambda: win.map_tab.canvas.home_shown(), timeout=10000)               # MapStatus.home_map
        assert mapper.home_fixes == 0 and "No home fix" in win.map_tab.canvas.home_tip(win.map_tab.canvas.to_screen(0.0, 0.0))
    finally:
        if win is not None:
            win.shutdown()
            win.deleteLater()
        mapper.close()


def test_the_fake_mapper_answers_a_query_on_the_tiles_with_the_map_so_far(qtbot, wire):
    from robo import slam
    mapper = FakeMapper(wire.bus(), wire.description, speed=6.0).start()
    try:
        qtbot.waitUntil(lambda: mapper.controller.control_state is not None, timeout=8000)
        asker = wire.bus()
        qtbot.wait(1500)                                             # the queryable reaches the asker's session
        assert asker.request_all(bus.map_tiles_key(wire.description.id), pb.MapRequest(), pb.MapTiles, 1.0) == []   # nothing yet
        wire.adapter_bus.publish(bus.map_command_key(wire.description.id), pb.MapCommand(
            requester="test", request_id=3, kind=pb.MAP_COMMAND_EXPLORE,
            limits=pb.ExploreLimits(time_limit_s=300, speed_cap_mps=0.1)))
        qtbot.waitUntil(lambda: mapper.map_revision >= 3, timeout=30000)
        replies = asker.request_all(bus.map_tiles_key(wire.description.id), pb.MapRequest(), pb.MapTiles, 4.0)
        assert replies and all(m.full for m in replies)
        mirror = slam.MapMirror()
        assert all(mirror.apply(m) for m in replies) and mirror.revision >= 3 and mirror.array("occupancy") is not None
    finally:
        mapper.close()


def test_the_fake_mapper_publishes_the_home_fix_the_staging_spot_and_breaks_its_trail(qtbot, wire):
    mapper = FakeMapper(wire.bus(), wire.description, speed=6.0).start()
    seen: list[pb.MapStatus] = []
    wire.bus().subscribe(bus.map_status_key(wire.description.id), lambda _k, m: seen.append(m), pb.MapStatus)
    try:
        qtbot.waitUntil(lambda: mapper.controller.control_state is not None, timeout=8000)
        mapper._last_pose.map_pose.x_m = 1.5                       # somewhere off home (the fake's pose is where it stands)
        wire.adapter_bus.publish(bus.map_command_key(wire.description.id), pb.MapCommand(
            requester="test", request_id=2, kind=pb.MAP_COMMAND_GO_HOME, limits=pb.ExploreLimits(time_limit_s=120)))
        qtbot.waitUntil(lambda: mapper.state == pb.EXPLORE_ENDED and mapper.home_phase == "parked", timeout=30000)
        qtbot.waitUntil(lambda: any(s.home_phase == "parked" for s in seen), timeout=5000)
        staged = [s for s in seen if s.home_stage_valid]
        assert staged and all(s.home_phase in ("approach", "search") for s in staged)
        assert all(math.hypot(s.home_stage_x_m, s.home_stage_y_m) == pytest.approx(0.85) for s in staged)
        end = [s for s in seen if s.home_phase == "parked"][-1]
        assert end.home_map and end.home_fixes == 1 and end.home_fix_shift_m == pytest.approx(0.12) and not end.home_stage_valid
        flags = list(mapper.trail.message("m").flags)
        assert flags.count(pb.TRAIL_SEGMENT_START) >= 2             # the first point, and the point after the home fix
    finally:
        mapper.close()
