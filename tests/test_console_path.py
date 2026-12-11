"""The blue track of the Map tab is the path driven (the pose messages, decimated), not a line through the stations
(robo-control#124): decimation, breaks where the pose jumps, hand-driven stretches, a late joiner, the legend, the picture,
and a recorded real session. Offscreen."""
from __future__ import annotations

import math
import os
from pathlib import Path

import numpy as np
import pytest

import robo_v1_pb2 as pb
from robo.console import mapmodel
from robo.console.mapmodel import MapModel
from robo.console.tabs.map import PATH_COLOUR, MapTab
from robo.logger import reader
from tests.test_console_frontiers import SHOTS, pixels
from tests.test_schematic import description

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(240)


def pose(x, y, yaw=0.0, map_id="m1") -> pb.PoseEstimate:
    return pb.PoseEstimate(map_id=map_id, map_pose=pb.Pose2D(x_m=x, y_m=y, yaw_rad=yaw))


def drive(m: MapModel, start, stop, step=0.01) -> None:
    n = max(int(math.dist(start, stop) / step), 1)
    for i in range(n + 1):
        m.apply_pose(pose(start[0] + (stop[0] - start[0]) * i / n, start[1] + (stop[1] - start[1]) * i / n))


def test_the_pose_trail_is_decimated_to_a_point_every_5_cm_or_5_degrees():
    m = MapModel()
    drive(m, (0.0, 0.0), (1.0, 0.0))                              # 1 m in 1 cm steps
    pts = m.trail[0].points
    assert len(m.trail) == 1 and 19 <= len(pts) <= 23
    assert all(math.dist(a, b) >= mapmodel.TRAIL_STEP_M - 1e-6 for a, b in zip(pts, pts[1:]))
    n = len(pts)
    m.apply_pose(pose(1.0, 0.0, math.radians(3)))                 # 3 degrees: nothing new
    assert len(m.trail[0].points) == n
    for k in range(60):                                           # a spin in place: the same place is not kept again
        m.apply_pose(pose(1.0, 0.0, math.radians(8 + k)))
    assert m.trail_points() <= n + 1, "a spin in place does not fill the trail (the turn's first point is at its place)"


def test_a_jump_of_the_pose_breaks_the_line_instead_of_crossing_it():
    m = MapModel()
    drive(m, (0.0, 0.0), (1.0, 0.0))
    drive(m, (6.0, 3.0), (6.0, 4.0))                              # a home fix or a loaded map: the pose is somewhere else
    assert len(m.trail) == 2
    assert m.trail[0].points[-1][0] < 1.1 and m.trail[1].points[0] == pytest.approx((6.0, 3.0), abs=0.06)
    for seg in m.trail:
        assert all(math.dist(a, b) < 0.2 for a, b in zip(seg.points, seg.points[1:])), "no segment holds a jump"


def test_a_new_map_forgets_the_trail():
    m = MapModel()
    drive(m, (0.0, 0.0), (1.0, 0.0))
    m.apply_pose(pose(0.0, 0.0, map_id="m2"))
    assert m.map_id == "m2" and m.trail_points() == 1 and len(m.trail) == 1


def test_a_stretch_driven_by_hand_is_a_segment_of_its_own_that_joins_the_line():
    m = MapModel()
    drive(m, (0.0, 0.0), (1.0, 0.0))
    m.set_hand_driven(True)
    drive(m, (1.0, 0.0), (1.0, 1.0))
    m.set_hand_driven(False)
    drive(m, (1.0, 1.0), (0.0, 1.0))
    assert [s.hand for s in m.trail] == [False, True, False]
    assert m.trail[1].points[0] == m.trail[0].points[-1] and m.trail[2].points[0] == m.trail[1].points[-1]
    m.set_hand_driven(False)
    assert len(m.trail) == 3


def test_the_trail_is_bounded_and_a_published_trajectory_replaces_it(monkeypatch):
    monkeypatch.setattr(mapmodel, "TRAIL_MAX_POINTS", 50)
    m = MapModel()
    drive(m, (0.0, 0.0), (10.0, 0.0))
    assert m.trail_points() == 50 and m.trail[-1].points[-1][0] == pytest.approx(10.0, abs=0.06)
    m.set_trail([(False, [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]), (True, [(5.0, 5.0), (6.0, 5.0)])])
    assert [s.hand for s in m.trail] == [False, True] and m.trail_points() == 5
    m.apply_pose(pose(6.0, 5.5))                                  # the live pose goes on from the end of what was published
    assert m.trail[-1].points[-1] == (6.0, 5.5) and m.trail_points() == 6


def test_a_late_joiner_has_stations_as_dots_and_no_line_between_them(qtbot):
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08))
    qtbot.addWidget(t)
    t.resize(1220, 760)
    t.show()
    st = pb.MapStations(map_id="m1", revision=1, stations=[pb.Station(id=1, pose=pb.Pose2D(x_m=0.0, y_m=0.0)),
                                                         pb.Station(id=2, pose=pb.Pose2D(x_m=4.0, y_m=0.0))])
    t.show_stations(st)
    t.canvas.auto_fit = False
    t.canvas.scale, t.canvas.centre = 100.0, (2.0, 0.0)
    assert t.model.trail == []
    mid = t.canvas.to_screen(2.0, 0.0)
    assert not _blue_near(t, mid.x(), mid.y()), "nothing joins the two stations: the robot was not heard between them"
    a = t.canvas.to_screen(0.0, 0.0)
    assert _blue_near(t, a.x(), a.y()), "the station is a dot"
    t.show_pose(pose(1.0, 1.0))
    t.show_pose(pose(1.2, 1.0))                                   # the path from the moment this console joined
    assert len(t.model.trail) == 1


def _blue_near(t: MapTab, x: float, y: float, r: int = 6, tol: int = 60) -> bool:
    px = pixels(t.canvas.grab().toImage())[:, :, :3].astype(int)
    rgb = np.array([int(PATH_COLOUR[i:i + 2], 16) for i in (1, 3, 5)])
    box = px[max(int(y) - r, 0):int(y) + r, max(int(x) - r, 0):int(x) + r]
    return bool((np.abs(box - rgb).sum(axis=2) < tol).sum() > 3)


def test_the_picture_draws_the_trail_and_the_legend_says_path_driven_station_and_by_hand(qtbot):
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08))
    qtbot.addWidget(t)
    t.resize(1220, 760)
    t.show()
    t.canvas.auto_fit = False
    t.canvas.scale, t.canvas.centre = 100.0, (1.0, 0.5)
    drive(t.model, (0.0, 0.0), (2.0, 0.0))
    t.show_status(pb.MapStatus(map_id="m1", end_text="mapping (driven by hand): 2 keyframes, 9 tiles, 0.5 m"))
    drive(t.model, (2.0, 0.0), (2.0, 1.0))
    texts = [x for _, x in t.canvas.legend_rows()]
    assert "path driven" in texts and "station" in texts and "path driven by hand (dashed)" in texts
    assert "path through stations" not in texts
    c = t.canvas.to_screen(1.0, 0.0)
    assert _blue_near(t, c.x(), c.y(), 8), "the track of the run's legs, solid"
    c = t.canvas.to_screen(2.0, 0.5)
    assert _blue_near(t, c.x(), c.y(), 12, tol=170), "the stretch driven by hand, dashed and paler"
    c = t.canvas.to_screen(1.0, 0.5)
    assert not _blue_near(t, c.x(), c.y(), 8), "and not the chord across the corner"
    t.show_status(pb.MapStatus(map_id="m1"))
    assert not t.model.hand_driven


# -- a recorded real session ---------------------------------------------------------------------------------
SESSIONS = Path(os.environ.get("ROBO_LAB_SESSIONS", Path.home() / "lab-sessions" / "robo"))
TYPES = {"pose": pb.PoseEstimate, "map/tiles": pb.MapTiles, "map/stations": pb.MapStations, "map/objects": pb.MapObjects,
         "map/status": pb.MapStatus}


def _suffix(key: str) -> str:
    return key.split("/robot/", 1)[-1].split("/", 1)[-1]


def _recorded():
    # Only a finished recording: the lab's logger writes the newest session as the test reads it, and a half-written
    # one holds a prefix of the poses (robo-control#155: the test failed on `1 > 20` when it was the newest).
    done = {s.path for s in reader.list_sessions(SESSIONS) if s.finalized}
    dirs = sorted((p for p in SESSIONS.glob("*") if (p / "bus.mcap").exists() and p in done),
                  key=lambda p: (p / "bus.mcap").stat().st_mtime, reverse=True)
    for d in dirs[:4]:
        recs = [r for r in reader.iter_messages(d) if _suffix(r.key) in TYPES]
        for r in recs:
            if isinstance(r.message, bytes):
                r.message = TYPES[_suffix(r.key)].FromString(r.message)
        poses = [r for r in recs if _suffix(r.key) == "pose" and r.message.map_id]
        if len(poses) > 500 and any(_suffix(r.key) == "map/stations" and r.message.stations for r in recs):
            return d, recs, poses[-1].message.map_id
    return None, [], ""


def test_a_recorded_real_session_the_stations_line_is_not_the_path_the_poses_are(qtbot):
    d, recs, map_id = _recorded()
    if not recs:
        pytest.skip("no recorded session with poses and stations under " + str(SESSIONS))
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08))
    qtbot.addWidget(t)
    t.resize(1220, 760)
    t.show()
    handlers = {"pose": t.show_pose, "map/tiles": t.show_tiles, "map/stations": t.show_stations, "map/objects": t.show_objects,
                "map/status": t.show_status}
    for r in recs:
        if getattr(r.message, "map_id", map_id) in (map_id, ""):
            handlers[_suffix(r.key)](r.message)
    t.canvas.fit()
    m = t.model
    pts = np.array([p for s in m.trail for p in s.points])
    assert len(pts) > 20 and m.stations
    stations = [(s.pose.x_m, s.pose.y_m) for _, s in sorted(m.stations.items())]
    chords = list(zip(stations, stations[1:]))
    off = []                                         # the old line's segments the robot never drove along: their middle is far from the trail
    for a, b in chords:
        mid = np.array([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2])
        d_mid = float(np.min(np.hypot(pts[:, 0] - mid[0], pts[:, 1] - mid[1])))
        if d_mid > 0.5:
            off.append((a, b, d_mid, math.dist(a, b)))
    gaps = [math.dist(a, b) for s in m.trail for a, b in zip(s.points, s.points[1:])]
    print(f"recorded {d.name}, map {map_id}: {len(pts)} trail points in {len(m.trail)} stretch(es) "
          f"({sum(s.hand for s in m.trail)} by hand), {len(stations)} stations, {len(chords)} station-to-station segments, "
          f"{len(off)} of them with their middle more than 0.5 m from anywhere driven"
          + "".join(f"\n  chord {a} -> {b}: {dm:.2f} m from the trail, {ln:.2f} m long" for a, b, dm, ln in off[:8]))
    assert max(gaps) < mapmodel.TRAIL_JUMP_M, "no drawn segment of the trail is a jump"
    SHOTS.mkdir(parents=True, exist_ok=True)
    assert t.grab().toImage().save(str(SHOTS / "path-recorded-1220x760.png"))
