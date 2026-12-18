"""History draws a robot's own map, path, stations and objects (docs/interfaces.md §9), read back from the .rrd."""
import os
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
import pyarrow as pa
import pytest

import robo_v1_pb2 as pb
from robo.logger import reader
from robo.logger import to_rerun as tr
from robo.logger.synth import write_demo_session
from robo import slam

pytestmark = pytest.mark.timeout(120)
REPO = Path(__file__).resolve().parents[1]
SECONDS = 30.0


def _rows(rrd: Path) -> dict[str, list[dict]]:
    from rerun.chunk import RrdReader
    out: dict[str, list[dict]] = defaultdict(list)
    for c in RrdReader(rrd).stream().to_chunks():
        batch = c.to_record_batch()
        d = {n: (col.cast(pa.int64()) if pa.types.is_timestamp(col.type) else col).to_pylist()   # ns, not datetime
             for n, col in zip(batch.schema.names, batch.columns)}
        for i in range(c.num_rows):
            row = {k: v[i] for k, v in d.items()}
            row["static"] = c.is_static
            out[c.entity_path].append(row)
    for rows in out.values():
        rows.sort(key=lambda r: (not r["static"], r.get("source_time") or 0))
    return out


@pytest.fixture(scope="module")
def session(tmp_path_factory):
    d = tmp_path_factory.mktemp("slam")
    sess = write_demo_session(d / "s", robot="rover", seconds=SECONDS, slam=True)
    env = {**os.environ, "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
    r = subprocess.run([sys.executable, "-m", "robo.logger.to_rerun", "--session", str(sess), "--save", str(d / "s.rrd")],
                       capture_output=True, text=True, env=env, cwd=REPO, timeout=100)
    assert r.returncode == 0, r.stderr
    return sess, _rows(d / "s.rrd")


def _data(rows):
    return [r for r in rows if not r["static"]]


def test_the_map_path_stations_and_objects_are_drawn(session):
    sess, rows = session
    recs = list(reader.iter_messages(sess))
    poses = [r.message for r in recs if isinstance(r.message, pb.PoseEstimate)]
    tiles = [r.message for r in recs if isinstance(r.message, pb.MapTiles)]
    assert len(poses) > 100 and len(tiles) > 10

    # the grid: one textured quad per revision, whose texture is the occupancy grid, covering its tiles
    grid = _data(rows["/map/rover/grid"])
    assert len(grid) == len({m.revision for m in tiles})
    last = grid[-1]
    xs, ys = zip(*[(x, y) for x, y, _ in last["Mesh3D:vertex_positions"]])
    mirror = slam.MapMirror()
    for m in tiles:
        mirror.apply(m)
    occ, x0, y0 = mirror.array("occupancy")
    assert (min(xs), min(ys)) == pytest.approx((x0 * mirror.cell_m, y0 * mirror.cell_m), abs=1e-4)
    assert (max(xs), max(ys)) == pytest.approx(((x0 + occ.shape[1]) * mirror.cell_m,
                                                 (y0 + occ.shape[0]) * mirror.cell_m), abs=1e-4)
    assert rows["/map/rover"][0]["static"] and "ViewCoordinates:xyz" in rows["/map/rover"][0]

    # the estimated path: every pose, each once, in pieces
    pieces = sorted((int(p.rsplit("/", 1)[1]), p) for p in rows if p.startswith("/map/rover/path/"))
    path: list = []
    for _, p in pieces:                          # a full piece's successor starts at its last pose, so the line runs on
        strip = _data(rows[p])[-1]["LineStrips3D:strips"][0]
        path += strip[1:] if path and np.allclose(strip[0], path[-1]) else strip
    expected = [(m.map_pose.x_m, m.map_pose.y_m) for m in poses]
    assert len(path) == len(expected) and np.allclose([p[:2] for p in path], expected, atol=1e-5)
    pos = _data(rows["/map/rover/position"])
    assert len(pos) == len(poses) and pos[0]["Points3D:labels"] == ["rover"]

    # stations and their edges as of the last snapshot; objects with label and confidence
    stations = _data(rows["/map/rover/stations"])[-1]["Points3D:positions"]
    final = [r.message for r in recs if isinstance(r.message, pb.MapStations)][-1]
    assert len(stations) == len(final.stations) >= 5
    assert len(_data(rows["/map/rover/edges"])[-1]["LineStrips3D:strips"]) == len(final.edges)
    objs = _data(rows["/map/rover/objects"])[-1]
    assert sorted(objs["LineStrips3D:labels"]) == ["bin 0.70", "bin 0.81", "crate 0.93", "rug 0.66", "table leg 0.40"]
    assert all(len(s) == 5 for s in objs["LineStrips3D:strips"])


def test_the_robots_tab_plots_its_estimate_and_pose_state(session):
    _, rows = session
    for n in ("x_m", "y_m", "yaw_rad"):
        assert len(_data(rows[f"/robots/rover/slam/{n}"])) > 100
    states = [r["StateChange:state"] for r in _data(rows["/robots/rover/status/pose"])]
    assert {s[0] for s in states} == {"TRACKING", "SLIPPING (SLIP)"}


def test_the_blueprint_has_a_map_view_only_for_a_robot_with_a_map():
    shape = {"a": tr.RobotShape(slam=True), "b": tr.RobotShape()}
    assert [v.origin for v in tr._map_views(shape)] == ["/map/a"]


def test_a_recording_that_starts_mid_map_waits_for_a_full_map(tmp_path):
    """Deltas with no map under them are not drawn; the first full message is."""
    from robo.testing.slam_fake import FakeSlam
    msgs = [(k, m, t) for k, m, t in FakeSlam().messages(30, 1_800_000_000_000_000_000, full_period_s=12)
            if isinstance(m, pb.MapTiles)]
    skipped = msgs[3:]                         # the first full message is lost
    conv = tr.Converter(tr.Emitter(), raw_messages=False)
    drawn = []
    tr.Converter._log_at = staticmethod(lambda src, log, *items: drawn.append(items[0][0]))   # noqa: E731
    try:
        for k, m, t in skipped:
            conv._slam_tiles("rover", m, t, t)
    finally:
        del tr.Converter._log_at
    first_full = next(i for i, (_, m, _) in enumerate(skipped) if m.full)
    assert first_full > 0 and len(drawn) == len(skipped) - first_full
