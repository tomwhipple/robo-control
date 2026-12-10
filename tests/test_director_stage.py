"""The staging's stand-in for the rover's explorer (robo/testing/director_stage.py), on a small saved map written here in the
rover's map-store format (rover-bot pi/slam/map_store.hpp, map_dir.hpp): the file reads, the frontiers are where the floor meets
the unknown, the way is longer round an obstacle, a walled-off frontier is not reachable."""
import struct

import numpy as np

from robo.director import brief
from robo.testing import director_stage as stage


def write_map(root, cells: np.ndarray, rev=7, pose=(0.5, 0.5, 0.0)):
    """One tile (tx 0, ty 0) of `cells` [row = cell y, col = cell x], and a manifest with two stations."""
    d = root / "map-test" / f"rev-{rev:09d}"
    d.mkdir(parents=True)
    rec = struct.pack("<iiQ", 0, 0, rev) + cells.astype(np.int8).tobytes() + b"\0\0\0\0"
    (d / "tiles.rvmap").write_bytes(stage.HEADER.pack(b"RVMAP\0\0\1", 1, 0.05, 64, 1, rev) + rec + b"RVEND\0\0\0" + b"\0" * 4)
    (d / "manifest").write_text("rovermap 1\nmap_id map-test\ncell_m 0.05\n"
                                f"last_pose {pose[0]} {pose[1]} {pose[2]}\n"
                                "station 0 0.5 0.5 0.0 " + "0 " * 9 + "0 0 0\nstation 1 0.6 0.5 0.0 " + "0 " * 9 + "0 0 0\nend\n")


def room() -> np.ndarray:
    a = np.zeros((64, 64), dtype=np.int8)
    a[2:62, 2:40] = -20                       # free floor, x 0.1..2.0 m, y 0.1..3.1 m; the rest unknown
    a[2, 2:40] = a[61, 2:40] = 40             # walls along y
    a[2:62, 2] = 40                           # and at x = 0.1 m
    return a


def test_the_saved_map_reads_and_its_frontier_is_where_the_floor_meets_the_unknown(tmp_path):
    write_map(tmp_path, room())
    m = stage.load("map-test", 7, tmp_path)
    assert m.cell_m == np.float32(0.05) and m.occ.shape == (64, 64) and [s[0] for s in m.stations] == [0, 1]
    assert m.last_pose == (0.5, 0.5, 0.0)
    sc = stage.scenario("map-test", 7, root=tmp_path)
    c = sc.msg.candidates
    assert len(c) == 1 and c[0].reachable and c[0].own_choice and sc.nearest == 1
    assert abs(c[0].x_m - 1.975) < 0.15 and 0.2 < c[0].y_m < 3.0, "on the edge of the known floor, x = 2.0 m"
    assert c[0].size_m > 2.0 and c[0].path_m > 0.5
    assert sc.msg.limits.director == stage.pb.DIRECTOR_EXTERNAL and sc.msg.pose.x_m == 0.5
    assert [x.id for x in brief.offered(sc.msg)] == [1]


def test_a_frontier_behind_a_wall_is_not_reachable_and_one_round_an_obstacle_has_the_longer_way(tmp_path):
    a = room()
    a[2:41, 20] = 40                          # a wall across the room (cell x 20), with a gap at the far end (y > 2.0 m)
    a[10:50, 45:60] = -20                    # floor seen on the far side, walled off from the rover: a frontier it cannot reach
    a[10:50, 44] = 40
    write_map(tmp_path, a, pose=(0.3, 0.5, 0.0))
    fr = stage.frontiers(stage.load("map-test", 7, tmp_path))
    assert any(not f.reachable and f.path_m == 0.0 for f in fr), fr
    reach = [f for f in fr if f.reachable]
    assert reach and all(f.path_m > 1.0 for f in reach), "past the wall: round its gap, further than the straight line"
