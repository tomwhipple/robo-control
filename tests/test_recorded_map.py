"""The recorded roverslam map (robo/testing/recorded_map.py): the file reads, its messages agree, and the console's
model ends with the cells the messages describe."""
import numpy as np

import robo_v1_pb2 as pb
from robo import slam
from robo.console.mapmodel import MapModel
from robo.testing import recorded_map


def test_recording_is_roverslams_map_and_pose():
    msgs = recorded_map.messages()
    assert [t for t, _ in msgs] == sorted(t for t, _ in msgs)
    poses = [m for _, m in msgs if isinstance(m, pb.PoseEstimate)]
    tiles = [m for _, m in msgs if isinstance(m, pb.MapTiles)]
    assert len(poses) > 100 and len(tiles) > 5
    assert tiles[0].full and tiles[0].base_revision == 0
    assert {m.map_id for m in tiles} == {m.map_id for m in poses} and tiles[0].map_id
    assert all(m.ByteSize() <= slam.MAX_MESSAGE_BYTES for m in tiles)


def test_console_model_follows_the_recording():
    model = MapModel()
    for _, m in recorded_map.messages():
        if isinstance(m, pb.PoseEstimate):
            model.apply_pose(m)
        else:
            model.apply_tiles(m)
    assert not model.needs_full
    cells = [c for (layer, _, _), (_, c) in model.tiles.items() if layer == "occupancy"]
    assert len(cells) >= 3
    assert sum(int(np.count_nonzero(c > 0)) for c in cells) > 10      # walls
    assert sum(int(np.count_nonzero(c < 0)) for c in cells) > 500     # free floor
