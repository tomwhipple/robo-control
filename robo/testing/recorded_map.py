"""A real robot's pose and map, recorded and played back on the bus: for the console's Map tab and its screenshots.

`slam_fake.py` makes up a room; this plays what roverslam (the rover's SLAM program, rover-bot pi/slam) actually
published on `robot/<id>/pose` and `robot/<id>/map/tiles` while it drove a head-sweep tour on the simulated twin
(rover-bot sim/tests/test_map_bus.py, `MAP_BUS_CAPTURE_DIR=dir` writes the file). The file is a flat sequence of
records: `<qBI` (arrival time ns, kind 1 = PoseEstimate / 2 = MapTiles, payload length) and the serialised message.

    python -m robo.testing.fake_session --slam-recording robo/testing/data/rover_tour_b_map.bin -- --tab map

The messages are put on the bus as they were, at their recorded spacing (`speed` x), with the header stamped anew.
"""
from __future__ import annotations

import struct
import time
from pathlib import Path
from typing import Any, Iterator

import robo_v1_pb2 as pb
from robo import bus as robo_bus

DEFAULT = Path(__file__).with_name("data") / "rover_tour_b_map.bin"
_RECORD = struct.Struct("<qBI")
POSE, TILES = 1, 2


def read(path: Path | str = DEFAULT) -> Iterator[tuple[int, int, bytes]]:
    """(arrival ns, kind, payload) for each record, in file order."""
    raw = Path(path).read_bytes()
    at = 0
    while at < len(raw):
        t_ns, kind, n = _RECORD.unpack_from(raw, at)
        at += _RECORD.size
        if kind not in (POSE, TILES) or at + n > len(raw):
            raise ValueError(f"{path}: a damaged record at byte {at - _RECORD.size}")
        yield t_ns, kind, raw[at:at + n]
        at += n


def messages(path: Path | str = DEFAULT) -> list[tuple[float, Any]]:
    """(seconds from the first record, message) in time order."""
    out: list[tuple[int, Any]] = []
    for t_ns, kind, payload in read(path):
        m = pb.PoseEstimate() if kind == POSE else pb.MapTiles()
        m.ParseFromString(payload)
        out.append((t_ns, m))
    out.sort(key=lambda x: x[0])
    t0 = out[0][0] if out else 0
    return [((t - t0) / 1e9, m) for t, m in out]


def publish_live(bus: robo_bus.Bus, robot: str, path: Path | str = DEFAULT, speed: float = 1.0) -> None:
    """Put the recording on `bus` for `robot` in real time (speed x). Blocks until done."""
    keys = {pb.PoseEstimate: robo_bus.pose_key(robot), pb.MapTiles: robo_bus.map_tiles_key(robot)}
    t0 = time.monotonic()
    for at, msg in messages(path):
        delay = at / speed - (time.monotonic() - t0)
        if delay > 0:
            time.sleep(delay)
        msg.header.Clear()
        bus.publish(keys[type(msg)], msg)
