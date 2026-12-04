"""A fake robot's pose and map on the bus: the messages of docs/interfaces.md §9 from a small room (4 x 3 m, two
obstacles, a rug), a pose that drives round it, stations, keyframes and labelled objects.

For the console's Map tab, History and the tests; no robot, no simulator. `messages()` returns them in time
order with their source times (as robo/logger/synth.py's `lab_messages`); `FakeSlam.publish_live` puts them on a
bus. The map is revealed as the robot sees it: cells within VIEW_M of the pose, with no occlusion (a fake).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any

import numpy as np

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import slam

ROOM = (-1.0, -1.0, 3.0, 2.0)                       # x min, y min, x max, y max (m); the map's origin is at (0, 0)
BOXES = {"crate": (1.9, 0.9, 0.4, 0.3, 0.0),        # name: centre x, y, size x, y, yaw
         "bin": (-0.5, 1.5, 0.3, 0.3, 0.0)}
RUG = (0.0, -1.0, 1.5, 0.5)                         # x0, y0, x1, y1: floor with another surface gain
STUCK_AT = (2.4, -0.6)                              # a cell found by getting stuck
WAYPOINTS = [(0.0, 0.0), (1.2, 0.0), (1.2, -0.7), (2.5, -0.7), (2.5, 1.4), (1.0, 1.4), (0.0, 0.8), (0.0, 0.0)]
SPEED_MPS = 0.35
STOP_S = 1.2                                        # the sweep at each station
VIEW_M = 1.0
OBJECTS = [("crate", 0.93, "crate", BOXES["crate"]), ("bin", 0.81, "bin", BOXES["bin"]),
           ("rug", 0.66, "rug", (0.75, -0.75, 1.5, 0.5, 0.0))]
CAMERA = pb.CameraModel(name="mast", width=640, height=480, fx=520.0, fy=520.0, cx=320.0, cy=240.0,
                        distortion_model="plumb_bob", distortion=[-0.08, 0.01, 0.0, 0.0, 0.0],
                        mount_x_m=0.06, mount_height_m=0.22, mount_pitch_rad=0.3)
MAP_ID = "room-1"
_ORIGIN_CELL = -slam.TILE_CELLS                       # the arrays below span tiles -1 and 0 in both directions
_N = 2 * slam.TILE_CELLS


def _hdr(t_ns: int, seq: int) -> pb.Header:
    return pb.Header(source_time_ns=t_ns, synced=True, seq=seq)


def _cell(v: float) -> int:
    return math.floor(v / slam.CELL_M)


@dataclass
class _Leg:
    t0: float
    t1: float
    a: tuple[float, float]
    b: tuple[float, float]


class FakeSlam:
    """The fake robot's world. `messages()` runs it for `seconds` and returns what it published."""

    def __init__(self, robot: str = "rover", tile_cells: int = slam.TILE_CELLS) -> None:
        assert tile_cells == slam.TILE_CELLS
        self.robot = robot
        xs = (np.arange(_N) + _ORIGIN_CELL + 0.5) * slam.CELL_M
        self.gx, self.gy = np.meshgrid(xs, xs)       # cell centres, [row = y, col = x]
        truth = (self.gx < ROOM[0] + 0.05) | (self.gx > ROOM[2] - 0.05) | (self.gy < ROOM[1] + 0.05) | \
                (self.gy > ROOM[3] - 0.05)
        for cx, cy, sx, sy, _ in BOXES.values():
            truth |= (abs(self.gx - cx) <= sx / 2) & (abs(self.gy - cy) <= sy / 2)
        self.truth = truth
        self.outside = (self.gx < ROOM[0]) | (self.gx > ROOM[2]) | (self.gy < ROOM[1]) | (self.gy > ROOM[3])
        self.specs = {n: slam.layer_spec(n) for n in ("occupancy", "surface_gain", "stuck", "seen")}
        self.cells = {n: np.zeros((_N, _N), dtype=slam._DTYPES[s.type]) for n, s in self.specs.items()}
        self.published: dict[tuple[str, int, int], np.ndarray] = {}
        self.revision = 0
        self.stations: list[pb.Station] = []
        self.edges: list[pb.StationEdge] = []
        self.keyframes: list[pb.Keyframe] = []
        self.objects: list[pb.MapObject] = []

    # -- the route -------------------------------------------------------------------------------------
    def route(self) -> list[_Leg]:
        legs, t = [], 0.0
        for a, b in zip(WAYPOINTS, WAYPOINTS[1:]):
            d = math.dist(a, b)
            legs.append(_Leg(t, t + d / SPEED_MPS, a, b))
            t += d / SPEED_MPS + STOP_S
        return legs

    def pose_at(self, t: float, legs: list[_Leg]) -> tuple[float, float, float, float, bool]:
        """x, y, yaw, speed, stopped at time t."""
        for leg in legs:
            if t <= leg.t1:
                f = max(0.0, (t - leg.t0) / (leg.t1 - leg.t0))
                yaw = math.atan2(leg.b[1] - leg.a[1], leg.b[0] - leg.a[0])
                return (leg.a[0] + f * (leg.b[0] - leg.a[0]), leg.a[1] + f * (leg.b[1] - leg.a[1]), yaw,
                        SPEED_MPS if t >= leg.t0 else 0.0, t < leg.t0)
        leg = legs[-1]
        return leg.b[0], leg.b[1], math.atan2(leg.b[1] - leg.a[1], leg.b[0] - leg.a[0]), 0.0, True

    # -- the map ---------------------------------------------------------------------------------------
    def reveal(self, x: float, y: float) -> None:
        near = ((self.gx - x) ** 2 + (self.gy - y) ** 2 <= VIEW_M ** 2) & ~self.outside
        occ, seen = self.cells["occupancy"], self.cells["seen"]
        hit = near & self.truth
        free = near & ~self.truth
        occ[hit] = np.clip(occ[hit].astype(np.int16) + 15, -127, 127).astype(np.int8)
        occ[free] = np.clip(occ[free].astype(np.int16) - 6, -127, 127).astype(np.int8)
        seen[near] = np.minimum(seen[near].astype(np.int16) + 1, 255).astype(np.uint8)
        rug = near & (self.gx >= RUG[0]) & (self.gx <= RUG[2]) & (self.gy >= RUG[1]) & (self.gy <= RUG[3])
        gain = self.cells["surface_gain"]
        gain[near & ~self.truth] = 42                # 0.42 m/s/V on the board
        gain[rug & ~self.truth] = 31                 # 0.31 on the rug
        if math.dist((x, y), STUCK_AT) < 0.9:
            self.cells["stuck"][_cell(STUCK_AT[1]) - _ORIGIN_CELL, _cell(STUCK_AT[0]) - _ORIGIN_CELL] = 1

    def _tile(self, layer: str, tx: int, ty: int) -> np.ndarray:
        n = slam.TILE_CELLS
        r, c = (ty * n - _ORIGIN_CELL), (tx * n - _ORIGIN_CELL)
        return self.cells[layer][r:r + n, c:c + n]

    def changed_tiles(self, full: bool) -> list[tuple[int, int, str, np.ndarray]]:
        out = []
        for layer, spec in self.specs.items():
            for ty in (-1, 0):
                for tx in (-1, 0):
                    cur = self._tile(layer, tx, ty)
                    if not (cur != spec.unknown_raw).any():
                        continue
                    key = (layer, tx, ty)
                    if full or key not in self.published or not np.array_equal(self.published[key], cur):
                        out.append((tx, ty, layer, cur.copy()))
                    self.published[key] = cur.copy()
        return out

    # -- the run ---------------------------------------------------------------------------------------
    def messages(self, seconds: float, t0_ns: int, *, full_period_s: float = slam.FULL_PERIOD_S,
                 snapshot_period_s: float = slam.SNAPSHOT_PERIOD_S) -> list[tuple[str, Any, int]]:
        """(key, message, source time) for `seconds` of the robot driving round the room, in time order: pose at
        POSE_HZ, tile deltas every second a change happened (a full map every `full_period_s`), a station and two
        keyframes at each stop, MapStations and MapObjects on change and every `snapshot_period_s`."""
        legs = self.route()
        out: list[tuple[str, Any, int]] = []
        seq: dict[str, int] = {}

        def put(key: str, msg: Any, t_ns: int) -> None:
            seq[key] = seq.get(key, 0) + 1
            msg.header.CopyFrom(_hdr(t_ns, seq[key]))
            out.append((key, msg, t_ns))

        rid = self.robot
        dt = 1.0 / slam.POSE_HZ
        next_tiles = next_full = 0.0
        next_snap = 0.0
        last_station_leg = -1
        steps = int(seconds / dt)
        odom_drift = 0.0
        for i in range(steps):
            t = i * dt
            t_ns = t0_ns + int(t * 1e9)
            x, y, yaw, speed, stopped = self.pose_at(t, legs)
            if i % 3 == 0:
                self.reveal(x, y)
            odom_drift += 0.002 * speed * dt * 10      # the odometry frame drifts away from the map frame
            slipping = RUG[0] <= x <= RUG[2] and RUG[1] <= y <= RUG[3] and speed > 0
            flags = ["SLIP"] if slipping else []
            cov = [0.0004, 0, 0, 0, 0.0004, 0, 0, 0, 0.002]
            put(robo_bus.pose_key(rid), pb.PoseEstimate(
                map_id=MAP_ID, map_revision=self.revision, stamp_ns=t_ns - 5_000_000, stamp_clock=pb.TIME_BASE_UTC,
                map_pose=pb.Pose2D(x_m=x, y_m=y, yaw_rad=yaw),
                odom_pose=pb.Pose2D(x_m=x + odom_drift, y_m=y - odom_drift, yaw_rad=yaw), covariance=cov,
                forward_mps=speed, turn_radps=0.0, surface_gains={"gain_left": 0.42, "gain_right": 0.40,
                                                                 "deadband_v": 0.9},
                state=pb.POSE_SLIPPING if slipping else pb.POSE_TRACKING, flags=flags,
                sources=["wheels", "camera", "sonar"]), t_ns)
            # A stop: a station with two keyframes, once per leg.
            for k, leg in enumerate(legs):
                if k > last_station_leg and t >= leg.t1:
                    last_station_leg = k
                    self._station(k, leg.b, t_ns, put)
            if t >= next_tiles:
                next_tiles = t + slam.TILES_PERIOD_S
                send_full = t >= next_full
                tiles = self.changed_tiles(send_full)
                if tiles:
                    base = self.revision
                    self.revision += 1
                    if send_full:
                        next_full = t + full_period_s
                    for m in slam.tile_messages(MAP_ID, self.revision, base, tiles, self.specs.values(),
                                                full=send_full, stamp_ns=t_ns):
                        put(robo_bus.map_tiles_key(rid), m, t_ns)
            if t >= next_snap or (self._snapshot_dirty):
                next_snap = t + snapshot_period_s
                self._snapshot_dirty = False
                for m in slam.station_messages(MAP_ID, self.revision, self.stations, self.edges):
                    put(robo_bus.map_stations_key(rid), m, t_ns)
                self._label(t_ns)
                for m in slam.object_messages(MAP_ID, self.revision, self.objects, labeller="fake-labeller"):
                    put(robo_bus.map_objects_key(rid), m, t_ns + 2_000_000)
        out.sort(key=lambda e: e[2])
        return out

    _snapshot_dirty = True

    def _station(self, k: int, at: tuple[float, float], t_ns: int, put: Any) -> None:
        sid = k + 1
        yaw = 0.0
        self.stations.append(pb.Station(id=sid, pose=pb.Pose2D(x_m=at[0], y_m=at[1], yaw_rad=yaw), stamp_ns=t_ns,
                                        keyframe_ids=[2 * sid - 1, 2 * sid]))
        if sid > 1:
            a, b = self.stations[-2], self.stations[-1]
            self.edges.append(pb.StationEdge(from_id=a.id, to_id=b.id, kind="odometry", sigma_m=0.03,
                                             relative=pb.Pose2D(x_m=b.pose.x_m - a.pose.x_m,
                                                                y_m=b.pose.y_m - a.pose.y_m)))
        if sid == len(WAYPOINTS) - 1:                  # back at the start: the place is recognised
            self.edges.append(pb.StationEdge(from_id=sid, to_id=1, kind="match", sigma_m=0.05,
                                             relative=pb.Pose2D()))
        for j, pan in enumerate((-0.5, 0.5)):
            kid = 2 * sid - 2 + j + 1
            kf = pb.Keyframe(map_id=MAP_ID, id=kid, station_id=sid,
                             pose=pb.Pose2D(x_m=at[0], y_m=at[1], yaw_rad=yaw), pan_rad=pan,
                             capture_ns=t_ns - 20_000_000, capture_clock=pb.TIME_BASE_UTC, camera=CAMERA,
                             image_url=f"http://{self.robot}.local:8081/keyframes/{kid}.jpg",
                             map_revision=self.revision)
            self.keyframes.append(kf)
            put(robo_bus.map_keyframe_key(self.robot), kf, t_ns + 3_000_000)
        self._snapshot_dirty = True

    def _label(self, t_ns: int) -> None:
        """An object is labelled once the robot has been within VIEW_M of it."""
        have = {o.id for o in self.objects}
        for i, (name, conf, label, (cx, cy, sx, sy, yaw)) in enumerate(OBJECTS, 1):
            if i in have or not any(math.dist((s.pose.x_m, s.pose.y_m), (cx, cy)) <= VIEW_M + 0.4
                                    for s in self.stations):
                continue
            ids = [k.id for k in self.keyframes if math.dist((k.pose.x_m, k.pose.y_m), (cx, cy)) <= VIEW_M + 0.4]
            self.objects.append(pb.MapObject(id=i, label=label, confidence=conf, x_m=cx, y_m=cy, size_x_m=sx,
                                             size_y_m=sy, yaw_rad=yaw, height_m=0.0 if name == "rug" else 0.25,
                                             keyframe_ids=ids[:4], first_seen_ns=t_ns, last_seen_ns=t_ns))

    def publish_live(self, bus: robo_bus.Bus, seconds: float, speed: float = 1.0) -> None:
        """Run `messages(seconds)` on `bus` in real time (speed x), each on its key. Blocks until done."""
        t0 = time.time_ns()
        wall0 = time.monotonic()
        for key, msg, t_ns in self.messages(seconds, t0):
            delay = (t_ns - t0) / 1e9 / speed - (time.monotonic() - wall0)
            if delay > 0:
                time.sleep(delay)
            msg.header.Clear()
            bus.publish(key, msg)
