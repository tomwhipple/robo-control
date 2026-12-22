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
           ("rug", 0.66, "rug", (0.75, -0.75, 1.5, 0.5, 0.0)),
           ("leg", 0.40, "table leg", (0.35, 1.25, 0.08, 0.08, 0.0)),      # not established: a faint dot on the map
           ("bin 2", 0.70, "bin", (-0.5, 1.1, 0.3, 0.3, 0.0))]
SPLIT = (2, 5)                                      # the two bins (ids: places in OBJECTS): FakeLabeller's automatic split
CAMERA = pb.CameraModel(name="mast", width=640, height=480, fx=520.0, fy=520.0, cx=320.0, cy=240.0,
                        distortion_model="plumb_bob", distortion=[-0.08, 0.01, 0.0, 0.0, 0.0],
                        mount_x_m=0.06, mount_height_m=0.22, mount_pitch_rad=0.3)
MAP_ID = "room-1"
HOME_STAGE_M = 0.85                                   # a go-home run's staging spot: this far from the marker (rover-bot#149)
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

    def __init__(self, robot: str = "rover", tile_cells: int = slam.TILE_CELLS, map_id: str = MAP_ID,
                 image_base: str = "") -> None:
        """image_base: where the keyframes' pictures are served (robo/testing/keyframe_server.py); '' gives them
        the robot's address, where nothing answers."""
        assert tile_cells == slam.TILE_CELLS
        self.robot = robot
        self.map_id = map_id
        self.image_base = image_base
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
                map_id=self.map_id, map_revision=self.revision, stamp_ns=t_ns - 5_000_000, stamp_clock=pb.TIME_BASE_UTC,
                map_pose=pb.Pose2D(x_m=x, y_m=y, yaw_rad=yaw),
                odom_pose=pb.Pose2D(x_m=x + odom_drift, y_m=y - odom_drift, yaw_rad=yaw), covariance=cov,
                forward_mps=speed, turn_radps=0.0, surface_gains={"gain_left": 0.42, "gain_right": 0.40,
                                                                 "deadband_v": 0.9},
                state=pb.POSE_SLIPPING if slipping else pb.POSE_TRACKING, flags=flags,
                sources=(["wheels"] if speed > 0 else []) + ["camera", "imu"]), t_ns)     # what the rover reports: no sonar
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
                    for m in slam.tile_messages(self.map_id, self.revision, base, tiles, self.specs.values(),
                                                full=send_full, stamp_ns=t_ns):
                        put(robo_bus.map_tiles_key(rid), m, t_ns)
            if t >= next_snap or (self._snapshot_dirty):
                next_snap = t + snapshot_period_s
                self._snapshot_dirty = False
                for m in slam.station_messages(self.map_id, self.revision, self.stations, self.edges):
                    put(robo_bus.map_stations_key(rid), m, t_ns)
                self._label(t_ns)
                for m in slam.object_messages(self.map_id, self.revision, self.objects, labeller="fake-labeller"):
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
            pose = pb.Pose2D(x_m=at[0], y_m=at[1], yaw_rad=yaw)
            if self.image_base:
                from robo.testing.keyframe_server import keyframe_url
                url = keyframe_url(self.image_base, kid, pose, pan)
            else:
                url = f"http://{self.robot}.local:8081/keyframes/{kid}.jpg"
            kf = pb.Keyframe(map_id=self.map_id, id=kid, station_id=sid, pose=pose, pan_rad=pan,
                             capture_ns=t_ns - 20_000_000, capture_clock=pb.TIME_BASE_UTC, camera=CAMERA,
                             image_url=url, map_revision=self.revision)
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
        labeller = FakeLabeller(bus, self.robot)
        t0 = time.time_ns()
        wall0 = time.monotonic()
        for key, msg, t_ns in self.messages(seconds, t0):
            delay = (t_ns - t0) / 1e9 / speed - (time.monotonic() - wall0)
            if delay > 0:
                time.sleep(delay)
            msg.header.Clear()
            if isinstance(msg, pb.MapObjects):
                labeller.publish(msg)
            else:
                bus.publish(key, msg)


class FakeLabeller:
    """The labeller's end of a console's edits over the fake room (docs/labeller.md, "Operator edits"): it has split the two
    bins (SPLIT) by itself, says so in its `ObjectEditLog`, takes the split back when asked (OBJECT_EDIT_UNDO_SPLIT) and brings it
    back on an UNDO of that. Any other edit is refused, in words. `publish` sends the room's objects as the edits leave them."""

    def __init__(self, bus: robo_bus.Bus, robot: str) -> None:
        import threading
        self.bus, self.robot = bus, robot
        self.room: pb.MapObjects | None = None          # the newest objects of the room's script
        self.edits: list[pb.ObjectEditRecord] = []
        self.split_ns = 0
        self._lock = threading.Lock()                   # the script's thread publishes, the bus's takes the edits
        bus.subscribe(robo_bus.map_object_edit_key(robot), self._on_edit, pb.ObjectEdit)

    def _in_force(self) -> pb.ObjectEditRecord | None:
        return next((e for e in self.edits if e.kind == pb.OBJECT_EDIT_UNDO_SPLIT and not e.undone), None)

    def publish(self, msg: pb.MapObjects) -> None:
        with self._lock:
            if self.room is None or self.room.map_id != msg.map_id:
                self.edits, self.split_ns = [], 0
            self.room = msg
            self._send()

    def _send(self) -> None:
        out = pb.MapObjects()
        out.CopyFrom(self.room)
        by_id = {o.id: o for o in out.objects}
        log = pb.ObjectEditLog(map_id=out.map_id, edits=self.edits)
        if all(i in by_id for i in SPLIT):
            self.split_ns = self.split_ns or time.time_ns()
            a, b = (by_id[i] for i in SPLIT)
            undone = self._in_force() is not None
            log.splits.add(split_id=1, time_ns=self.split_ns, object_ids=[a.id] if undone else SPLIT,
                           keyframe_ids=sorted(set(a.keyframe_ids) & set(b.keyframe_ids))[:1], undone=undone)
            if undone:
                a.y_m = (a.y_m + b.y_m) / 2
                a.keyframe_ids[:] = sorted({*a.keyframe_ids, *b.keyframe_ids})
                a.operator_edited, a.merged_from[:] = True, [b.id]
                kept = [o for o in out.objects if o.id != b.id]
                del out.objects[:]
                out.objects.extend(kept)
        self.bus.publish(robo_bus.map_objects_key(self.robot), out)
        self.bus.publish(robo_bus.map_object_edits_key(self.robot), log)

    def _on_edit(self, _key: str, msg: pb.ObjectEdit) -> None:
        with self._lock:
            ack = pb.ObjectEditAck(map_id=msg.map_id, sender=msg.sender, edit_id=msg.edit_id)
            undo = self._in_force()
            rec = pb.ObjectEditRecord(sender=msg.sender, edit_id=msg.edit_id, kind=msg.kind, time_ns=time.time_ns())
            if msg.kind == pb.OBJECT_EDIT_UNDO_SPLIT and msg.undo_split_id == 1 and self.split_ns and undo is None:
                rec.undo_split_id, rec.object_ids[:], rec.result_ids[:] = 1, SPLIT, SPLIT[:1]
                ack.accepted, ack.detail, ack.object_ids[:] = True, "the split is undone", SPLIT[:1]
            elif msg.kind == pb.OBJECT_EDIT_UNDO and undo is not None and msg.undo_edit_id in (0, undo.edit_id):
                undo.undone = True
                rec.undo_edit_id, rec.result_ids[:] = undo.edit_id, SPLIT
                ack.accepted, ack.detail, ack.object_ids[:] = True, "undone", SPLIT
            elif msg.kind in (pb.OBJECT_EDIT_UNDO, pb.OBJECT_EDIT_UNDO_SPLIT):
                ack.refusal, ack.detail = pb.OBJECT_EDIT_REFUSAL_UNKNOWN_EDIT, "nothing to undo"
            else:
                ack.refusal, ack.detail = pb.OBJECT_EDIT_REFUSAL_BAD_REQUEST, "the fake labeller only undoes its own split"
            if ack.accepted:
                self.edits.append(rec)
                self._send()
            self.bus.publish(robo_bus.map_object_edit_ack_key(self.robot), ack)


class FakeTrail:
    """What a mapper keeps of the path it drove, as the rover's `Trail` does (rover-bot pi/slam/trail.hpp): a point every
    `step_m` or `step_rad`, a segment start after `break_segment()` or a step over `jump_m`, one revision for every change.
    `message()` is the `MapTrail` of it (docs/interfaces.md section 9). Safe to read from the thread that answers a query
    while the mapper's thread adds."""

    def __init__(self, step_m: float = 0.05, step_rad: float = math.radians(5.0), jump_m: float = 0.25,
                 capacity: int = 2048) -> None:
        import threading
        self.step_m, self.step_rad, self.jump_m, self.capacity = step_m, step_rad, jump_m, capacity
        self._lock = threading.Lock()
        self.revision = 0
        self.clear()

    def clear(self) -> None:
        with self._lock:
            self._pts: list[tuple[int, int, int, int]] = []        # x_mm, y_mm, flags, stamp_ns
            self._last: tuple[float, float, float] | None = None   # the last kept: x, y, yaw
            self._offered: tuple[float, float] | None = None
            self._break = True
            self.revision += 1

    def break_segment(self) -> None:
        with self._lock:
            self._break = True

    def add(self, x: float, y: float, yaw: float, stamp_ns: int, by_hand: bool = False) -> bool:
        with self._lock:
            jump = self._offered is not None and math.hypot(x - self._offered[0], y - self._offered[1]) > self.jump_m
            self._offered = (x, y)
            keep, start = False, False
            if self._last is None or self._break or jump:
                keep, start = True, True
            else:
                lx, ly, lyaw = self._last
                keep = (math.hypot(x - lx, y - ly) >= self.step_m
                        or abs(math.atan2(math.sin(yaw - lyaw), math.cos(yaw - lyaw))) >= self.step_rad)
            if not keep:
                return False
            if len(self._pts) >= self.capacity:
                del self._pts[: self.capacity // 2]
                self._pts[0] = (*self._pts[0][:2], self._pts[0][2] | pb.TRAIL_SEGMENT_START, self._pts[0][3])
            flags = (pb.TRAIL_SEGMENT_START if start else 0) | (pb.TRAIL_BY_HAND if by_hand else 0)
            self._pts.append((round(x * 1000), round(y * 1000), flags, stamp_ns))
            self._last, self._break = (x, y, yaw), False
            self.revision += 1
            return True

    def points(self) -> int:
        with self._lock:
            return len(self._pts)

    def message(self, map_id: str) -> pb.MapTrail:
        with self._lock:
            pts = list(self._pts)
            rev = self.revision
        msg = pb.MapTrail(map_id=map_id, revision=rev, spacing_m=self.step_m, x_mm=[p[0] for p in pts],
                          y_mm=[p[1] for p in pts], flags=[p[2] for p in pts], stamp_clock=pb.TIME_BASE_UTC)
        if pts:
            msg.first_stamp_ns, msg.last_stamp_ns = pts[0][3], pts[-1][3]
        return msg


# -- the mapper's service: explore, stop, new map, save (docs/interfaces.md §10) -----------------------------------------
DEFAULT_LIMITS = dict(time_limit_s=600.0, speed_cap_mps=0.15)
DEFAULT_BOX = (-3.0, -3.0, 3.0, 3.0)
TAKE_WAIT_S = 3.0
FINISH_S = 0.6                                       # zero, HOME, RELEASE


class FakeMapper:
    """A fake robot's mapper as the robot answers the console (rover-bot's roverslam does the same on the rover).

    It publishes the room's pose and map like `FakeSlam`, but the robot only moves while a run is on: idle, the pose
    stays at the start and the map is empty; exploring, the room is driven round as `FakeSlam` drives it, the map
    grows, and the status says what is going on (state, activity, frontiers left, time, the limits). The commands:

    * explore: refused when someone holds control, a Stop is latched, `pose_lost` or `map_unverified` is set (tests set
      them), or it already explores; otherwise it asks for control as an agent (a `Controller`), drives while it holds
      it, and ends at once, without resuming, when a person takes control or stops the robot.
    * stop exploring: zero, HOME, RELEASE, then ENDED (stopped by request).
    * go home (rover-bot#149): the explore rules for a start; then, from where the robot stands, a straight drive to the
      origin in the phases `approach`, `search` and `final` (`MapStatus.home_phase`), parked at pose (0, 0, 0), ENDED
      `END_DONE` with `home_phase` "parked", `home_seen` (`home_seen=` of the constructor) and a park error of 5 cm (35 cm
      when the marker is not seen). `home_blocked=True`: ENDED `END_BLOCKED`, "no known way home".
    * new map: a new map id, the room unknown again, the pose back at the start.
    * save: the map is kept under the name; `saved_revision` rises, and the name is listed in `saved_maps`.
    * set off limits: the whole list of rectangles is replaced (all or nothing, by `mapcontrol.off_limits_problem`),
      said in every status (`off_limits`) and drawn into the `off_limits` layer, which is published at once at the
      newest revision of the map (a fake's shortcut: the rover makes it a revision of its own). The list belongs to the
      map: a new map starts with none, a saved one keeps its own.
    * load: refused while exploring, without a map store, or for a name never saved (`REFUSAL_NO_SUCH_MAP`);
      otherwise the saved map's id and off-limits list come back, the room unknown again, and the map is unverified
      (as on the rover, a continued map is not explored from until the robot's place on it has been checked).
    * join (rover-bot#164): two saved maps into a new saved one, or with `dry_run` only the verdict; refused while a run
      or another join is on, for a name never saved; `MapStatus.join` says it runs for `join_s`, then carries the verdict
      of `join_plan` (B's transform into A's frame, the matches, the home), which is the reply. An operator's alignment is
      checked against that plan (`_judge_alignment`), and ignored with `knows_align` False (an older mapper). See `_join`.
    * continue from here (rover-bot#164, MAP_COMMAND_JOIN_AND_CONTINUE): refused as a join is, and while the pose is lost or
      unverified, for an A that is the map being built (`REFUSAL_BAD_NAME`); otherwise the map being built is saved (under
      `join_b`, else its name, else its map id) and joined to A as above; the report carries the robot's pose through the plan's
      transform (`continue_here`, `carried_*`), and unless a dry run the mapper restarts onto the joined map with that pose,
      verified (`continued`). `join_moves=True`: the robot moved meanwhile, the joined map is saved and not gone on with
      (`REFUSAL_NOT_CONTINUED`; with `knows_not_continued` False an older mapper's `REFUSAL_NONE`). See `_join_and_continue`.

    * the explore director (docs/interfaces.md section 11): a run whose limits ask for `DIRECTOR_EXTERNAL` stops before each
      leg of the route and offers an `ExploreCandidates` (one candidate for each leg of the route still to drive, the
      nearest marked `own_choice`), standing still for up to `wait_s`. A valid `ExploreChoice` in time is "taken"
      (`CHOICE_DIRECTOR`); otherwise the nearest is (`CHOICE_ONBOARD_LATE`, `_INVALID` or `_NONE_HEARD`), and the status says
      which and why. The route itself does not change (it is a script): what is faked is the exchange. `offers`,
      `choices` and `resolved` record it for the tests; `stop_ids` are candidate ids whose legs "stop short".

    `speed` runs the room's clock faster than real time. One thread does everything but the bus callbacks, which only
    queue commands."""

    TICK_S = 0.05
    T0_NS = 10_000_000_000       # the script's first moment (stamps inside it look back a few ms: they stay positive)

    def __init__(self, bus: robo_bus.Bus, description: Any, *, speed: float = 1.0, pose_lost: bool = False,
                 map_unverified: bool = False, has_map_store: bool = True, image_base: str = "",
                 wait_s: float = 2.0, stop_ids: tuple[int, ...] = (), restart_s: float = 0.0,
                 home_seen: bool = True, home_blocked: bool = False, home_map: bool = True,
                 trail_period_s: float = 10.0) -> None:
        import queue
        import threading

        from robo.controller import Controller

        # New map and Load: the rover's roverslam ends and is started again, and says nothing meanwhile. `restart_s` is
        # how long (real seconds); 0 makes the change at once.
        self.restart_s = restart_s
        # A threading.Event a test may set before an explore starts: the run then stays in its first activity
        # (STARTING, control held) until the test sets the event. The status of that moment lasts a few
        # milliseconds at full speed, and a tool that polls the status sees it or not by how busy the machine
        # is; a test that needs the tool to print it holds it here until the line is out (robo-control#155).
        self.start_hold = None
        self._silent_until = 0.0
        self._after_restart = None
        self.bus = bus
        self.d = description
        self.robot = description.id
        self.speed = speed
        self.pose_lost = pose_lost
        self.confirmed_at_home = False      # the last CONFIRM_POSE said the robot is on the home marker
        self.map_unverified = map_unverified
        self.has_map_store = has_map_store
        self.image_base = image_base
        self.controller = Controller(bus, description, role=pb.ROLE_AGENT, label="explorer",
                                     controller_id="fake-mapper-explore")
        self.commands: "queue.Queue[pb.MapCommand]" = queue.Queue()
        self.seen_ids: set[int] = set()
        self.status_log: list[pb.MapStatus] = []
        self._threading = threading
        self._stop_evt = threading.Event()
        self._thread = threading.Thread(target=self._run, name="fake-mapper", daemon=True)
        # the map's origin is the home marker (`home_map`), the home fixes applied to it, and the path driven (MapTrail)
        self.home_map = home_map
        self.home_fixes = 0
        self.home_fix_shift_m = 0.0
        self._home_fix_t = 0.0
        self.sensors: list[pb.SensorStatus] = []                 # the mapper's word on each sensor (empty: an old rover's, which says none)
        self.no_gyro_run = False                                  # a run going ahead without the gyro
        self.home_stage: tuple[float, float] | None = None      # a go-home run's staging spot, while approach or search
        self.trail = FakeTrail()
        self._mirror = slam.MapMirror()                           # the map as published so far: what a query on the tiles gets
        self._mirror_lock = threading.Lock()
        self.trail_period_s = trail_period_s                      # at most one MapTrail this often (real seconds)
        self._trail_published = (-1, "")                          # (revision, map id) last sent
        self._trail_next_t = 0.0
        self._maps = 1
        self.labeller = FakeLabeller(bus, self.robot)
        self._reset_world(MAP_ID)
        self.state = pb.EXPLORE_IDLE
        self.activity = pb.ACTIVITY_NONE
        self.end = pb.END_NONE
        self.end_text = ""
        self.refusal = pb.REFUSAL_NONE
        self.limits = pb.ExploreLimits(has_box=True, box_min_x_m=DEFAULT_BOX[0], box_min_y_m=DEFAULT_BOX[1],
                                       box_max_x_m=DEFAULT_BOX[2], box_max_y_m=DEFAULT_BOX[3], **DEFAULT_LIMITS)
        # going home (rover-bot#149): what the fake's marker does, and the run's state
        self.home_seen = home_seen
        self.home_blocked = home_blocked
        self._mode = "explore"
        self.home_phase = ""
        self.home_park_error_m = 0.0
        self.home_seen_now = False
        self._home: dict | None = None
        self.reply = (0, pb.MAP_COMMAND_UNSPECIFIED, False, pb.REFUSAL_NONE, "")
        # joining saved maps (rover-bot#164): how long a join takes (real seconds), and what it finds; "refuse" set: refused
        # with those words (the rover's carry slam-join's numbers)
        self.join_s = 0.0
        self.join_plan: dict[str, Any] = {"x": 0.12, "y": -0.04, "heading": math.radians(3.0), "used": 14, "left_out": 3,
                                          "home": True, "refuse": "", "needs_align": False}
        self.knows_align = True        # False: a mapper from before an operator's alignment, which ignores one
        # continuing from a join (MAP_COMMAND_JOIN_AND_CONTINUE): `join_moves` True is a robot that moved while the join was computed
        # (the joined map is saved, not gone on with); the pose at B's save, in B's frame, is what the join carries
        self.join_moves = False
        self.knows_not_continued = True   # False: a mapper from before REFUSAL_NOT_CONTINUED, which answers NONE
        self._carry_from = (0.0, 0.0, 0.0)
        self.join_report: pb.MapJoinReport | None = None
        self._join_pending: tuple[pb.MapCommand, float] | None = None
        self.map_name = ""
        self.saved_revision = 0
        self.off_limits: list[tuple[float, float, float, float]] = []
        self.saved: dict[str, tuple[str, list[tuple[float, float, float, float]]]] = {}   # name: (map id, off limits)
        # A saved map's grid, as a query naming it gets it (MapRequest.saved_map, rover-bot#164): its occupancy when it was saved.
        # `serves_saved_maps` False is a mapper from before that, which answers such a query with the map it is on.
        self.saved_grids: dict[str, tuple[str, int, list[tuple[int, int, str, np.ndarray]]]] = {}   # name: (map id, revision, tiles)
        self.serves_saved_maps = True
        self.saved_map_requests: list[str] = []
        self._off_tiles: set[tuple[int, int]] = set()     # tiles whose off_limits layer has been published non-empty
        self.map_revision = 0                              # the newest MapTiles revision published
        self.vt = 0.0                      # the room's clock: runs only while a run is on
        self.run_t0 = 0.0
        self.explore_s = 0.0
        self.phase = ""                    # "", "taking", "driving", "finishing"
        self._phase_t0 = 0.0
        self._finish_reason: tuple[int, str] | None = None
        self._last_status_key: tuple | None = None
        self._last_status_t = 0.0
        self._next_pose_t = 0.0
        self.published_pose = 0
        # the explore director's exchange
        self.wait_s = wait_s
        self.stop_ids = set(stop_ids)
        self.offers: list[pb.ExploreCandidates] = []
        self.choices: list[pb.ExploreChoice] = []           # every ExploreChoice heard, in arrival order
        self.resolved: list[tuple[int, int, int, str]] = []    # decision id, candidate taken, ChoiceSource, reason
        self._inbox_choices: "queue.Queue[tuple[pb.ExploreChoice, float]]" = queue.Queue()
        self._offer: tuple[pb.ExploreCandidates, float] | None = None     # the offer being waited on, its deadline
        self._offered_legs: set[int] = set()
        self._director_heard = False
        self._cand_tries: dict[int, list[int]] = {}
        self._choice_status: tuple[int, str, int, int] = (pb.CHOICE_SOURCE_UNSPECIFIED, "", 0, 0)
        # a console that joins late asks for the path so far, as it asks for the tiles
        bus.serve(robo_bus.map_tiles_key(self.robot), self._whole_map, pb.MapRequest)
        bus.serve(robo_bus.map_trail_key(self.robot), lambda _req: self.trail.message(self.map_id), pb.MapRequest)
        bus.subscribe(robo_bus.map_command_key(self.robot), self._on_command, pb.MapCommand)
        bus.subscribe(robo_bus.map_choice_key(self.robot), lambda _k, m: self._inbox_choices.put((m, time.monotonic())),
                      pb.ExploreChoice)

    # -- the world -----------------------------------------------------------------------------------
    def _reset_world(self, map_id: str) -> None:
        self.slam = FakeSlam(robot=self.robot, map_id=map_id, image_base=self.image_base)
        self.map_id = map_id
        self.map_revision = 0
        self.trail.clear()                          # a new or loaded map has no path yet
        with self._mirror_lock:
            self._mirror = slam.MapMirror()
        self.home_fixes, self.home_fix_shift_m = 0, 0.0
        self._off_tiles = set()
        self.legs = FakeSlam(robot=self.robot).route()
        self.script = self.slam.messages(self.legs[-1].t1 + 2.0, self.T0_NS)   # (key, message, t_ns) from T0_NS
        self.script_i = 0
        self.vt = 0.0
        self._start_pose = next(m for k, m, _ in self.script if isinstance(m, pb.PoseEstimate))
        self._last_pose = self._start_pose

    @property
    def route_end_s(self) -> float:
        return self.legs[-1].t1

    # -- lifecycle -----------------------------------------------------------------------------------
    def start(self) -> "FakeMapper":
        self._thread.start()
        return self

    def close(self) -> None:
        self._stop_evt.set()
        self._thread.join(2)
        if self.controller.holds_control:
            self.controller.shutdown("fake mapper closed")

    def _on_command(self, _key: str, msg: pb.MapCommand) -> None:
        self.commands.put(msg)

    # -- the loop ------------------------------------------------------------------------------------
    def _run(self) -> None:
        last = time.monotonic()
        while not self._stop_evt.wait(self.TICK_S):
            now = time.monotonic()
            dt, last = now - last, now
            if self._after_restart is not None:
                if now < self._silent_until:
                    continue                          # restarting: nothing is published and no command is read
                after, self._after_restart = self._after_restart, None
                after()
                self._publish_status(now, force=True)
            while not self.commands.empty():
                self._handle(self.commands.get_nowait(), now)
            self._join_step(now)
            self._step(now, dt)
            self._publish_trail(now)
            self._publish_status(now)

    # -- commands ------------------------------------------------------------------------------------
    def _answer(self, cmd: pb.MapCommand, accepted: bool, refusal: int = pb.REFUSAL_NONE, text: str = "") -> None:
        self.reply = (cmd.request_id, cmd.kind, accepted, refusal, text)

    def _handle(self, cmd: pb.MapCommand, now: float) -> None:
        if cmd.request_id in self.seen_ids:
            return                                       # each request is acted on once
        self.seen_ids.add(cmd.request_id)
        from robo import mapcontrol
        exploring = self.state == pb.EXPLORE_EXPLORING
        if cmd.kind == pb.MAP_COMMAND_EXPLORE:
            self._explore(cmd, now)
        elif cmd.kind == pb.MAP_COMMAND_GO_HOME:
            self._go_home(cmd, now)
        elif cmd.kind == pb.MAP_COMMAND_STOP_EXPLORING:
            if not exploring:
                self._answer(cmd, False, pb.REFUSAL_NONE, "not exploring")
            else:
                self._answer(cmd, True, text="stopping")
                self._finish(pb.END_STOPPED_BY_REQUEST, "stopped by request", now)
        elif cmd.kind == pb.MAP_COMMAND_NEW_MAP:
            if exploring:
                self._answer(cmd, False, pb.REFUSAL_BUSY, "stop exploring first")
            else:
                self._maps += 1
                new_id = f"room-{self._maps}"

                def begin(new_id=new_id) -> None:
                    self._reset_world(new_id)
                    self.map_name, self.saved_revision, self.off_limits = "", 0, []

                self._answer(cmd, True, text=f"new map {new_id}")
                self._restart(begin, now)
        elif cmd.kind == pb.MAP_COMMAND_SAVE_MAP:
            problem = mapcontrol.name_problem(cmd.name)
            if not self.has_map_store:
                self._answer(cmd, False, pb.REFUSAL_NO_MAP_STORE, "the robot keeps no saved maps")
            elif problem:
                self._answer(cmd, False, pb.REFUSAL_BAD_NAME, problem)
            else:
                self._save_as(cmd.name.strip())
                self._answer(cmd, True, text=f"saved {self.map_id} as {self.map_name!r}, revision {self.saved_revision}")
        elif cmd.kind == pb.MAP_COMMAND_SET_OFF_LIMITS:
            rects = mapcontrol.rects_of(cmd.off_limits)
            problem = mapcontrol.off_limits_problem(rects)
            if problem:
                self._answer(cmd, False, pb.REFUSAL_BAD_OFF_LIMITS, problem)
            else:
                self.off_limits = [tuple(round(v, 4) for v in r) for r in rects]   # type: ignore[misc]
                self._publish_off_limits()
                n = len(self.off_limits)
                self._answer(cmd, True, text=f"{n} off-limits rectangle{'' if n == 1 else 's'}" if n else "no off-limits rectangles")
        elif cmd.kind == pb.MAP_COMMAND_LOAD_MAP:
            name = cmd.name.strip()
            problem = mapcontrol.name_problem(name)
            if exploring:
                self._answer(cmd, False, pb.REFUSAL_BUSY, "stop exploring first")
            elif not self.has_map_store:
                self._answer(cmd, False, pb.REFUSAL_NO_MAP_STORE, "the robot keeps no saved maps")
            elif problem:
                self._answer(cmd, False, pb.REFUSAL_BAD_NAME, problem)
            elif name not in self.saved:
                self._answer(cmd, False, pb.REFUSAL_NO_SUCH_MAP, f"no saved map called {name!r}")
            else:
                map_id, rects = self.saved[name]

                def begin(map_id=map_id, rects=rects, name=name) -> None:
                    self._reset_world(map_id)
                    self.map_name, self.off_limits, self.map_unverified = name, list(rects), not at_home
                    self._publish_off_limits()

                at_home = cmd.at_home
                if at_home:
                    self._answer(cmd, True, text=f"going on with {name!r} ({map_id}) with the robot on the home marker: "
                                                 f"its place on the map is the operator's word")
                else:
                    self._answer(cmd, True, text=f"going on with {name!r} ({map_id}): its place on the map is unverified")
                self._restart(begin, now)
        elif cmd.kind == pb.MAP_COMMAND_JOIN_MAPS:
            self._join(cmd, now, exploring)
        elif cmd.kind == pb.MAP_COMMAND_JOIN_AND_CONTINUE:
            self._join_and_continue(cmd, now, exploring)
        elif cmd.kind == pb.MAP_COMMAND_CONFIRM_POSE:
            if exploring:
                self._answer(cmd, False, pb.REFUSAL_BUSY, "stop exploring first")
            elif not cmd.at_home and not self.map_unverified and not self.pose_lost:
                self._answer(cmd, True, text="the pose is already verified: nothing changed")
            else:
                # (rover-bot#46) the word finds a LOST pose again, and at_home also puts the pose on the map's origin
                self.confirmed_at_home = bool(cmd.at_home)
                self.map_unverified = False
                self.pose_lost = False
                self._answer(cmd, True, text=("pose set to the home marker by the operator: exploring may start" if cmd.at_home
                                              else "pose confirmed by the operator: exploring may start"))
        else:
            self._answer(cmd, False, pb.REFUSAL_NOT_SUPPORTED, "unknown command")
        self._publish_status(now, force=True)

    def _save_as(self, name: str) -> None:
        """The map being built kept under `name` (a save, and B of a continue from a join): `saved_revision` rises, the name is
        listed in saved_maps, and its grid is kept for a query naming it."""
        self.map_name, self.saved_revision = name, self.saved_revision + 1
        self.saved.pop(self.map_name, None)
        self.saved[self.map_name] = (self.map_id, list(self.off_limits))
        with self._mirror_lock:
            m = self._mirror
            grid = [(tx, ty, layer, cells.copy()) for (layer, tx, ty), cells in m.tiles.items()
                    if layer == "occupancy" and m.map_id == self.map_id]
        self.saved_grids[self.map_name] = (self.map_id, self.saved_revision, grid)

    def _join(self, cmd: pb.MapCommand, now: float, exploring: bool) -> None:
        """MAP_COMMAND_JOIN_MAPS (rover-bot#164) as the rover's mapper answers it: refused at once while a run is on, while
        another join runs, without a map store, for a name not saved; otherwise MapStatus.join says it is running for
        `join_s` real seconds, then the verdict (`join_plan`) comes as the reply, a saved join is listed in saved_maps, and
        `load_joined` restarts onto it as a load does."""
        from robo import mapcontrol
        a, b, name = cmd.join_a.strip(), cmd.join_b.strip(), cmd.name.strip()
        bad = [f"{what}: {mapcontrol.name_problem(n)}" for what, n in (("A", a), ("B", b), ("the name", name))
               if (n or what != "the name") and mapcontrol.name_problem(n)]
        missing = [n for n in (a, b) if n not in self.saved]
        refusal: tuple[int, str] | None = None
        if exploring:
            refusal = (pb.REFUSAL_BUSY, "stop exploring first: a join is refused while a run is on")
        elif self._join_pending is not None:
            refusal = (pb.REFUSAL_BUSY, "another join is being computed")
        elif not self.has_map_store:
            refusal = (pb.REFUSAL_NO_MAP_STORE, "the robot keeps no saved maps")
        elif bad:
            refusal = (pb.REFUSAL_BAD_NAME, bad[0])
        elif cmd.has_align and self.knows_align and mapcontrol.align_problem(
                (cmd.align_x_m, cmd.align_y_m, cmd.align_heading_rad)):
            refusal = (pb.REFUSAL_BAD_ALIGNMENT,
                       mapcontrol.align_problem((cmd.align_x_m, cmd.align_y_m, cmd.align_heading_rad)))
        elif missing:
            refusal = (pb.REFUSAL_NO_SUCH_MAP, f"no saved map called {missing[0]!r}")
        if refusal is not None:
            self._answer(cmd, False, refusal[0], refusal[1])
            return
        self._start_join(cmd, now, a, b, name)

    def _start_join(self, cmd: pb.MapCommand, now: float, a: str, b: str, name: str) -> None:
        """A join that is not refused at once: MapStatus.join says it runs (with the alignment as taken) for `join_s`."""
        from robo import mapcontrol
        result = name or mapcontrol.join_default_name(a, b)
        self.join_report = pb.MapJoinReport(request_id=cmd.request_id, running=True, dry_run=cmd.dry_run, map_a=a,
                                            map_b=b, result_name=result,
                                            continue_here=cmd.kind == pb.MAP_COMMAND_JOIN_AND_CONTINUE)
        if cmd.has_align and self.knows_align:
            r = self.join_report
            r.has_align, r.align_x_m, r.align_y_m = True, cmd.align_x_m, cmd.align_y_m
            r.align_heading_rad = math.remainder(cmd.align_heading_rad, 2 * math.pi)
        self._join_pending = (cmd, now + self.join_s)

    def _join_and_continue(self, cmd: pb.MapCommand, now: float, exploring: bool) -> None:
        """MAP_COMMAND_JOIN_AND_CONTINUE (rover-bot#164), "continue map A from here", as the rover's mapper answers it: refused at
        once while a run is on or another join runs (BUSY), without a map store, while the pose is LOST or unverified (there is no
        pose to carry), for a name that is not usable or an A that is the map being built (BAD_NAME), an alignment that is not
        usable, an A never saved. Otherwise the map being built is saved under `join_b` (else the name it has, else its map id) as a
        save does, the robot's pose at that moment is kept, and the join runs as `_join`'s does. `_join_step` carries the pose
        through the plan's transform and, unless a dry run or `join_moves` (the robot moved while the join was computed), restarts
        onto the joined map with the carried pose, verified."""
        from robo import mapcontrol
        a, here, name = cmd.join_a.strip(), cmd.join_b.strip(), cmd.name.strip()
        b = here or self.map_name or self.map_id
        bad = [f"{what}: {mapcontrol.name_problem(n)}" for what, n in (("A", a), ("B", here), ("the name", name))
               if (n or what == "A") and mapcontrol.name_problem(n)]
        align = (cmd.align_x_m, cmd.align_y_m, cmd.align_heading_rad)
        refusal: tuple[int, str] | None = None
        if exploring:
            refusal = (pb.REFUSAL_BUSY, "stop exploring first: a join is refused while a run is on")
        elif self._join_pending is not None:
            refusal = (pb.REFUSAL_BUSY, "another join is being computed")
        elif not self.has_map_store:
            refusal = (pb.REFUSAL_NO_MAP_STORE, "the robot keeps no saved maps")
        elif self.pose_lost:
            refusal = (pb.REFUSAL_POSE_LOST, "the pose is lost: there is no pose to carry into the joined map")
        elif self.map_unverified:
            refusal = (pb.REFUSAL_MAP_UNVERIFIED, "the map was continued without a check of where the robot is: confirm the pose first")
        elif bad:
            refusal = (pb.REFUSAL_BAD_NAME, bad[0])
        elif a == self.map_name:
            refusal = (pb.REFUSAL_BAD_NAME, f"{a!r} is the map being built: continue another saved map")
        elif b == a:
            refusal = (pb.REFUSAL_BAD_NAME, f"the map being built cannot be saved under A's name {a!r}")
        elif cmd.has_align and self.knows_align and mapcontrol.align_problem(align):
            refusal = (pb.REFUSAL_BAD_ALIGNMENT, mapcontrol.align_problem(align))
        elif a not in self.saved:
            refusal = (pb.REFUSAL_NO_SUCH_MAP, f"no saved map called {a!r}")
        if refusal is not None:
            self._answer(cmd, False, refusal[0], refusal[1])
            return
        self._save_as(b)
        p = self._last_pose.map_pose
        self._carry_from = (p.x_m, p.y_m, p.yaw_rad)
        self._start_join(cmd, now, a, b, name)

    @staticmethod
    def _carry(r: pb.MapJoinReport, plan: dict[str, Any], pose: tuple[float, float, float]) -> None:
        """The robot's pose in B's frame carried into the joined map's (A's): A's pose = T o B's pose, T the plan's transform."""
        x, y, heading = pose
        c, s = math.cos(plan["heading"]), math.sin(plan["heading"])
        r.has_carried_pose = True
        r.carried_x_m, r.carried_y_m = plan["x"] + c * x - s * y, plan["y"] + s * x + c * y
        r.carried_heading_rad = math.remainder(heading + plan["heading"], 2 * math.pi)
        r.carried_sd_m, r.carried_sd_heading_rad = 0.05, math.radians(2.0)

    @staticmethod
    def _judge_alignment(r: pb.MapJoinReport, plan: dict[str, Any], solved: tuple[float, float, float]) -> None:
        """An operator's alignment against the plan, as the rover's join judges one (its map_join.hpp align_check): over 0.94 m or 19
        degrees (a chi-square of 14.2 at 0.25 m and 5 degrees) from where the evidence puts B, the join is refused. A plan with
        "needs_align" is one the matches alone are too thin for: refused without an alignment, and with one it decides."""
        needs = bool(plan.get("needs_align"))
        if plan.get("refuse"):
            return
        if not r.has_align:
            if needs:
                plan["refuse"] = "too little evidence: matches: 3 matches (1 of them one place) from 1 stations of B; too thin alone"
                r.has_transform = False
                r.ClearField("t_x_m"), r.ClearField("t_y_m"), r.ClearField("t_heading_rad")
            return
        off = math.hypot(plan["x"] - r.align_x_m, plan["y"] - r.align_y_m)
        turn = math.remainder(plan["heading"] - r.align_heading_rad, 2 * math.pi)
        chi2 = (off / 0.25) ** 2 + (math.degrees(turn) / 5.0) ** 2
        refused = chi2 > 14.2
        if refused:
            plan["refuse"] = (f"the operator's alignment is contradicted: the evidence puts B at ({plan['x']:.3f}, {plan['y']:.3f}) m, "
                              f"{off:.2f} m and {math.degrees(turn):.1f} deg from where the operator put it "
                              f"(chi-square {chi2:.1f}, the limit 14.2)")
            if needs:                                        # (the evidence alone places nothing: no transform to show)
                r.has_transform = False
                r.ClearField("t_x_m"), r.ClearField("t_y_m"), r.ClearField("t_heading_rad")
                return
        x, y, heading = (plan["x"], plan["y"], plan["heading"]) if refused else solved
        r.align_decided = needs
        r.has_align_off, r.align_off_m = True, math.hypot(x - r.align_x_m, y - r.align_y_m)
        r.align_off_heading_rad = math.remainder(heading - r.align_heading_rad, 2 * math.pi)

    def _join_step(self, now: float) -> None:
        if self._join_pending is None or now < self._join_pending[1]:
            return
        cmd, _ = self._join_pending
        self._join_pending = None
        plan = dict(self.join_plan)
        r = self.join_report
        r.running = False
        r.has_transform, r.t_x_m, r.t_y_m, r.t_heading_rad = True, plan["x"], plan["y"], plan["heading"]
        r.t_sd_m, r.t_sd_heading_rad = 0.04, math.radians(1.5)
        r.matches_used, r.matches_left_out, r.home_used = plan["used"], plan["left_out"], plan["home"]
        r.stations_a, r.stations_b, r.seconds = 12, 9, round(self.join_s, 2)
        # where the joined graph's solve put B's origin: near the claim's (the plan's "solved", else a few mm from it)
        sx, sy, sh = plan.get("solved", (plan["x"] + 0.008, plan["y"] - 0.005, plan["heading"] + math.radians(0.2)))
        self._judge_alignment(r, plan, (sx, sy, sh))
        if not plan.get("refuse"):
            r.has_solved_origin, r.b_origin_x_m, r.b_origin_y_m, r.b_origin_heading_rad = True, sx, sy, sh
        continuing = cmd.kind == pb.MAP_COMMAND_JOIN_AND_CONTINUE
        if plan.get("refuse"):
            r.joined = False
            r.stations_a = r.stations_b = 0
            self._answer(cmd, False, pb.REFUSAL_JOIN_REFUSED, plan["refuse"])
        elif cmd.dry_run:
            r.joined = True
            if continuing:
                self._carry(r, plan, self._carry_from)
                self._answer(cmd, True, text=f"would join {r.map_a!r} and {r.map_b!r} as {r.result_name!r} with the robot at "
                                             f"({r.carried_x_m:.2f}, {r.carried_y_m:.2f}) m: only {r.map_b!r} saved")
            else:
                self._answer(cmd, True, text=f"would join {r.map_a!r} and {r.map_b!r} as {r.result_name!r}: nothing saved")
        else:
            r.joined = True
            self._maps += 1
            map_id = f"join-{self._maps}"
            self.saved.pop(r.result_name, None)
            self.saved[r.result_name] = (map_id, [])
            a_grid = self.saved_grids.get(r.map_a)            # (a fake's join: A's grid; the rover's has both, in A's frame)
            self.saved_grids[r.result_name] = (map_id, 1, list(a_grid[2]) if a_grid else [])
            if continuing:
                self._carry(r, plan, self._carry_from)
                if self.join_moves:
                    self._answer(cmd, False, pb.REFUSAL_NOT_CONTINUED if self.knows_not_continued else pb.REFUSAL_NONE,
                                 f"joined as {r.result_name!r} ({map_id}); not continued: the robot moved while the join was computed")
                else:
                    r.continued = True
                    name, carried = r.result_name, (r.carried_x_m, r.carried_y_m, r.carried_heading_rad)

                    def begin_here(map_id=map_id, name=name, carried=carried) -> None:
                        self._reset_world(map_id)
                        self.map_name, self.off_limits, self.map_unverified = name, [], False   # verified by the join
                        self._set_home_pose(carried, 0.0)
                        self._publish_off_limits()

                    self._answer(cmd, True, text=f"joined as {name!r} ({map_id}) and continuing from here: the mapper restarts")
                    self._restart(begin_here, now)
            elif cmd.load_joined:
                name = r.result_name

                def begin(map_id=map_id, name=name) -> None:
                    self._reset_world(map_id)
                    self.map_name, self.off_limits, self.map_unverified = name, [], True
                    self._publish_off_limits()

                self._answer(cmd, True, text=f"joined as {name!r} ({map_id}) and loading it: the mapper restarts")
                self._restart(begin, now)
            else:
                self._answer(cmd, True, text=f"joined {r.map_a!r} and {r.map_b!r} as {r.result_name!r} ({map_id})")
        self._publish_status(now, force=True)

    def _restart(self, begin, now: float) -> None:
        """Make a new or loaded map: at once, or as roverslam does it, by going silent for `restart_s` first."""
        if self.restart_s <= 0:
            begin()
        else:
            self._after_restart, self._silent_until = begin, now + self.restart_s

    def _go_home(self, cmd: pb.MapCommand, now: float) -> None:
        """MAP_COMMAND_GO_HOME: the same start rules as an explore (control, Stop, pose, map), the time limit and the speed cap
        of the command apply, its box does not. The fake "drives" a straight line from where it stands to the map's origin
        in three phases (approach, search, final) and parks: `home_seen` says whether its marker was seen, `home_blocked`
        that there is no known way (the run ends BLOCKED, "no known way home")."""
        from robo import mapcontrol
        if self.state == pb.EXPLORE_EXPLORING:
            return self._answer(cmd, False, pb.REFUSAL_ALREADY_EXPLORING, "already on a run")
        limits = pb.ExploreLimits(time_limit_s=cmd.limits.time_limit_s, speed_cap_mps=cmd.limits.speed_cap_mps)
        refusal, text = self._start_refusal(mapcontrol.limits_problem(limits))
        if refusal:
            self._answer(cmd, False, refusal, text)
            self.state, self.activity, self.end, self.end_text = pb.EXPLORE_ENDED, pb.ACTIVITY_NONE, pb.END_REFUSED, text
            self.refusal = refusal
            return
        lim = pb.ExploreLimits(has_box=True, box_min_x_m=DEFAULT_BOX[0], box_min_y_m=DEFAULT_BOX[1],
                               box_max_x_m=DEFAULT_BOX[2], box_max_y_m=DEFAULT_BOX[3], **DEFAULT_LIMITS)
        if cmd.limits.time_limit_s:
            lim.time_limit_s = cmd.limits.time_limit_s
        if cmd.limits.speed_cap_mps:
            lim.speed_cap_mps = min(cmd.limits.speed_cap_mps, DEFAULT_LIMITS["speed_cap_mps"])
        lim.director = pb.DIRECTOR_ONBOARD
        self.limits = lim
        self._begin_run(now, "home")
        self._answer(cmd, True, text="going home")

    def _start_refusal(self, limits_problem: str) -> tuple[int, str]:
        """Why a run (explore or go home) cannot start now, as (refusal, words), or (REFUSAL_NONE, "")."""
        cs = self.controller.control_state
        refusal, text = pb.REFUSAL_NONE, ""
        if limits_problem:
            refusal, text = pb.REFUSAL_BAD_LIMITS, limits_problem
        elif cs is None:
            refusal, text = pb.REFUSAL_ROBOT_UNFIT, "no control state from the robot"
        elif cs.holder_id:
            refusal, text = pb.REFUSAL_CONTROL_HELD, f"control is held by {cs.holder_label or cs.holder_id}"
        elif cs.stopped:
            refusal, text = pb.REFUSAL_STOP_LATCHED, "a Stop is latched"
        elif self.pose_lost:
            refusal, text = pb.REFUSAL_POSE_LOST, "the pose is lost"
        elif self.map_unverified:
            refusal, text = pb.REFUSAL_MAP_UNVERIFIED, "the map was continued without a check of where the robot is"
        return refusal, text

    def _begin_run(self, now: float, mode: str) -> None:
        self._mode = mode
        self._offer, self._offered_legs, self._director_heard, self._cand_tries = None, set(), False, {}
        self.offers, self.choices, self.resolved = [], [], []
        self._choice_status = (pb.CHOICE_SOURCE_UNSPECIFIED, "", 0, 0)
        self.home_phase, self.home_park_error_m, self.home_seen_now = "", 0.0, False
        self._home = None
        while not self._inbox_choices.empty():
            self._inbox_choices.get_nowait()
        self.state, self.activity, self.end, self.end_text, self.refusal = (
            pb.EXPLORE_EXPLORING, pb.ACTIVITY_STARTING, pb.END_NONE, "", pb.REFUSAL_NONE)
        self.phase, self._phase_t0, self.run_t0, self.explore_s = "taking", now, now, 0.0
        self.controller.take()

    def _explore(self, cmd: pb.MapCommand, now: float) -> None:
        from robo import mapcontrol
        cs = self.controller.control_state
        if self.state == pb.EXPLORE_EXPLORING:
            return self._answer(cmd, False, pb.REFUSAL_ALREADY_EXPLORING, "already exploring")
        problem = mapcontrol.limits_problem(cmd.limits)
        refusal, text = pb.REFUSAL_NONE, ""
        if problem:
            refusal, text = pb.REFUSAL_BAD_LIMITS, problem
        elif cs is None:
            refusal, text = pb.REFUSAL_ROBOT_UNFIT, "no control state from the robot"
        elif cs.holder_id:
            refusal, text = pb.REFUSAL_CONTROL_HELD, f"control is held by {cs.holder_label or cs.holder_id}"
        elif cs.stopped:
            refusal, text = pb.REFUSAL_STOP_LATCHED, "a Stop is latched"
        elif self.pose_lost:
            refusal, text = pb.REFUSAL_POSE_LOST, "the pose is lost"
        elif self.map_unverified:
            refusal, text = pb.REFUSAL_MAP_UNVERIFIED, "the map was continued without a check of where the robot is"
        if refusal:
            self._answer(cmd, False, refusal, text)
            self.state, self.activity, self.end, self.end_text = pb.EXPLORE_ENDED, pb.ACTIVITY_NONE, pb.END_REFUSED, text
            self.refusal = refusal
            return
        lim = pb.ExploreLimits(has_box=True, box_min_x_m=DEFAULT_BOX[0], box_min_y_m=DEFAULT_BOX[1],
                               box_max_x_m=DEFAULT_BOX[2], box_max_y_m=DEFAULT_BOX[3], **DEFAULT_LIMITS)
        if cmd.limits.has_box:
            lim.box_min_x_m, lim.box_min_y_m = cmd.limits.box_min_x_m, cmd.limits.box_min_y_m
            lim.box_max_x_m, lim.box_max_y_m = cmd.limits.box_max_x_m, cmd.limits.box_max_y_m
        if cmd.limits.time_limit_s:
            lim.time_limit_s = cmd.limits.time_limit_s
        if cmd.limits.speed_cap_mps:
            lim.speed_cap_mps = min(cmd.limits.speed_cap_mps, DEFAULT_LIMITS["speed_cap_mps"])
        lim.director = pb.DIRECTOR_EXTERNAL if cmd.limits.director == pb.DIRECTOR_EXTERNAL else pb.DIRECTOR_ONBOARD
        self.limits = lim
        self._begin_run(now, "explore")
        self._answer(cmd, True, text="exploring")

    # -- the run -------------------------------------------------------------------------------------
    def _finish(self, end: int, text: str, now: float, *, orderly: bool = True) -> None:
        """Ends the run: orderly = zero, HOME, RELEASE first (we still hold control); else at once (it is not ours)."""
        if not orderly:
            self.controller.release(notify=False)
            self.state, self.activity, self.end, self.end_text, self.phase = (
                pb.EXPLORE_ENDED, pb.ACTIVITY_NONE, end, text, "")
            self.home_phase = ""
            return
        self.phase, self._phase_t0, self._finish_reason = "finishing", now, (end, text)
        self.activity = pb.ACTIVITY_FINISHING
        self.controller.set_motion("linear", 0.0)
        self.controller.set_motion("angular", 0.0)

    def _step(self, now: float, dt: float) -> None:
        c = self.controller
        if self.state == pb.EXPLORE_EXPLORING:
            self.explore_s = (now - self.run_t0) * self.speed
            cs = c.control_state
            if self.phase == "taking":
                if c.holds_control and self._mode == "home":
                    self._start_homing(now)
                elif c.holds_control and self.start_hold is not None and not self.start_hold.is_set():
                    pass                                 # held in STARTING by the test (start_hold)
                elif c.holds_control:
                    self.phase, self._phase_t0, self.activity = "driving", now, pb.ACTIVITY_PLANNING
                elif cs is not None and cs.holder_id and cs.holder_id != c.id:
                    return self._person(f"control is held by {cs.holder_label or cs.holder_id}", now, taking=True)
                elif now - self._phase_t0 > TAKE_WAIT_S:
                    self.state, self.activity, self.end, self.refusal = (
                        pb.EXPLORE_ENDED, pb.ACTIVITY_NONE, pb.END_REFUSED, pb.REFUSAL_CONTROL_NOT_GRANTED)
                    self.end_text = "control was not granted within the time allowed"
                    c.release(notify=False)
                    return
            elif self.phase == "driving":
                # Control is lost to a person (a TAKE), or a Stop is latched: it ends at once and never resumes.
                if cs is not None and (cs.holder_id != c.id or cs.stopped) or not c.holds_control:
                    who = cs.holder_label or cs.holder_id if cs is not None and cs.holder_id else "a Stop"
                    return self._person(f"control lost: {who}" if cs is not None and cs.holder_id else "a Stop was latched",
                                        now)
                if self.explore_s >= self.limits.time_limit_s:
                    return self._finish(pb.END_TIME_LIMIT, "time limit", now)
                if self._deciding(now):                  # standing still, waiting for the director's choice
                    self.activity = pb.ACTIVITY_PLANNING
                    c.set_motion("linear", 0.0)
                    c.set_motion("angular", 0.0)
                    c.tick(now)
                    return self._publish_world(now)
                if self.phase != "driving":              # the director ended the run just now
                    return
                self.vt += dt * self.speed
                if self.vt >= self.route_end_s:
                    return self._finish(pb.END_DONE, "explored: no frontier left", now)
                self._drive(now)
            elif self.phase == "homing":
                if cs is not None and (cs.holder_id != c.id or cs.stopped) or not c.holds_control:
                    who = cs.holder_label or cs.holder_id if cs is not None and cs.holder_id else "a Stop"
                    return self._person(f"control lost: {who}" if cs is not None and cs.holder_id else "a Stop was latched",
                                        now)
                if self.explore_s >= self.limits.time_limit_s:
                    return self._finish(pb.END_TIME_LIMIT, "time limit", now)
                return self._go_home_step(now, dt)
            elif self.phase == "finishing":
                if now - self._phase_t0 >= FINISH_S / max(self.speed, 1.0):
                    c.home()
                    c.release()
                    end, text = self._finish_reason or (pb.END_OTHER, "")
                    self.state, self.activity, self.end, self.end_text, self.phase = (
                        pb.EXPLORE_ENDED, pb.ACTIVITY_NONE, end, text, "")
                    if self._home is not None and self._home.get("parked"):
                        self.home_phase = "parked"
                    elif self._mode == "home":
                        self.home_phase = ""
                else:
                    c.tick(now)
                return
        self._publish_world(now)

    def _person(self, text: str, now: float, taking: bool = False) -> None:
        self._finish(pb.END_STOPPED_BY_PERSON, text, now, orderly=False)

    # -- going home (rover-bot#149) -----------------------------------------------------------------
    HOME_SEARCH_S = 1.2                  # the room's seconds standing to look for the marker
    HOME_FINAL_S = 1.0                   # ... and driving the last leg onto it

    def _start_homing(self, now: float) -> None:
        """Control is ours: the way from where the robot stands to the map's origin (a straight line: the fake's room has none in
        the way). No way known: the run ends at once, BLOCKED."""
        p = self._last_pose.map_pose
        self.phase, self._phase_t0 = "homing", now
        d = math.hypot(p.x_m, p.y_m)
        ux, uy = (p.x_m / d, p.y_m / d) if d > 0.05 else (-1.0, 0.0)
        self.home_stage = (HOME_STAGE_M * ux, HOME_STAGE_M * uy)       # the spot the marker is looked for from, on the robot's side
        self._home = {"from": (p.x_m, p.y_m, p.yaw_rad), "t": 0.0, "parked": False, "fixed": False,
                      "dist": math.hypot(p.x_m - self.home_stage[0], p.y_m - self.home_stage[1]), "pose_t": 0.0}
        self.home_phase = "approach"
        self.activity = pb.ACTIVITY_PLANNING
        if self.home_blocked:
            self.home_phase = ""
            self._finish(pb.END_BLOCKED, "no known way home", now)

    def _go_home_step(self, now: float, dt: float) -> None:
        h = self._home
        assert h is not None
        h["t"] += dt * self.speed
        approach_s = max(0.5, h["dist"] / SPEED_MPS)
        t = h["t"]
        x0, y0, yaw0 = h["from"]
        sx, sy = self.home_stage or (0.0, 0.0)
        if t < approach_s:
            f = t / approach_s
            self.home_phase, self.activity = "approach", pb.ACTIVITY_DRIVING
            pose = (x0 + (sx - x0) * f, y0 + (sy - y0) * f, yaw0 * (1 - f))       # to the staging spot
        elif t < approach_s + self.HOME_SEARCH_S:
            self.home_phase, self.activity = "search", pb.ACTIVITY_SWEEPING
            pose = (sx, sy, 0.0)
        elif t < approach_s + self.HOME_SEARCH_S + self.HOME_FINAL_S:
            if not h["fixed"] and self.home_seen:                 # the marker was found: a home fix moves the pose a little
                h["fixed"] = True
                self.apply_home_fix(0.12)
            f = min(1.0, (t - approach_s - self.HOME_SEARCH_S) / (0.7 * self.HOME_FINAL_S))     # on the marker, then still
            self.home_phase, self.activity = "final", pb.ACTIVITY_DRIVING
            pose = (sx * (1 - f), sy * (1 - f), 0.0)              # the last leg onto the marker
        else:
            self.home_seen_now = self.home_seen
            self.home_park_error_m = 0.05 if self.home_seen else 0.35
            h["parked"] = True
            text = ("parked at home: the marker was seen, about %.0f cm from its centre" % (self.home_park_error_m * 100)
                    if self.home_seen else
                    "parked at the map's origin by the pose estimate: the home marker was NOT seen (about %.0f cm uncertain)"
                    % (self.home_park_error_m * 100))
            self._set_home_pose((0.0, 0.0, 0.0), 0.0)
            return self._finish(pb.END_DONE, text, now)
        moving = self.home_phase in ("approach", "final")
        self._set_home_pose(pose, SPEED_MPS if moving else 0.0)
        c = self.controller
        c.set_motion("linear", min(0.55, self.limits.speed_cap_mps * 3.0) if moving else 0.0)
        c.set_motion("angular", 0.0)
        c.set_motion_engaged(True)
        if not c.armed:
            c.set_motion_engaged(False)
        c.tick(now)
        self._publish_home_pose(now)

    def _set_home_pose(self, pose: tuple[float, float, float], speed: float) -> None:
        msg = pb.PoseEstimate()
        msg.CopyFrom(self._last_pose)
        msg.header.Clear()
        msg.map_pose.x_m, msg.map_pose.y_m, msg.map_pose.yaw_rad = pose
        msg.forward_mps = speed
        self._last_pose = msg

    def _publish_home_pose(self, now: float) -> None:
        if now >= self._next_pose_t:
            self._next_pose_t = now + 1 / slam.POSE_HZ
            msg = pb.PoseEstimate()
            msg.CopyFrom(self._last_pose)
            self._trail_add(msg)
            self.bus.publish(robo_bus.pose_key(self.robot), msg)
            self.published_pose += 1

    # -- the path driven and the home fix (MapTrail, MapStatus.home_*) -----------------------------------
    def _trail_add(self, pose: pb.PoseEstimate) -> None:
        """Every pose the mapper publishes goes into the trail; the pose is never added while it is LOST."""
        if pose.state != pb.POSE_LOST and "LOST" not in pose.flags:
            self.trail.add(pose.map_pose.x_m, pose.map_pose.y_m, pose.map_pose.yaw_rad, pose.stamp_ns)

    def apply_home_fix(self, shift_m: float, now: float | None = None) -> None:
        """A home fix has been applied to the map's frame: the pose jumped by `shift_m`, so the trail breaks (never drawn as a drive)."""
        self.home_fixes += 1
        self.home_fix_shift_m = shift_m
        self._home_fix_t = time.monotonic() if now is None else now
        self.trail.break_segment()

    def _publish_trail(self, now: float) -> None:
        """MapTrail when the trail changed (or the map did), at most every `trail_period_s`."""
        if now < self._trail_next_t:
            return
        key = (self.trail.revision, self.map_id)
        if key == self._trail_published or not self.trail.points():
            return
        self._trail_next_t = now + self.trail_period_s
        self._trail_published = key
        self.bus.publish(robo_bus.map_trail_key(self.robot), self.trail.message(self.map_id))

    def _drive(self, now: float) -> None:
        c = self.controller
        _, _, _, speed, stopped = self.slam.pose_at(self.vt, self.legs)
        self.activity = pb.ACTIVITY_SWEEPING if stopped else pb.ACTIVITY_DRIVING
        cap = self.limits.speed_cap_mps
        c.set_motion("linear", 0.0 if stopped else min(0.55, cap * 3.0))
        c.set_motion("angular", 0.0)
        c.set_motion_engaged(True)
        if not c.armed:
            c.set_motion_engaged(False)
        c.tick(now)

    # -- the explore director (docs/interfaces.md section 11) ---------------------------------------
    def _deciding(self, now: float) -> bool:
        """True while an offer is waiting for a choice (the robot stands still). At the start of each leg of the route it
        makes a decision: on-board at once, or (director external) an offer and a wait of up to `wait_s`."""
        if self._offer is None:
            k = next((i for i, leg in enumerate(self.legs) if i not in self._offered_legs and self.vt >= leg.t0), None)
            if k is None:
                return False
            self._offered_legs.add(k)
            cands = []
            path = 0.0
            for i in range(k, len(self.legs)):
                path += math.dist(self.legs[i].a, self.legs[i].b)
                tries, stops = self._cand_tries.get(i + 1, [0, 0])
                cands.append(pb.ExploreCandidate(id=i + 1, x_m=self.legs[i].b[0], y_m=self.legs[i].b[1], size_m=0.5,
                                                 path_m=round(path, 2), reachable=True, tries=tries, stops=stops,
                                                 own_choice=i == k))
            cands.append(pb.ExploreCandidate(id=99, x_m=5.0, y_m=5.0, size_m=0.3, reachable=False))   # no way found
            pose = self._last_pose.map_pose
            msg = pb.ExploreCandidates(map_id=self.map_id, decision_id=len(self.offers) + 1, wait_s=self.wait_s,
                                       pose=pb.Pose2D(x_m=pose.x_m, y_m=pose.y_m, yaw_rad=pose.yaw_rad),
                                       explore_time_s=self.explore_s, path_m=round(self.vt * SPEED_MPS * 0.5, 2),
                                       limits=self.limits, candidates=cands)
            self.offers.append(msg)
            if self.limits.director != pb.DIRECTOR_EXTERNAL:
                self._resolve(msg, k + 1, pb.CHOICE_ONBOARD, "")
                return False
            self.bus.publish(robo_bus.map_candidates_key(self.robot), msg)
            self._offer = (msg, now + self.wait_s)
        msg, deadline = self._offer
        own = next(c.id for c in msg.candidates if c.own_choice)
        while not self._inbox_choices.empty():
            m, arrived = self._inbox_choices.get_nowait()
            self.choices.append(m)
            self._director_heard = True
            if m.decision_id != msg.decision_id or m.map_id not in ("", msg.map_id):
                continue
            if arrived > deadline:
                continue
            if m.end:
                self._resolve(msg, 0, pb.CHOICE_DIRECTOR, m.reason)
                self._finish(pb.END_DONE, "the director ended the run: " + m.reason, now)
                return False
            if m.candidate_id == 0:
                continue                                       # no opinion: keep waiting, then its own
            if any(c.id == m.candidate_id and c.reachable for c in msg.candidates):
                return self._resolve(msg, m.candidate_id, pb.CHOICE_DIRECTOR, m.reason)
            return self._resolve(msg, own, pb.CHOICE_ONBOARD_INVALID,
                                 f"the director named #{m.candidate_id}, which was not offered and reachable")
        if now >= deadline:
            return self._resolve(msg, own, pb.CHOICE_ONBOARD_LATE if self._director_heard else pb.CHOICE_ONBOARD_NONE_HEARD,
                                 "no choice came within wait_s")
        return True

    def _resolve(self, msg: pb.ExploreCandidates, taken: int, source: int, reason: str) -> bool:
        """The decision is made: remember it, count the try (and the stop, for the ids in `stop_ids`); returns False."""
        self.resolved.append((msg.decision_id, taken, source, reason))
        self._offer = None
        if taken:
            t = self._cand_tries.setdefault(taken, [0, 0])
            t[0] += 1
            t[1] += 1 if taken in self.stop_ids else 0
        self._choice_status = (source, reason, msg.decision_id, taken)
        return False

    def _frontiers(self) -> tuple[bool, int]:
        """(known, left): one frontier for each stop of the room's route not yet reached; known after the first plan."""
        stops = sum(1 for leg in self.legs if self.vt >= leg.t1)
        if self.state == pb.EXPLORE_IDLE or (self.state == pb.EXPLORE_ENDED and self.end == pb.END_REFUSED):
            return False, 0
        if self.end == pb.END_DONE:
            return True, 0
        return self.vt > 0.5, max(0, len(self.legs) - stops)

    # -- what goes on the bus -----------------------------------------------------------------------
    def _publish_world(self, now: float) -> None:
        """The pose at 15 Hz (at the start while idle, along the route while exploring) and each map message when the
        room's clock has reached it."""
        if self.state != pb.EXPLORE_EXPLORING:             # not driving: the robot stays where it is
            if now >= self._next_pose_t:
                self._next_pose_t = now + 1 / slam.POSE_HZ
                msg = pb.PoseEstimate()
                msg.CopyFrom(self._last_pose)
                msg.header.Clear()
                msg.forward_mps = 0.0
                self._trail_add(msg)
                self.bus.publish(robo_bus.pose_key(self.robot), msg)
                self.published_pose += 1
            return
        while self.script_i < len(self.script) and (self.script[self.script_i][2] - self.T0_NS) / 1e9 <= self.vt:
            key, msg, _ = self.script[self.script_i]
            self.script_i += 1
            out = type(msg)()
            out.CopyFrom(msg)
            out.header.Clear()
            if isinstance(out, pb.MapObjects):
                self.labeller.publish(out)
            else:
                self.bus.publish(key, out)
            if isinstance(msg, pb.MapTiles):
                self.map_revision = max(self.map_revision, msg.revision)
                with self._mirror_lock:
                    self._mirror.apply(out)
            if isinstance(msg, pb.PoseEstimate):
                self._last_pose = msg
                self.published_pose += 1
                self._trail_add(msg)

    def _publish_off_limits(self) -> None:
        """The off_limits layer's tiles that changed: those the rectangles cover, and those that held some before."""
        spec = slam.layer_spec("off_limits")
        n, c = slam.TILE_CELLS, slam.CELL_M
        cells: dict[tuple[int, int], np.ndarray] = {}
        for x0, y0, x1, y1 in self.off_limits:
            cx0, cy0 = math.floor(x0 / c + 1e-9), math.floor(y0 / c + 1e-9)
            cx1, cy1 = math.ceil(x1 / c - 1e-9), math.ceil(y1 / c - 1e-9)      # exclusive
            for ty in range(math.floor(cy0 / n), math.floor((cy1 - 1) / n) + 1):
                for tx in range(math.floor(cx0 / n), math.floor((cx1 - 1) / n) + 1):
                    t = cells.setdefault((tx, ty), np.zeros((n, n), dtype=np.uint8))
                    t[max(cy0 - ty * n, 0):min(cy1 - ty * n, n), max(cx0 - tx * n, 0):min(cx1 - tx * n, n)] = 1
        for k in self._off_tiles - set(cells):
            cells[k] = np.zeros((n, n), dtype=np.uint8)
        self._off_tiles = {k for k, v in cells.items() if v.any()}
        if not cells:
            return
        tiles = [(tx, ty, "off_limits", v) for (tx, ty), v in sorted(cells.items())]
        for m in slam.tile_messages(self.map_id, self.map_revision, self.map_revision, tiles, [spec]):
            with self._mirror_lock:
                self._mirror.apply(m)
            self.bus.publish(robo_bus.map_tiles_key(self.robot), m)

    def _whole_map(self, req: pb.MapRequest) -> list[pb.MapTiles]:
        """The answer to a query on map/tiles: the map as published so far, as full messages (a console that joins mid-run); for one
        naming a saved map (rover-bot#164), that map's grid, every message carrying the name (none for a name not saved, as the rover)."""
        if req.saved_map and self.serves_saved_maps:
            self.saved_map_requests.append(req.saved_map)
            got = self.saved_grids.get(req.saved_map)
            if got is None:
                return []
            map_id, rev, tiles = got
            spec = slam.layer_spec("occupancy")
            out = slam.tile_messages(map_id, rev, 0, [(tx, ty, layer, cells.copy()) for tx, ty, layer, cells in tiles], [spec],
                                     full=True) or [pb.MapTiles(map_id=map_id, revision=rev, full=True, cell_m=slam.CELL_M,
                                                                tile_cells=slam.TILE_CELLS, layers=[spec])]
            for m in out:
                m.saved_map = req.saved_map
            return out
        with self._mirror_lock:
            mirror = self._mirror
            if mirror.revision == 0 or not mirror.tiles or mirror.map_id != self.map_id:
                return []
            tiles = [(tx, ty, layer, cells.copy()) for (layer, tx, ty), cells in mirror.tiles.items()]
            return slam.tile_messages(mirror.map_id, mirror.revision, 0, tiles, list(mirror.specs.values()), full=True)

    def _publish_status(self, now: float, force: bool = False) -> None:
        known, left = self._frontiers()
        st = pb.MapStatus(
            map_id=self.map_id, map_name=self.map_name, saved_revision=self.saved_revision,
            explore_state=self.state, activity=self.activity, end_reason=self.end, end_text=self.end_text,
            refusal=self.refusal, frontiers_known=known, frontiers_left=left, explore_time_s=self.explore_s,
            path_m=round(self.vt * SPEED_MPS * 0.5, 2) if self.state != pb.EXPLORE_IDLE else 0.0, limits=self.limits,
            reply_to=self.reply[0], reply_kind=self.reply[1], reply_accepted=self.reply[2],
            reply_refusal=self.reply[3], reply_text=self.reply[4],
            off_limits=[pb.MapRect(min_x_m=a, min_y_m=b, max_x_m=c, max_y_m=d) for a, b, c, d in self.off_limits],
            saved_maps=list(reversed(self.saved))[:16],
            director=self.limits.director or pb.DIRECTOR_ONBOARD, last_choice_source=self._choice_status[0],
            last_choice_reason=self._choice_status[1], last_choice_decision_id=self._choice_status[2],
            last_choice_candidate_id=self._choice_status[3], home_phase=self.home_phase,
            home_park_error_m=self.home_park_error_m if self.home_phase == "parked" else 0.0,
            home_seen=self.home_seen_now and self.home_phase == "parked", map_unverified=self.map_unverified,
            home_map=self.home_map, home_fixes=self.home_fixes,
            home_fix_age_s=round(now - self._home_fix_t, 1) if self.home_fixes else 0.0,
            home_fix_shift_m=self.home_fix_shift_m if self.home_fixes else 0.0,
            sensors=self.sensors, no_gyro_run=self.no_gyro_run and self.state == pb.EXPLORE_EXPLORING)
        if self.home_stage is not None and self.home_phase in ("approach", "search"):
            st.home_stage_x_m, st.home_stage_y_m, st.home_stage_valid = self.home_stage[0], self.home_stage[1], True
        if self.join_report is not None:
            st.join.CopyFrom(self.join_report)
        key = (self.home_map, self.home_fixes, st.home_stage_valid,st.map_id, st.map_name, st.saved_revision, st.explore_state, st.activity, st.end_reason, st.end_text,
               st.frontiers_left, st.reply_to, tuple(self.off_limits), tuple(st.saved_maps), self._choice_status,
               st.home_phase, st.map_unverified, tuple((s.kind, s.state, s.reason) for s in self.sensors), st.no_gyro_run,
               st.join.SerializeToString())
        period = 1.0 if self.state == pb.EXPLORE_EXPLORING else 2.0
        if not force and key == self._last_status_key and now - self._last_status_t < period:
            return
        self._last_status_key, self._last_status_t = key, now
        self.status_log.append(st)
        self.bus.publish(robo_bus.map_status_key(self.robot), st)
