"""Bus messages as a Rerun recording: for a recorded session and for the live bus (docs/recording.md).

Entity layout, per robot `<id>`:
  /robots/<id>/act/<actuator>/{commanded,applied,measured}   one plot per actuator
  /robots/<id>/active/<actuator>                             state timeline: active / idle
  /robots/<id>/sensors/<sensor>, /robots/<id>/health/*       sensors, pack voltage, loop time, link age
  /robots/<id>/intent/<channel>                              commanded intent channels
  /robots/<id>/status/{mode,flags,control}                   state timelines
  /robots/<id>/summary                                       markdown snapshot of the State (latest-at the cursor)
  /robots/<id>/camera/<name>                                 the recorded camera frame at the cursor (SourceTime = capture time)
  /robots/<id>/log, /session/log                             events, stops, control changes, notes
  /robots/<id>/lab/position/{x_m,y_m}, .../lab/heading/{yaw_deg,ambiguous}   the robot's lab pose (LabPose)
  /robots/<id>/slam/{x_m,y_m,yaw_rad}                        the robot's own estimate in its map frame (PoseEstimate)
  /bus/...                                                   every message as one text line, by message type
The robot's own map (docs/interfaces.md §9), in the map frame, z up, drawn from above, one per robot that has one:
  /map/<id>/grid                                             the occupancy grid as a textured quad, redrawn per revision
  /map/<id>/path/<k>, .../position, .../heading              its estimated path (pieces as in the lab frame), the robot
  /map/<id>/stations, .../edges                              the station graph, redrawn when poses are corrected
  /map/<id>/objects                                          the labelled objects' footprints, with label and confidence
The lab frame (docs/lab-tags.md), shared by all robots, z up, drawn from above:
  /lab/tag20, /lab/tag20/arrow                               the origin tag (static)
  /lab/robots/<id>/{position,heading}                        the robot at the cursor
  /lab/robots/<id>/path/<k>                                  its path so far, in pieces of PATH_PIECE poses,
                                                             broken where no pose came for PATH_BREAK_NS
  /lab/note                                                  shown while the poses are uncalibrated
  /lab/cameras/<camera>, .../located, .../tags               where the camera is, located or not, tags it saw
Two timelines: `source_time` (Header.source_time_ns, falls back to receipt) and `log_time` (receipt).
"""
from __future__ import annotations

import argparse
import math
import queue
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import uuid
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import rerun as rr
import rerun.blueprint as rrb
from google.protobuf import text_format

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import slam
from robo.logger import reader

APP_ID = "robo-control history"
SRC, LOG = "source_time", "log_time"
COMMANDED, APPLIED, MEASURED = (31, 119, 180), (255, 127, 14), (44, 160, 44)
SEVERITY = {pb.SEVERITY_ERROR: "ERROR", pb.SEVERITY_WARNING: "WARN"}
FLUSH_ROWS = 50_000
DEFAULT_WINDOW_S = 30.0
VIDEO_MAX_FPS = 5.0   # frames sent to the viewer per camera, at most
RED, GREY, ORANGE = (214, 39, 40), (190, 190, 190), (255, 160, 40)
ROBOT_COLORS = [(31, 119, 180), (255, 127, 14), (44, 160, 44), (148, 103, 189), (140, 86, 75), (227, 119, 194),
                (23, 190, 207), (188, 189, 34)]
TAG20_M = 0.150          # the origin tag's edge (docs/lab-tags.md)
HEADING_M = 0.15         # length of the heading arrow
PATH_PIECE = 50          # poses per path entity: each pose re-logs only its own piece
PATH_BREAK_NS = 1_000_000_000  # no pose for 1 s (5 frames at the service's 5 Hz): a dropout, not a drive
NOTE_XY = (0.0, -0.15)   # where the "uncalibrated" note sits, just below tag 20


def ep(*parts: str) -> str:
    return rr.new_entity_path(list(parts))


def robot_color(rid: str) -> tuple[int, int, int]:
    return ROBOT_COLORS[zlib.crc32(rid.encode()) % len(ROBOT_COLORS)]


@dataclass
class RobotShape:
    actuators: dict[str, bool] = field(default_factory=dict)  # name -> has a measured value
    sensors: set[str] = field(default_factory=set)
    channels: set[str] = field(default_factory=set)
    cameras: set[str] = field(default_factory=set)
    lab: bool = False  # has a lab pose (LabPose)
    slam: bool = False  # publishes its own pose estimate or map (PoseEstimate, MapTiles, ...)


class Shape(dict[str, RobotShape]):
    """Robot id -> what it publishes; and what the lab tag service reported on (cameras, extent of the poses)."""

    def __init__(self, *a: Any, **k: Any) -> None:
        super().__init__(*a, **k)
        self.lab_cameras: set[str] = set()
        self.lab_extent: list[float] = [0.0, 0.0, 0.0, 0.0]  # x min, x max, y min, y max: tag 20, poses, cameras


def _shape_of(rid: str, shape: dict[str, RobotShape]) -> RobotShape:
    return shape.setdefault(rid, RobotShape())


def _lab_topic(topic: str) -> tuple[str, str] | None:
    """("pose", robot) or ("tags", camera) for a lab key's topic."""
    p = topic.split("/")
    if len(p) == 3 and p[:2] == ["lab", "pose"]:
        return "pose", p[2]
    if len(p) == 4 and p[:2] == ["lab", "camera"] and p[3] == "tags":
        return "tags", p[2]
    return None


def _update_lab_shape(shape: Shape, lab: tuple[str, str], msg: Any) -> bool:
    kind, name = lab
    ext = shape.lab_extent
    x, y = (msg.camera_x_m, msg.camera_y_m) if kind == "tags" else (msg.x_m, msg.y_m)
    if kind == "pose" or msg.located:
        ext[0], ext[1] = min(ext[0], x), max(ext[1], x)
        ext[2], ext[3] = min(ext[2], y), max(ext[3], y)
    if kind == "tags":
        new = name not in shape.lab_cameras
        shape.lab_cameras.add(name)
        return new
    new = name not in shape or not shape[name].lab
    _shape_of(name, shape).lab = True
    return new


def update_shape(shape: Shape, key: str, msg: Any) -> bool:
    """Add what a message reveals; True if the shape grew."""
    rid, topic = robo_bus.topic_of(key)
    if isinstance(msg, (bytes, bytearray)):
        return False
    if rid is None:
        lab = _lab_topic(topic)
        return _update_lab_shape(shape, lab, msg) if lab else False
    new = rid not in shape
    s = _shape_of(rid, shape)
    if topic == "state":
        for a in msg.actuators:
            if a.name not in s.actuators or (a.has_measured and not s.actuators[a.name]):
                new = True
                s.actuators[a.name] = s.actuators.get(a.name, False) or a.has_measured
        for x in msg.sensors:
            if x.name not in s.sensors:
                s.sensors.add(x.name)
                new = True
    elif topic == "cmd/intent":
        for c in msg.channels:
            if c not in s.channels:
                s.channels.add(c)
                new = True
    elif topic == "pose" or topic.startswith("map/"):
        if not s.slam:
            s.slam = new = True
    return new


class Emitter:
    """Buffers rows per entity and sends them as columns."""

    def __init__(self) -> None:
        self._rows: dict[tuple[str, str], tuple[list[int], list[int], list[Any], list[Any]]] = {}
        self._styled: set[str] = set()
        self.pending = 0

    def _add(self, kind: str, path: str, src: int, log: int, value: Any, extra: Any = None) -> None:
        s, l, v, x = self._rows.setdefault((kind, path), ([], [], [], []))
        s.append(src); l.append(log); v.append(value); x.append(extra)
        self.pending += 1

    def scalar(self, path: str, src: int, log: int, value: float, color: tuple[int, int, int], name: str,
               marks: bool = False) -> None:
        """`marks`: a cross at each value instead of a line."""
        if path not in self._styled:
            self._styled.add(path)
            style = (rr.SeriesPoints(colors=[color], names=[name], markers=["cross"], marker_sizes=[6.0]) if marks
                     else rr.SeriesLines(colors=[color], names=[name]))
            rr.log(path, style, static=True)
        self._add("scalar", path, src, log, float(value))

    def text(self, path: str, src: int, log: int, text: str, level: str = "INFO") -> None:
        self._add("text", path, src, log, text, level)

    def state(self, path: str, src: int, log: int, state: str | None) -> None:
        self._add("state", path, src, log, state)

    def doc(self, path: str, src: int, log: int, markdown: str) -> None:
        self._add("doc", path, src, log, markdown)

    def flush(self) -> None:
        for (kind, path), (s, l, v, x) in self._rows.items():
            idx = [rr.TimeColumn(SRC, timestamp=np.array(s, dtype="datetime64[ns]")),
                   rr.TimeColumn(LOG, timestamp=np.array(l, dtype="datetime64[ns]"))]
            if kind == "scalar":
                cols = rr.Scalars.columns(scalars=np.array(v, dtype=np.float64))
            elif kind == "text":
                cols = rr.TextLog.columns(text=v, level=x)
            elif kind == "state":
                cols = rr.StateChange.columns(state=v)
            else:
                cols = rr.TextDocument.columns(text=v, media_type=["text/markdown"] * len(v))
            rr.send_columns(path, idx, cols)
        self._rows.clear()
        self.pending = 0


class Converter:
    def __init__(self, emitter: Emitter, raw_messages: bool = True) -> None:
        self.e = emitter
        self.raw = raw_messages
        self._control: dict[str, tuple[str, bool]] = {}
        self._active: dict[tuple[str, str], bool] = {}
        self._mode: dict[str, str] = {}
        self._flags: dict[str, str] = {}
        self._lab_static = False
        # robot -> (piece, its points, source time of the last pose)
        self._path: dict[str, tuple[int, list[tuple[float, float, float]], int]] = {}
        self._calibrated: dict[str, bool] = {}  # robot -> its latest pose's `calibrated`
        self._pose_camera: dict[str, str] = {}
        self._note = ""
        self._located: dict[str, bool] = {}
        self._camera_at: dict[str, tuple[float, float, float]] = {}
        self._map: dict[str, slam.MapMirror] = {}
        self._stations: dict[str, slam.SnapshotAssembler] = {}
        self._objects: dict[str, slam.SnapshotAssembler] = {}
        self._map_static: set[str] = set()
        self._map_path: dict[str, tuple[int, list[tuple[float, float, float]], int]] = {}
        self._pose_state: dict[str, str] = {}
        self._need_full: dict[str, bool] = {}

    @staticmethod
    def _summary(msg: Any) -> str:
        m = type(msg)()
        m.CopyFrom(msg)
        if hasattr(m, "header"):
            m.ClearField("header")
        return text_format.MessageToString(m, as_one_line=True)

    def feed(self, key: str, msg: Any, log_ns: int) -> None:
        e = self.e
        rid, topic = robo_bus.topic_of(key)
        if isinstance(msg, (bytes, bytearray)):
            if self.raw:
                e.text(ep("bus", "other", *key.split("/")[1:]), log_ns, log_ns, f"{len(msg)} bytes: {bytes(msg[:48]).hex()}")
            return
        src = (int(msg.header.source_time_ns) if hasattr(msg, "header") else 0) or log_ns
        level = "INFO"
        if topic == "state":
            level = "TRACE"
            self._state(rid or "", msg, src, log_ns)
        elif topic == "cmd/intent":
            level = "TRACE"
            for ch, v in msg.channels.items():
                e.scalar(ep("robots", rid or "", "intent", ch), src, log_ns, v, COMMANDED, ch)
        elif topic == "event":
            level = SEVERITY.get(msg.severity, "INFO")
            e.text(ep("robots", rid or "", "log"), src, log_ns, f"{msg.code}: {msg.text}", level)
        elif topic == "cmd/stop":
            level = "WARN"
            e.text(ep("robots", rid or "", "log"), src, log_ns, f"STOP from {msg.sender_id}: {msg.reason}", level)
        elif topic == "cmd/home":
            e.text(ep("robots", rid or "", "log"), src, log_ns, f"HOME from {msg.controller_id}")
        elif topic == "control/request":
            name = pb.ControlRequest.Action.Name(msg.action).removeprefix("ACTION_")
            e.text(ep("robots", rid or "", "log"), src, log_ns, f"control {name} by {msg.controller_id} ({msg.label})")
        elif topic == "control/state":
            self._control_state(rid or "", msg, src, log_ns)
        elif topic == "session/note":
            e.text(ep("session", "log"), src, log_ns, f"[{msg.author}] {msg.text}")
        elif rid and topic == "pose":
            level = "TRACE"
            self._slam_pose(rid, msg, src, log_ns)
        elif rid and topic == "map/tiles":
            level = "TRACE"
            self._slam_tiles(rid, msg, src, log_ns)
        elif rid and topic == "map/stations":
            level = "TRACE"
            self._slam_stations(rid, msg, src, log_ns)
        elif rid and topic == "map/objects":
            level = "TRACE"
            self._slam_objects(rid, msg, src, log_ns)
        elif rid and topic == "map/keyframe":
            level = "TRACE"
            e.text(ep("robots", rid, "log"), src, log_ns,
                   f"keyframe {msg.id} at station {msg.station_id}, pan {math.degrees(msg.pan_rad):.0f} deg: "
                   f"{msg.image_url}", "TRACE")
        elif rid is None and (lab := _lab_topic(topic)):
            level = "TRACE"
            if lab[0] == "pose":
                self._lab_pose(lab[1], msg, src, log_ns)
            else:
                self._lab_tags(lab[1], msg, src, log_ns)
        if self.raw:
            parts = ["bus", rid, *topic.split("/")] if rid else ["bus", *topic.split("/")]
            e.text(ep(*[p for p in parts if p]), src, log_ns, f"{type(msg).__name__} {self._summary(msg)}", level)

    def _control_state(self, rid: str, msg: pb.ControlState, src: int, log: int) -> None:
        holder = msg.holder_label or msg.holder_id or "free"
        label = holder + (" [STOPPED]" if msg.stopped else "")
        self.e.state(ep("robots", rid, "status", "control"), src, log, label)
        cur = (holder, msg.stopped)
        if self._control.get(rid) != cur:
            self._control[rid] = cur
            self.e.text(ep("robots", rid, "log"), src, log, f"control: {label}")

    def _state(self, rid: str, m: pb.State, src: int, log: int) -> None:
        e = self.e
        base = ("robots", rid)
        for a in m.actuators:
            e.scalar(ep(*base, "act", a.name, "commanded"), src, log, a.commanded, COMMANDED, "commanded")
            e.scalar(ep(*base, "act", a.name, "applied"), src, log, a.applied, APPLIED, "applied")
            if a.has_measured:
                e.scalar(ep(*base, "act", a.name, "measured"), src, log, a.measured, MEASURED, "measured")
            if self._active.get((rid, a.name)) != a.active:
                self._active[(rid, a.name)] = a.active
                e.state(ep(*base, "active", a.name), src, log, "active" if a.active else "idle")
        for x in m.sensors:
            if x.valid:
                e.scalar(ep(*base, "sensors", x.name), src, log, x.value, COMMANDED, x.name)
        e.scalar(ep(*base, "health", "pack_v"), src, log, m.pack_v, COMMANDED, "pack_v")
        e.scalar(ep(*base, "health", "loop_time_ms"), src, log, m.loop_time_ms, COMMANDED, "loop_time_ms")
        e.scalar(ep(*base, "health", "link_age_ms"), src, log, m.firmware_link_age_ms, COMMANDED, "link_age_ms")
        if self._mode.get(rid) != m.mode:
            self._mode[rid] = m.mode
            e.state(ep(*base, "status", "mode"), src, log, m.mode or None)
        flags = ",".join(sorted(m.flags)) or "none"
        if self._flags.get(rid) != flags:
            self._flags[rid] = flags
            e.state(ep(*base, "status", "flags"), src, log, flags)
        rows = "\n".join(
            f"| {a.name} | {a.commanded:.3g} | {a.applied:.3g} | {f'{a.measured:.3g}' if a.has_measured else '-'} | "
            f"{'active' if a.active else 'idle'} |" for a in m.actuators)
        sens = ", ".join(f"{x.name}={x.value:.3g}" if x.valid else f"{x.name}=invalid" for x in m.sensors)
        e.doc(ep(*base, "summary"), src, log,
              f"**{rid}** mode **{m.mode or '-'}**, pack {m.pack_v:.2f} V, flags: {flags}\n\n"
              f"| actuator | commanded | applied | measured | |\n|---|---|---|---|---|\n{rows}\n\n"
              f"sensors: {sens or '-'}\n\nloop {m.loop_time_ms:.2f} ms, link age {m.firmware_link_age_ms:.0f} ms, "
              f"deadline misses {m.deadline_misses}")

    @staticmethod
    def _log_at(src: int, log: int, *items: tuple[str, Any]) -> None:
        rr.set_time(SRC, timestamp=np.datetime64(src, "ns"))
        rr.set_time(LOG, timestamp=np.datetime64(log, "ns"))
        for path, arch in items:
            rr.log(path, arch)
        rr.reset_time()

    @staticmethod
    def _stamp(msg: Any, src: int) -> int:
        """The time a message's own stamp gives, when it is on UTC (else the header's time)."""
        ns = int(getattr(msg, "stamp_ns", 0))
        return ns if ns and msg.stamp_clock != pb.TIME_BASE_BOOT else src

    def _map_setup(self, rid: str) -> None:
        if rid not in self._map_static:
            self._map_static.add(rid)
            rr.log(ep("map", rid), rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)

    def _slam_pose(self, rid: str, m: pb.PoseEstimate, src: int, log: int) -> None:
        e = self.e
        t = self._stamp(m, src)
        base = ("robots", rid, "slam")
        placed = m.HasField("map_pose")      # without one it is no pose (interfaces.md section 9): only its state is logged
        if placed:
            self._map_setup(rid)
            e.scalar(ep(*base, "x_m"), t, log, m.map_pose.x_m, COMMANDED, "x_m")
            e.scalar(ep(*base, "y_m"), t, log, m.map_pose.y_m, APPLIED, "y_m")
            e.scalar(ep(*base, "yaw_rad"), t, log, m.map_pose.yaw_rad, MEASURED, "yaw_rad")
        flags = ",".join(m.flags)
        state = pb.PoseState.Name(m.state).removeprefix("POSE_") + (f" ({flags})" if flags else "")
        if self._pose_state.get(rid) != state:
            self._pose_state[rid] = state
            e.state(ep("robots", rid, "status", "pose"), t, log, state)
        if not placed:
            return
        p = (m.map_pose.x_m, m.map_pose.y_m, 0.01)
        color = robot_color(rid)
        k, pts, last = self._map_path.get(rid, (0, [], t))
        if pts and t - last > PATH_BREAK_NS:
            k, pts = k + 1, []
        pts.append(p)
        self._map_path[rid] = (k + 1, [p], t) if len(pts) >= PATH_PIECE * 6 else (k, pts, t)
        self._log_at(t, log,
                     (ep("map", rid, "path", str(k)), rr.LineStrips3D([pts], colors=[color])),
                     (ep("map", rid, "position"),
                      rr.Points3D([p], radii=[0.03], colors=[color], labels=[rid], show_labels=True)),
                     (ep("map", rid, "heading"),
                      rr.Arrows3D(origins=[p], vectors=[(HEADING_M * math.cos(m.map_pose.yaw_rad),
                                                         HEADING_M * math.sin(m.map_pose.yaw_rad), 0.0)],
                                  colors=[color])))

    def _slam_tiles(self, rid: str, m: pb.MapTiles, src: int, log: int) -> None:
        self._map_setup(rid)
        mirror = self._map.setdefault(rid, slam.MapMirror())
        rev = mirror.revision
        if not mirror.apply(m):
            # A gap (a revision lost, or a recording that began after the map did): the next full message
            # settles it; say so once, and draw nothing from a map known to be incomplete.
            if not self._need_full.get(rid):
                self._need_full[rid] = True
                self.e.text(ep("robots", rid, "log"), src, log,
                            f"map revision {m.revision} does not follow {rev}: waiting for a full map", "WARN")
            return
        self._need_full[rid] = False
        if mirror.revision == rev:
            return                                      # a part: the revision is not complete yet
        got = mirror.array("occupancy")
        if got is None:
            return
        raw, x0, y0 = got
        v = np.clip(128 - raw.astype(np.int16) * 4, 0, 255).astype(np.uint8)      # unknown grey, free white, occupied black
        img = np.stack([v, v, v], axis=-1)
        stuck = mirror.array("stuck")
        if stuck is not None:
            sx0, sy0 = (stuck[1] - x0), (stuck[2] - y0)
            h, w = stuck[0].shape
            if 0 <= sx0 and 0 <= sy0 and sy0 + h <= img.shape[0] and sx0 + w <= img.shape[1]:
                region = img[sy0:sy0 + h, sx0:sx0 + w]
                region[stuck[0] > 0] = (214, 39, 40)
        cell = mirror.cell_m
        xa, ya, xb, yb = x0 * cell, y0 * cell, (x0 + raw.shape[1]) * cell, (y0 + raw.shape[0]) * cell
        quad = rr.Mesh3D(vertex_positions=[(xa, ya, 0.0), (xb, ya, 0.0), (xb, yb, 0.0), (xa, yb, 0.0)],
                         triangle_indices=[(0, 1, 2), (0, 2, 3)], vertex_texcoords=[(0, 0), (1, 0), (1, 1), (0, 1)],
                         albedo_texture=img, vertex_normals=[(0.0, 0.0, 1.0)] * 4)
        self._log_at(self._stamp(m, src), log, (ep("map", rid, "grid"), quad))

    def _slam_stations(self, rid: str, m: pb.MapStations, src: int, log: int) -> None:
        whole = self._stations.setdefault(rid, slam.SnapshotAssembler("stations", "edges")).add(m)
        if whole is None:
            return
        self._map_setup(rid)
        at = {s.id: (s.pose.x_m, s.pose.y_m, 0.02) for s in whole.stations if s.HasField("pose")}
        edges = [[at[x.from_id], at[x.to_id]] for x in whole.edges if x.from_id in at and x.to_id in at]
        color = robot_color(rid)
        items: list[tuple[str, Any]] = [(ep("map", rid, "stations"), rr.Points3D(
            list(at.values()), radii=[0.025], colors=[color], labels=[f"station {i}" for i in at], show_labels=False))]
        items.append((ep("map", rid, "edges"), rr.LineStrips3D(edges, colors=[GREY]) if edges
                      else rr.Clear(recursive=False)))
        self._log_at(src, log, *items)

    def _slam_objects(self, rid: str, m: pb.MapObjects, src: int, log: int) -> None:
        whole = self._objects.setdefault(rid, slam.SnapshotAssembler("objects")).add(m)
        if whole is None:
            return
        self._map_setup(rid)
        strips, labels = [], []
        for o in whole.objects:
            c, s_ = math.cos(o.yaw_rad), math.sin(o.yaw_rad)
            hx, hy = o.size_x_m / 2, o.size_y_m / 2
            ring = [(o.x_m + c * px - s_ * py, o.y_m + s_ * px + c * py, 0.03)
                    for px, py in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy), (-hx, -hy))]
            strips.append(ring)
            labels.append(f"{o.label} {o.confidence:.2f}")
        self._log_at(src, log, (ep("map", rid, "objects"), rr.LineStrips3D(strips, colors=[ORANGE], labels=labels,
                                                                         show_labels=True)
                                if strips else rr.Clear(recursive=False)))

    def _lab_setup(self) -> None:
        """The lab frame and tag 20, once the first lab message arrives (a session without any has no /lab)."""
        if self._lab_static:
            return
        self._lab_static = True
        h = TAG20_M / 2
        rr.log(ep("lab"), rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        rr.log(ep("lab", "tag20"), rr.LineStrips3D([[(-h, -h, 0), (h, -h, 0), (h, h, 0), (-h, h, 0), (-h, -h, 0)]],
                                                   colors=[GREY], labels=["tag 20"], show_labels=True), static=True)
        rr.log(ep("lab", "tag20", "arrow"), rr.Arrows3D(origins=[(0, -h / 2, 0)], vectors=[(0, h, 0)], colors=[GREY]),
               static=True)

    def _lab_pose(self, rid: str, m: pb.LabPose, src: int, log: int) -> None:
        e = self.e
        self._lab_setup()
        base = ("robots", rid, "lab")
        e.scalar(ep(*base, "position", "x_m"), src, log, m.x_m, COMMANDED, "x_m")
        e.scalar(ep(*base, "position", "y_m"), src, log, m.y_m, APPLIED, "y_m")
        e.scalar(ep(*base, "heading", "yaw_deg"), src, log, m.yaw_deg, COMMANDED, "yaw_deg")
        if m.ambiguous:
            e.scalar(ep(*base, "heading", "ambiguous"), src, log, m.yaw_deg, RED, "ambiguous", marks=True)
        prev = self._calibrated.get(rid)
        self._calibrated[rid] = m.calibrated
        self._pose_camera[rid] = m.camera or "?"
        if prev != m.calibrated and not (prev is None and m.calibrated):
            e.text(ep("robots", rid, "log"), src, log,
                   f"lab pose ({m.camera}): " + ("calibrated" if m.calibrated else
                                                "calibrated: false, nominal intrinsics, distances approximate"),
                   "INFO" if m.calibrated else "WARN")

        p = (m.x_m, m.y_m, 0.0)
        yaw = math.radians(m.yaw_deg)
        color = robot_color(rid)
        k, pts, last = self._path.get(rid, (0, [], src))
        if pts and src - last > PATH_BREAK_NS:
            k, pts = k + 1, []  # a gap shows as a gap: the next piece does not start at the last pose
        pts.append(p)
        items: list[tuple[str, Any]] = [
            (ep("lab", "robots", rid, "path", str(k)), rr.LineStrips3D([pts], colors=[color])),
            (ep("lab", "robots", rid, "position"),
             rr.Points3D([p], radii=[0.02], colors=[color], labels=[rid], show_labels=True)),
            (ep("lab", "robots", rid, "heading"),
             rr.Arrows3D(origins=[p], vectors=[(HEADING_M * math.cos(yaw), HEADING_M * math.sin(yaw), 0.0)],
                         colors=[color]))]
        self._path[rid] = (k + 1, [p], src) if len(pts) >= PATH_PIECE else (k, pts, src)
        cams = sorted({self._pose_camera[r] for r, c in self._calibrated.items() if not c})
        note = f"uncalibrated: {', '.join(cams)} (nominal intrinsics, positions approximate)" if cams else ""
        if note != self._note:
            self._note = note
            items.append((ep("lab", "note"), rr.Points3D([(*NOTE_XY, 0.0)], radii=[0.005], colors=[ORANGE],
                                                         labels=[note], show_labels=True)
                          if note else rr.Clear(recursive=False)))
        self._log_at(src, log, *items)

    def _lab_tags(self, cam: str, m: pb.LabTags, src: int, log: int) -> None:
        e = self.e
        self._lab_setup()
        base = ("lab", "cameras", cam)
        if self._located.get(cam) != m.located:
            self._located[cam] = m.located
            e.state(ep(*base, "located"), src, log, "located" if m.located else "not located")
        if m.located:
            at = (round(m.camera_x_m, 3), round(m.camera_y_m, 3), round(m.camera_z_m, 3))
            if self._camera_at.get(cam) != at:
                self._camera_at[cam] = at
                # drawn on the floor below the camera; its height is in the label
                self._log_at(src, log, (ep(*base), rr.Points3D(
                    [(at[0], at[1], 0.0)], radii=[0.03], colors=[GREY], labels=[f"camera {cam}, {at[2]:.2f} m up"],
                    show_labels=True)))
        where = (f"located at ({m.camera_x_m:.2f}, {m.camera_y_m:.2f}, {m.camera_z_m:.2f}) m" if m.located
                 else "**not located**")
        rows = "\n".join(f"| {t.id} | {t.role or '-'} | {t.cx_px:.0f}, {t.cy_px:.0f} | {t.size_px:.0f} |"
                         for t in m.tags)
        table = f"| tag | role | centre px | size px |\n|---|---|---|---|\n{rows}" if m.tags else "no tags"
        e.doc(ep(*base, "tags"), src, log,
              f"**{cam}** tags seen: {', '.join(str(t.id) for t in m.tags) or 'none'}; {where}; "
              f"{'calibrated' if m.calibrated else '**nominal intrinsics**'}; {m.width}x{m.height}, "
              f"{m.process_ms:.0f} ms, {m.skipped} skipped\n\n{table}")


def _plot(origin: str, name: str, window: Window) -> rrb.TimeSeriesView:
    return rrb.TimeSeriesView(origin=origin, name=name, time_ranges=window.visible(), axis_x=window.axis(),
                              plot_legend=rrb.PlotLegend(corner=rrb.Corner2D.LeftTop))


@dataclass(frozen=True)
class Window:
    """The time window every plot shows on `source_time`: `before_s` up to the viewer's time cursor."""
    before_s: float = DEFAULT_WINDOW_S

    def _range(self) -> tuple[rrb.TimeRangeBoundary, rrb.TimeRangeBoundary]:
        return (rrb.TimeRangeBoundary.cursor_relative(seconds=-self.before_s),
                rrb.TimeRangeBoundary.cursor_relative(seconds=0.0))

    def visible(self) -> rrb.VisibleTimeRange:
        start, end = self._range()
        return rrb.VisibleTimeRange(SRC, start=start, end=end)

    def axis(self) -> rrb.TimeAxis:
        start, end = self._range()
        return rrb.TimeAxis(link=rrb.components.LinkAxis.LinkToGlobal,
                            view_range=rr.TimeRange(start=start, end=end))


def _lab_column(shape: dict[str, RobotShape], window: Window) -> rrb.Container | None:
    """The lab frame from above, beside every robot's tab; None when nothing lab was seen."""
    cams = sorted(getattr(shape, "lab_cameras", ()))
    if not cams and not any(s.lab for s in shape.values()):
        return None
    x0, x1, y0, y1 = getattr(shape, "lab_extent", [0.0, 0.0, 0.0, 0.0])
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    height = max(1.5, 1.6 * max(x1 - x0, y1 - y0) + 0.5)
    frame = rrb.Spatial3DView(
        origin=ep("lab"), name="lab frame from above (m): x right, y up", contents=[ep("lab") + "/**"],
        line_grid=rrb.LineGrid3D(visible=True, spacing=0.1, plane=rr.components.Plane3D.XY),
        # straight down onto the floor, with lab +y up the screen
        eye_controls=rrb.EyeControls3D(kind=rrb.components.Eye3DKind.Orbital, position=(cx, cy, height),
                                       look_target=(cx, cy, 0.0), eye_up=(0.0, 1.0, 0.0)))
    views: list[rrb.View] = [frame]
    if cams:
        views.append(rrb.StateTimelineView(
            origin="/", name="lab cameras: located", time_ranges=window.visible(), time_view=window.axis(),
            contents=[ep("lab", "cameras", c, "located") for c in cams]))
        views += [rrb.TextDocumentView(origin=ep("lab", "cameras", c, "tags"), name=f"{c}: tags at cursor")
                  for c in cams]
    return rrb.Vertical(*views, row_shares=[4] + [1] * (len(views) - 1), name="lab")


def _map_views(shape: dict[str, RobotShape]) -> list[rrb.View]:
    """Each robot's own map from above (its map frame, not the lab's: the two are not related)."""
    return [rrb.Spatial3DView(
        origin=ep("map", rid), name=f"{rid}: its map from above (m), x right, y up",
        line_grid=rrb.LineGrid3D(visible=True, spacing=0.5, plane=rr.components.Plane3D.XY),
        eye_controls=rrb.EyeControls3D(kind=rrb.components.Eye3DKind.Orbital, position=(0.0, 0.0, 6.0),
                                       look_target=(0.0, 0.0, 0.0), eye_up=(0.0, 1.0, 0.0)))
        for rid in sorted(shape) if shape[rid].slam]


def build_blueprint(shape: dict[str, RobotShape], window_s: float = DEFAULT_WINDOW_S,
                    raw_messages: bool = True) -> rrb.Blueprint:
    """The same layout for a recorded session and the live bus. The time cursor opens at the newest data and
    follows it (the time panel's play state is Following on `source_time`, the timeline every plot's window is
    on): a live stream scrolls by itself; a recorded session opens at its end. Without it the viewer opens a
    file at its first message and plays it forward (#2). Scrubbing or pausing in the viewer stops following."""
    window = Window(window_s)
    tabs = []
    for rid in sorted(shape):
        s = shape[rid]
        base = ("robots", rid)
        plots: list[rrb.View] = [_plot(ep(*base, "act", a), f"{a}: commanded / applied / measured", window)
                                 for a in sorted(s.actuators)]
        plots += [_plot(ep(*base, "intent", c), f"intent {c}", window) for c in sorted(s.channels)]
        plots += [_plot(ep(*base, "sensors", x), f"sensor {x}", window) for x in sorted(s.sensors)]
        if s.lab:
            plots += [_plot(ep(*base, "lab", "position"), "lab position: x_m / y_m", window),
                      _plot(ep(*base, "lab", "heading"), "lab heading: yaw_deg (x: ambiguous)", window)]
        if s.slam:
            plots += [_plot(ep(*base, "slam"), "map pose: x_m / y_m / yaw_rad", window)]
        plots += [_plot(ep(*base, "health", h), h, window) for h in ("pack_v", "loop_time_ms", "link_age_ms")]
        timelines = rrb.StateTimelineView(
            origin="/", name="mode, flags, control, actuator activity", time_ranges=window.visible(),
            time_view=window.axis(), contents=[ep(*base, "status") + "/**", ep(*base, "active") + "/**"])
        cams: list[rrb.View] = [rrb.Spatial2DView(origin=ep(*base, "camera", c), name=f"camera {c}")
                                for c in sorted(s.cameras)]
        messages: list[rrb.View] = [rrb.TextLogView(
            origin="/", name="events, stops, control, notes",
            contents=[ep(*base, "log"), ep("session", "log")])]
        if raw_messages:
            messages.append(rrb.TextLogView(origin="/bus", name="all bus messages (filter by entity path)",
                                            contents=["/bus/**"]))
        right = rrb.Vertical(timelines, rrb.TextDocumentView(origin=ep(*base, "summary"), name="state at cursor"),
                             row_shares=[3, 2], name="state")
        tabs.append(rrb.Vertical(
            rrb.Grid(*cams, *plots, grid_columns=2, name="plots"),
            rrb.Horizontal(*messages, right, name="messages and state"),
            row_shares=[3, 2], name=rid))
    body: rrb.Container | rrb.View = tabs[0] if len(tabs) == 1 else rrb.Tabs(*tabs)
    if not tabs:
        body = rrb.TextLogView(origin="/session", name="waiting for robots")
    lab = _lab_column(shape, window)
    if lab is not None:
        body = rrb.Horizontal(body, lab, column_shares=[3, 2]) if tabs else lab
    maps = _map_views(shape)
    if maps:
        body = rrb.Horizontal(body, *maps, column_shares=[3] + [2] * len(maps))
    return rrb.Blueprint(body, rrb.TimePanel(timeline=SRC, expanded=True, play_state=rrb.components.PlayState.Following),
                         rrb.SelectionPanel(state="collapsed"))


def convert_session(path: str | Path, raw_messages: bool = True) -> tuple[Shape, int]:
    """Log a session into the current recording stream. Returns the shape and message count."""
    records = list(reader.iter_messages(path))
    shape = Shape()
    for r in records:
        update_shape(shape, r.key, r.message)
    em = Emitter()
    conv = Converter(em, raw_messages)
    for r in records:
        conv.feed(r.key, r.message, r.log_time)
        if em.pending >= FLUSH_ROWS:
            em.flush()
    em.flush()
    if Path(path).is_dir():
        _log_video(path, shape)
    return shape, len(records)


def _log_video(session: str | Path, shape: Shape) -> None:
    """Every recorded camera frame, on both timelines at its capture time (the viewer shows the one at the cursor)."""
    for v in reader.list_videos(session):
        frames = v.frames()
        if not frames or not v.path.exists():
            continue
        _shape_of(v.robot, shape).cameras.add(v.camera)
        path = ep("robots", v.robot, "camera", v.camera)
        with open(v.path, "rb") as f:
            last = -10**18
            for fr in frames:
                if fr.capture_ns - last < 1e9 / VIDEO_MAX_FPS:
                    continue
                last = fr.capture_ns
                f.seek(fr.offset)
                rr.set_time(SRC, timestamp=np.datetime64(fr.capture_ns, "ns"))
                rr.set_time(LOG, timestamp=np.datetime64(fr.rx_ns, "ns"))
                rr.log(path, rr.EncodedImage(contents=f.read(fr.length), media_type="image/jpeg"))
    rr.reset_time()


def rerun_executable() -> str:
    """The viewer of the rerun-sdk this process logs with (the venv's, pinned in requirements.txt) before any other
    `rerun` on PATH: a viewer of another version may not read this SDK's blueprint (window, following)."""
    own = Path(sys.executable).parent / "rerun"
    found = str(own) if own.exists() else shutil.which("rerun")
    if not found:
        raise FileNotFoundError("the rerun viewer executable was not found (pip package rerun-sdk)")
    return found


def live_recording_id() -> str:
    """A new recording for each live view, so no earlier stream's data is ever shown in it."""
    return f"live-{time.strftime('%Y%m%d-%H%M%S')}-{uuid.uuid4().hex[:8]}"


def resolve_session(arg: str) -> Path:
    p = Path(arg).expanduser()
    if p.is_dir() and (p / "bus.mcap").exists():
        return p
    if p.is_file() and p.suffix == ".mcap":
        return p
    raise FileNotFoundError(f"not a session directory (no bus.mcap): {p}")


def _own_log_time() -> None:
    """`log_time` here is the bus receipt time, set with every row: the SDK must not stamp its own wall clock."""
    rr.set_log_time_enabled(False)


def session_to_rrd(session: Path, out: Path, window_s: float, raw_messages: bool) -> int:
    rr.init(APP_ID, recording_id=session.name if session.is_dir() else session.stem, spawn=False)
    _own_log_time()
    rr.save(out)
    shape, n = convert_session(session, raw_messages)
    bp = build_blueprint(shape, window_s, raw_messages)
    rr.send_blueprint(bp)
    rr.disconnect()
    return n


def run_live(window_s: float, raw_messages: bool, viewer: str | None = None) -> int:
    exe = viewer or rerun_executable()
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    proc = subprocess.Popen([exe, "--port", str(port), "--hide-welcome-screen"])
    rr.init(APP_ID, recording_id=live_recording_id(), spawn=False)
    _own_log_time()
    rr.connect_grpc(f"rerun+http://127.0.0.1:{port}/proxy")
    stop = False

    def on_signal(*_: Any) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    q: queue.Queue[tuple[str, Any, int]] = queue.Queue(50_000)
    b = robo_bus.Bus()
    b.subscribe(f"{robo_bus.namespace()}/**", lambda k, m: q.put_nowait((k, m, time.time_ns())) if not q.full() else None)
    shape = Shape()
    em = Emitter()
    conv = Converter(em, raw_messages)
    last_flush = last_bp = 0.0
    dirty = False
    sent_bp = False
    try:
        while not stop and proc.poll() is None:
            try:
                k, m, t = q.get(timeout=0.1)
                dirty |= update_shape(shape, k, m)
                conv.feed(k, m, t)
            except queue.Empty:
                pass
            now = time.monotonic()
            if now - last_flush > 0.25 and em.pending:
                em.flush()
                last_flush = now
            if dirty and now - last_bp > (0.5 if not sent_bp else 3.0):
                rr.send_blueprint(build_blueprint(shape, window_s, raw_messages))
                sent_bp, dirty, last_bp = True, False, now
    finally:
        b.close()
        if proc.poll() is None:
            proc.terminate()
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.logger.to_rerun")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--session", help="session directory (or .mcap file) to open in the Rerun viewer")
    g.add_argument("--live", action="store_true", help="open the viewer and stream the live bus until killed")
    ap.add_argument("--save", metavar="OUT.rrd", help="with --session: write an .rrd instead of opening the viewer")
    ap.add_argument("--window-s", type=float, default=DEFAULT_WINDOW_S,
                    help="seconds of history every plot shows before the time cursor (default: %(default)s)")
    ap.add_argument("--no-raw", action="store_true", help="do not log every message as a text line")
    a = ap.parse_args(argv)
    raw = not a.no_raw
    try:
        if a.live:
            return run_live(a.window_s, raw)
        session = resolve_session(a.session)
        if a.save:
            n = session_to_rrd(session, Path(a.save), a.window_s, raw)
            print(f"{n} messages -> {a.save}")
            return 0
        out_dir = Path(tempfile.gettempdir()) / "robo-history"
        out_dir.mkdir(exist_ok=True)
        out = out_dir / f"{session.name if session.is_dir() else session.stem}.rrd"
        n = session_to_rrd(session, out, a.window_s, raw)
        subprocess.Popen([rerun_executable(), str(out), "--hide-welcome-screen"], start_new_session=True,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(f"{n} messages -> {out}; viewer started")
        return 0
    except Exception as exc:
        print(f"to_rerun: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
