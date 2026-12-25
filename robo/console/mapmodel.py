"""The Map tab's state, with no Qt: what a robot's pose and map messages (docs/interfaces.md §9) add up to.

`MapModel` takes the messages as they arrive, in any order, and holds the grid (per tile and layer, with the
revision it came from), the station graph, objects, keyframes, the latest pose and the lab's pose of the robot.
`apply_tiles` returns the tiles that changed, so a view redraws only those; `tile_rgba` turns one tile into pixels
for the layers switched on. The tab (robo/console/tabs/map.py) only paints.

Tiles are applied one at a time by revision: a tile of a message older than the one that last wrote it is dropped,
so a late or repeated message cannot undo a newer one, and a delta needs no base revision to be useful (a base that
does not match only says that something was missed and a full map is wanted: `needs_full`).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

import robo_v1_pb2 as pb
from robo import slam

LAYERS = ("occupancy", "surface_gain", "stuck", "seen", "off_limits")
LAYER_LABELS = {"occupancy": "occupancy", "surface_gain": "surface gain", "stuck": "stuck here", "seen": "seen how often",
                "off_limits": "off limits"}
DEFAULT_LAYERS = frozenset({"occupancy", "stuck", "off_limits"})
OFF_LIMITS_RGB = (217, 70, 239)    # the cells a person marked off limits (the rectangles are drawn in the same colour)
FLAG_ORDER = ("LOST", "STUCK", "TILTED", "SLIP", "VISION_LOST")
GAIN_RANGE = (0.0, 0.6)      # m/s per volt, the ends of the surface-gain colour ramp
OCC_FULL = 3.0               # log-odds at which a cell is drawn as sure
OCC_EDGE_RGB = (238, 243, 250)   # the outline of an occupied region
NO_ECHO_CM = 999.0           # what the firmware reports for no echo (and for a range sensor that is not there)

TileKey = tuple[int, int]

# The path actually driven (robo-control#124): the pose messages, decimated, in runs that break where the pose jumps.
TRAIL_STEP_M = 0.05                    # a point when the robot is this far from the last kept one ...
TRAIL_STEP_RAD = math.radians(5.0)     # ... or has turned this much
TRAIL_JUMP_M = 0.4                     # two pose messages this far apart (they come ~30 times a second): a jump, not a drive
TRAIL_MAX_POINTS = 30000               # all segments together; the oldest points go first


@dataclass
class TrailSegment:
    """One unbroken stretch of the path driven, map frame; `hand` was driven by hand (no run), not on a run's legs."""
    points: list[tuple[float, float]] = field(default_factory=list)
    hand: bool = False
    # When each point was heard, the pose message's stamp_ns (UTC), parallel to `points`; 0 where not known (a point that came
    # from a MapTrail, a trail set by hand). Only a MapTrail's merge reads them: what this console heard after its last point.
    times: list[int] = field(default_factory=list)


def project(kf: pb.Keyframe, x: float, y: float, z: float = 0.0) -> tuple[float, float] | None:
    """The pixel (u, v), at the size of the keyframe's CameraModel, where the map point (x, y) at height z above the
    floor appears in that keyframe; None when it is behind the camera, the camera model is unusable or
    the keyframe does not say where it was taken (no `pose`). A pinhole without the lens distortion: near enough to
    frame an object, not to measure one (the inverse of robo/labeller/placement.py's `ray`)."""
    cam = kf.camera
    if not (cam.fx > 0 and cam.fy > 0 and cam.width > 0 and cam.height > 0 and kf.HasField("pose")):
        return None
    yaw = kf.pose.yaw_rad
    lens_x, lens_y = kf.pose.x_m + cam.mount_x_m * math.cos(yaw), kf.pose.y_m + cam.mount_x_m * math.sin(yaw)
    psi = yaw + kf.pan_rad
    dx, dy = x - lens_x, y - lens_y
    fwd = dx * math.cos(psi) + dy * math.sin(psi)
    right = dx * math.sin(psi) - dy * math.cos(psi)
    down = cam.mount_height_m - z
    sp, cp = math.sin(cam.mount_pitch_rad), math.cos(cam.mount_pitch_rad)
    depth = fwd * cp + down * sp
    if depth < 0.05:
        return None
    return cam.cx + cam.fx * right / depth, cam.cy + cam.fy * (down * cp - fwd * sp) / depth


def footprint_corners(o: pb.MapObject) -> list[tuple[float, float, float]]:
    """The corners of an object's box in the map frame: its footprint on the floor and, when its height is known, at
    that height."""
    c, s = math.cos(o.yaw_rad), math.sin(o.yaw_rad)
    out = []
    for z in ((0.0, o.height_m) if o.height_m > 0 else (0.0,)):
        for ex, ey in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
            lx, ly = ex * o.size_x_m / 2, ey * o.size_y_m / 2
            out.append((o.x_m + c * lx - s * ly, o.y_m + s * lx + c * ly, z))
    return out


@dataclass(frozen=True)
class ObjectView:
    """Where to see an object: a keyframe it was seen in, and its box in that picture as (u0, v0, u1, v1) pixels at
    the size of the keyframe's CameraModel (None: it does not project into the picture; show it whole)."""
    keyframe: pb.Keyframe
    box: tuple[float, float, float, float] | None


def _ramp(t: np.ndarray, stops: list[tuple[float, tuple[int, int, int]]]) -> np.ndarray:
    xs = [s[0] for s in stops]
    return np.stack([np.interp(t, xs, [s[1][c] for s in stops]) for c in range(3)], axis=-1)


GAIN_STOPS = [(0.0, (124, 58, 237)), (0.5, (20, 184, 166)), (1.0, (250, 204, 21))]


@dataclass
class Cone:
    """The range sensor's view in the map frame: its origin, the direction it points, its half-angle and reach."""
    x: float
    y: float
    yaw: float
    half_angle: float
    reach_m: float
    hit_m: float | None        # the reading, when there is one


DEFAULT_CAMERA_FOV_DEG = 54.0   # horizontal: this rover's camera, 648 x 486 px at f = 632 px: 2 atan(324 / 632)
DEFAULT_VIEW_RANGE_M = 1.0      # how far out the camera certifies floor (the mapper's floor measurement reach)


@dataclass
class Wedge:
    """The camera's field of view in the map frame: where the lens is, where it points, how wide and how far it sees
    the floor; `fov_deg` is the full angle and `source` where that number came from."""
    x: float
    y: float
    yaw: float
    half_angle: float
    reach_m: float
    fov_deg: float
    source: str


@dataclass
class Aligned:
    """A rigid map <- lab transform found from one pair of poses (Align)."""
    dyaw: float
    tx: float
    ty: float

    def apply(self, x: float, y: float, yaw: float) -> tuple[float, float, float]:
        c, s = math.cos(self.dyaw), math.sin(self.dyaw)
        return c * x - s * y + self.tx, s * x + c * y + self.ty, _wrap(yaw + self.dyaw)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class _FullInProgress:
    parts: set[int] = field(default_factory=set)
    keys: set[tuple[str, int, int]] = field(default_factory=set)
    layers: set[str] = field(default_factory=set)      # the layers its parts name: those it replaces


class MapModel:
    def __init__(self) -> None:
        self.lab: pb.LabPose | None = None
        self.reset("")

    def reset(self, map_id: str) -> None:
        """A new map is a new frame: nothing of the old one stays (the lab pose and its alignment do not belong to it
        and are kept only as far as the alignment goes, which is dropped)."""
        self.map_id = map_id
        self.revision = 0
        self.cell_m = slam.CELL_M
        self.tile_cells = slam.TILE_CELLS
        self.specs: dict[str, pb.LayerSpec] = {}
        self.tiles: dict[tuple[str, int, int], tuple[int, np.ndarray]] = {}   # (layer, tx, ty) -> (revision, cells)
        self._extent: dict[tuple[str, int, int], tuple[int, int, int, int]] = {}   # the cells of a tile written to
        self._fulls: dict[int, _FullInProgress] = {}
        self.needs_full = False
        self.stations: dict[int, pb.Station] = {}
        self.edges: list[pb.StationEdge] = []
        self.stations_revision = -1
        self.objects: dict[int, pb.MapObject] = {}
        self.objects_revision = -1
        self.backlog = (0, 0)                         # (keyframes waiting to be named, keyframes named) as the labeller says
        self.keyframes: dict[int, pb.Keyframe] = {}
        self.pose: pb.PoseEstimate | None = None
        self.trail: list[TrailSegment] = []           # the path driven: the rover's MapTrail, then the pose messages heard since
        self.trail_stamp_ns = 0                       # the last_stamp_ns of the MapTrail it was built on (0: none heard)
        self.trail_revision = 0
        self.trail_spacing_m = 0.0
        self._trail_kept: tuple[float, float, float] | None = None     # the last point kept: x, y, yaw
        self._trail_prev: tuple[float, float] | None = None            # the last pose message's place
        self.hand_driven = False
        self.align = None
        self.stations_asm = slam.SnapshotAssembler("stations", "edges")
        self.objects_asm = slam.SnapshotAssembler("objects")

    # -- messages ---------------------------------------------------------------------------------------
    def _enter(self, map_id: str) -> bool:
        """Switch to `map_id` when it is a new map; True when that dropped what was held."""
        if map_id != self.map_id:
            self.reset(map_id)
            return True
        return False

    def apply_pose(self, msg: pb.PoseEstimate) -> bool:
        """True when the pose belongs to a new map (the whole picture is to be redrawn). A message without a `map_pose` is no
        pose (docs/interfaces.md section 9): it names the map, and the pose held and the trail stay as they are."""
        switched = bool(msg.map_id) and self._enter(msg.map_id)
        if not msg.HasField("map_pose"):
            return switched
        self.pose = msg
        self._extend_trail(msg.map_pose.x_m, msg.map_pose.y_m, msg.map_pose.yaw_rad,
                           msg.stamp_ns if msg.stamp_clock == pb.TIME_BASE_UTC else 0)
        return switched

    # -- the path driven ----------------------------------------------------------------------------------
    def set_hand_driven(self, hand: bool) -> None:
        """The mapper says the rover is being driven by hand (MapStatus.end_text "mapping (driven by hand): ...") or not: the
        next points go in a segment of the matching kind, which continues from the last point so the line stays whole."""
        if hand != self.hand_driven:
            self.hand_driven = hand
            if self.trail and self.trail[-1].points:
                last = self.trail[-1]
                self.trail.append(TrailSegment([last.points[-1]], hand, [last.times[-1] if last.times else 0]))

    def _extend_trail(self, x: float, y: float, yaw: float, t_ns: int = 0) -> None:
        prev, self._trail_prev = self._trail_prev, (x, y)
        if prev is not None and math.hypot(x - prev[0], y - prev[1]) > TRAIL_JUMP_M:
            self._trail_kept = None                          # a home fix, a loaded map: the line breaks, it does not cross
        if self._trail_kept is None or not self.trail:      # the first point, or the first after a jump: a new stretch
            self.trail.append(TrailSegment([], self.hand_driven))
            self._trail_kept = None
        seg = self.trail[-1]
        k = self._trail_kept
        if k is None or math.hypot(x - k[0], y - k[1]) >= TRAIL_STEP_M or abs(_wrap(yaw - k[2])) >= TRAIL_STEP_RAD:
            if k is None or (x, y) != (k[0], k[1]):
                seg.points.append((x, y))
                seg.times.append(t_ns)
            self._trail_kept = (x, y, yaw)
            self._trim_trail()

    def _trim_trail(self) -> None:
        total = sum(len(s.points) for s in self.trail)
        while total > TRAIL_MAX_POINTS and self.trail:
            drop = min(total - TRAIL_MAX_POINTS, len(self.trail[0].points))
            del self.trail[0].points[:drop]
            del self.trail[0].times[:drop]
            total -= drop
            if not self.trail[0].points and len(self.trail) > 1:
                self.trail.pop(0)

    def set_trail(self, segments: list[tuple[bool, list[tuple[float, float]]]]) -> None:
        """A trajectory the mapper published with the map (`(hand, points)` for each unbroken stretch): it replaces what this
        console heard itself, and live poses go on from its end. For a console that joined mid-run, or reopens a saved map
        (no such message exists yet: the follow-up docs/console.md describes)."""
        self.trail = [TrailSegment(list(p), bool(h), [0] * len(p)) for h, p in segments if p]
        last = self.trail[-1].points[-1] if self.trail else None
        self._trail_kept = None if last is None else (last[0], last[1], self.pose.map_pose.yaw_rad if self.pose else 0.0)
        self._trim_trail()

    def apply_trail(self, msg: pb.MapTrail) -> bool:
        """The rover's own thinned path of this map (docs/interfaces.md section 9, `MapTrail`): it replaces what this console
        drew up to the trail's last point, and the poses this console heard after that time stay, drawn on from the trail's end,
        so a console opened mid-run (or one that missed poses) shows the whole history and then keeps drawing live. A segment
        start breaks the line; a stretch driven by hand keeps its own style. True when the trail changed.

        Not taken: a trail of another map than the one held (the pose and the tiles say which map is the robot's), and one that
        ends earlier than the trail already held (a reply that arrived after a newer message)."""
        if not msg.x_mm or len(msg.y_mm) != len(msg.x_mm):
            return False
        if self.map_id and msg.map_id and msg.map_id != self.map_id:
            return False
        if msg.map_id and not self.map_id:
            self._enter(msg.map_id)
        if self.trail_stamp_ns and msg.last_stamp_ns and msg.last_stamp_ns < self.trail_stamp_ns:
            return False
        flags = list(msg.flags) + [0] * (len(msg.x_mm) - len(msg.flags))
        segs: list[TrailSegment] = []
        for x_mm, y_mm, f in zip(msg.x_mm, msg.y_mm, flags):
            pt, hand = (x_mm / 1000.0, y_mm / 1000.0), bool(f & pb.TRAIL_BY_HAND)
            if not segs or f & pb.TRAIL_SEGMENT_START:
                segs.append(TrailSegment([pt], hand, [0]))
            elif segs[-1].hand != hand:                  # the driver changed: the line goes on, in the new style
                segs.append(TrailSegment([segs[-1].points[-1], pt], hand, [0, 0]))
            else:
                segs[-1].points.append(pt)
                segs[-1].times.append(0)
        # What this console heard itself after the trail's last point stays (only when the clocks are the same, UTC).
        cut = msg.last_stamp_ns if msg.stamp_clock == pb.TIME_BASE_UTC and msg.last_stamp_ns else None
        for own in self.trail if cut is not None else []:
            newer = [(p, t) for p, t in zip(own.points, own.times) if t > cut]
            if not newer:
                continue
            began_before = own.times[0] <= cut          # a stretch that was going on when the trail ended continues it
            if began_before and segs and segs[-1].hand == own.hand:
                segs[-1].points.extend(p for p, _ in newer)
                segs[-1].times.extend(t for _, t in newer)
            elif began_before and segs:
                segs.append(TrailSegment([segs[-1].points[-1]] + [p for p, _ in newer], own.hand,
                                         [0] + [t for _, t in newer]))
            else:
                segs.append(TrailSegment([p for p, _ in newer], own.hand, [t for _, t in newer]))
        self.trail = segs
        self.trail_stamp_ns, self.trail_revision, self.trail_spacing_m = msg.last_stamp_ns, msg.revision, msg.spacing_m
        last = segs[-1].points[-1]
        self._trail_kept = (last[0], last[1], self.pose.map_pose.yaw_rad if self.pose else 0.0)
        self._trim_trail()
        return True

    def trail_points(self) -> int:
        return sum(len(s.points) for s in self.trail)

    def apply_tiles(self, msg: pb.MapTiles) -> set[TileKey] | None:
        """The tiles whose pixels changed, as (tx, ty); None when the message switched to another map (all tiles are
        new then: `tile_keys()` lists them)."""
        switched = self._enter(msg.map_id)
        n = msg.tile_cells or slam.TILE_CELLS
        if switched or not self.tiles:
            self.cell_m, self.tile_cells = msg.cell_m or slam.CELL_M, n
        elif n != self.tile_cells:
            return set()                          # a tile size that changes mid-map is not a thing we draw
        for s in msg.layers:
            self.specs[s.name] = s
        rev = msg.revision
        if not msg.full and rev > self.revision and msg.base_revision != self.revision:
            self.needs_full = True       # a revision was missed (a later part of the same revision is not a gap)
        dirty: set[TileKey] = set()
        full = self._fulls.setdefault(rev, _FullInProgress()) if msg.full else None
        if full is not None:
            full.layers.update(s.name for s in msg.layers)
        for t in msg.tiles:
            spec = self.specs.get(t.layer)
            if spec is None or t.layer not in LAYERS:
                continue                          # a layer nobody described, or one this tab does not know
            key = (t.layer, t.tx, t.ty)
            if full is not None:
                full.keys.add(key)
            held = self.tiles.get(key)
            if held is not None and held[0] > rev:
                continue                          # a newer message already wrote this tile
            try:
                cells = slam.decode_cells(t.cells, spec, msg.compression, n)
            except Exception:
                continue
            if held is not None and held[0] == rev and np.array_equal(held[1], cells):
                continue
            self.tiles[key] = (rev, cells)
            self._note_extent(key, cells, spec.unknown_raw)
            dirty.add((t.tx, t.ty))
        if full is not None:
            full.parts.add(msg.part or 1)
            if len(full.parts) >= (msg.parts or 1):
                dirty |= self._finish_full(rev, full)
        self.revision = max(self.revision, rev)
        return None if switched else dirty

    def _note_extent(self, key: tuple[str, int, int], cells: np.ndarray, unknown: int) -> None:
        known = cells != unknown
        cols, rows = np.flatnonzero(known.any(axis=0)), np.flatnonzero(known.any(axis=1))
        if len(cols):
            self._extent[key] = (int(cols[0]), int(rows[0]), int(cols[-1]) + 1, int(rows[-1]) + 1)
        else:
            self._extent.pop(key, None)

    def _finish_full(self, rev: int, full: _FullInProgress) -> set[TileKey]:
        """A full map's last part arrived: tiles older than it that it does not carry are gone, in the layers it
        names. A full answer to a query for some layers (MapRequest.layers) leaves the other layers' tiles as they were."""
        gone = [k for k, (r, _) in self.tiles.items() if r < rev and k[0] in full.layers and k not in full.keys]
        dirty = set()
        for k in gone:
            del self.tiles[k]
            self._extent.pop(k, None)
            dirty.add((k[1], k[2]))
        for r in [r for r in self._fulls if r <= rev]:
            del self._fulls[r]
        if rev >= self.revision:
            self.needs_full = False
        return dirty

    def apply_stations(self, msg: pb.MapStations) -> bool:
        """True when the station graph changed (a station added, a pose moved by a correction)."""
        self._enter(msg.map_id)
        whole = self.stations_asm.add(msg)
        if whole is None or whole.revision < self.stations_revision:
            return False
        stations = {s.id: s for s in whole.stations}
        edges = list(whole.edges)
        changed = (self.stations_revision != whole.revision or
                   {i: s.SerializeToString() for i, s in stations.items()} !=
                   {i: s.SerializeToString() for i, s in self.stations.items()} or
                   [e.SerializeToString() for e in edges] != [e.SerializeToString() for e in self.edges])
        self.stations, self.edges, self.stations_revision = stations, edges, whole.revision
        return changed

    def apply_objects(self, msg: pb.MapObjects) -> bool:
        self._enter(msg.map_id)
        whole = self.objects_asm.add(msg)
        if whole is None or whole.revision < self.objects_revision:
            return False
        self.objects = {o.id: o for o in whole.objects}
        self.objects_revision = whole.revision
        self.backlog = (whole.keyframes_waiting, whole.keyframes_named)
        return True

    def apply_keyframe(self, msg: pb.Keyframe) -> None:
        self._enter(msg.map_id)
        self.keyframes[msg.id] = msg

    def apply_lab_pose(self, msg: pb.LabPose) -> None:
        self.lab = msg

    # -- what there is ---------------------------------------------------------------------------------
    @property
    def has_data(self) -> bool:
        return self.pose is not None or bool(self.tiles) or bool(self.stations)

    def tile_keys(self) -> set[TileKey]:
        return {(k[1], k[2]) for k in self.tiles}

    def layer_state(self, layer: str) -> str:
        """"unknown" until the mapper has described any layer of this map (nothing can be said yet), then "absent" for a
        layer it has not described (it does not publish it), "empty" for one it has but with no cell yet, else "cells"."""
        if not self.specs:
            return "unknown"
        if layer not in self.specs:
            return "absent"
        return "cells" if any(k[0] == layer for k in self._extent) else "empty"

    def bounds_m(self) -> tuple[float, float, float, float] | None:
        """(x0, y0, x1, y1) in metres of the cells that hold something, the stations and the pose together; None
        when there is nothing."""
        xs: list[float] = []
        ys: list[float] = []
        n = self.tile_cells
        for (_, tx, ty), (cx0, cy0, cx1, cy1) in self._extent.items():
            xs += [(tx * n + cx0) * self.cell_m, (tx * n + cx1) * self.cell_m]
            ys += [(ty * n + cy0) * self.cell_m, (ty * n + cy1) * self.cell_m]
        for s in self.placed_stations():
            xs.append(s.pose.x_m)
            ys.append(s.pose.y_m)
        if self.pose is not None:
            xs.append(self.pose.map_pose.x_m)
            ys.append(self.pose.map_pose.y_m)
        return (min(xs), min(ys), max(xs), max(ys)) if xs else None

    def flags(self) -> list[str]:
        """The pose's active flags in the order they matter, then any a robot added."""
        if self.pose is None:
            return []
        have = list(self.pose.flags)
        return [f for f in FLAG_ORDER if f in have] + [f for f in have if f not in FLAG_ORDER]

    def uncertainty(self) -> tuple[float, float, float] | None:
        """The pose's position covariance as an ellipse (semi-major, semi-minor, angle of the major axis) at one
        sigma, in metres and radians; None without a covariance."""
        if self.pose is None or len(self.pose.covariance) != 9:
            return None
        c = self.pose.covariance
        a, b, d = float(c[0]), 0.5 * float(c[1] + c[3]), float(c[4])
        mean, diff = (a + d) / 2, math.hypot((a - d) / 2, b)
        lam1, lam2 = max(mean + diff, 0.0), max(mean - diff, 0.0)
        return math.sqrt(lam1), math.sqrt(lam2), 0.5 * math.atan2(2 * b, a - d)

    def placed_stations(self) -> list[pb.Station]:
        """The stations that have a place on the map, by id. One without a `pose` is a station (counted, with its pictures)
        that is drawn nowhere."""
        return [s for _, s in sorted(self.stations.items()) if s.HasField("pose")]

    def path(self) -> list[tuple[float, float]]:
        """The stations in order, as the path the robot took through them."""
        return [(s.pose.x_m, s.pose.y_m) for s in self.placed_stations()]

    def match_edges(self) -> list[tuple[tuple[float, float], tuple[float, float]]]:
        """Pairs of station positions the robot recognised as the same place (a loop closure)."""
        out = []
        placed = {s.id: s for s in self.placed_stations()}
        for e in self.edges:
            a, b = placed.get(e.from_id), placed.get(e.to_id)
            if e.kind == "match" and a is not None and b is not None:
                out.append(((a.pose.x_m, a.pose.y_m), (b.pose.x_m, b.pose.y_m)))
        return out

    def lab_in_map(self) -> tuple[float, float, float] | None:
        """The lab cameras' pose of the robot in the map frame; None until `align_lab` has related the frames
        (nothing on the bus does: the lab frame has its own origin)."""
        if self.lab is None or self.align is None:
            return None
        return self.align.apply(self.lab.x_m, self.lab.y_m, math.radians(self.lab.yaw_deg))

    def align_lab(self) -> bool:
        """Take the lab pose and the map pose as the same place, now: the transform that carries the one onto the
        other. False without both."""
        if self.lab is None or self.pose is None:
            return False
        lyaw = math.radians(self.lab.yaw_deg)
        dyaw = _wrap(self.pose.map_pose.yaw_rad - lyaw)
        c, s = math.cos(dyaw), math.sin(dyaw)
        self.align = Aligned(dyaw, self.pose.map_pose.x_m - (c * self.lab.x_m - s * self.lab.y_m),
                             self.pose.map_pose.y_m - (s * self.lab.x_m + c * self.lab.y_m))
        return True

    def object_at(self, x: float, y: float, slack_m: float) -> pb.MapObject | None:
        """The object whose footprint (grown by slack_m) holds the point, the nearest centre first."""
        best, best_d = None, float("inf")
        for o in self.objects.values():
            c, s = math.cos(-o.yaw_rad), math.sin(-o.yaw_rad)
            dx, dy = x - o.x_m, y - o.y_m
            lx, ly = c * dx - s * dy, s * dx + c * dy
            if abs(lx) <= o.size_x_m / 2 + slack_m and abs(ly) <= o.size_y_m / 2 + slack_m:
                d = math.hypot(dx, dy)
                if d < best_d:
                    best, best_d = o, d
        return best

    def object_view(self, o: pb.MapObject) -> ObjectView | None:
        """The picture to show of an object: the newest keyframe it was seen in that has a picture and shows the whole
        box, else the newest that shows its centre, else the newest with a picture (shown whole); None when none of
        its keyframes with a picture has been received."""
        fallback = centred = None
        for kid in reversed(o.keyframe_ids):
            kf = self.keyframes.get(kid)
            if kf is None or not kf.image_url:
                continue
            fallback = fallback or ObjectView(kf, None)
            pts = [project(kf, *c) for c in footprint_corners(o)]
            if any(q is None for q in pts):
                continue
            us, vs = [q[0] for q in pts], [q[1] for q in pts]
            w, h = kf.camera.width, kf.camera.height
            box = (max(min(us), 0.0), max(min(vs), 0.0), min(max(us), w), min(max(vs), h))
            if box[2] - box[0] < 2 or box[3] - box[1] < 2:
                continue
            if min(us) >= 0 and min(vs) >= 0 and max(us) <= w and max(vs) <= h:
                return ObjectView(kf, box)
            centre = project(kf, o.x_m, o.y_m, o.height_m / 2)
            if centred is None and centre is not None and 0 <= centre[0] <= w and 0 <= centre[1] <= h:
                centred = ObjectView(kf, box)
        return centred or fallback

    def describe_object(self, o: pb.MapObject) -> str:
        """What a click on an object shows: label, confidence, and the keyframes it was seen in (with where each
        was taken and the picture's address)."""
        lines = [f"{o.label or '(no label)'}  {o.confidence * 100:.0f}%",
                 f"at {o.x_m:.2f}, {o.y_m:.2f} m   {o.size_x_m:.2f} x {o.size_y_m:.2f} m"]
        if o.operator_edited:
            lines.append("made or changed by an operator" + (f" (combined from {', '.join('#%d' % i for i in o.merged_from)})"
                                                              if o.merged_from else ""))
        if not o.keyframe_ids:
            lines.append("from: no keyframe")
        for kid in o.keyframe_ids[:4]:
            kf = self.keyframes.get(kid)
            if kf is None:
                lines.append(f"from keyframe {kid} (not received)")
            else:
                lines.append(f"from keyframe {kid}, station {kf.station_id}, pan {math.degrees(kf.pan_rad):+.0f} deg")
                if kf.image_url:
                    lines.append(f"  {kf.image_url}")
        if len(o.keyframe_ids) > 4:
            lines.append(f"and {len(o.keyframe_ids) - 4} more")
        return "\n".join(lines)

    # -- the camera's view ------------------------------------------------------------------------------
    def camera_model(self) -> pb.CameraModel | None:
        """The newest Keyframe's CameraModel that says its focal length (the mapper's own calibration), or None."""
        for kid in sorted(self.keyframes, reverse=True):
            cam = self.keyframes[kid].camera
            if cam.fx > 0 and cam.width > 0:
                return cam
        return None

    def camera_fov(self, geometry: dict) -> tuple[float, str]:
        """The camera's horizontal field of view in degrees and where it came from: the newest Keyframe's CameraModel
        (the mapper's own calibration: 2 atan(width / 2 fx)), else the description's `mast_fov_deg`, else the default
        of 54 degrees for this rover's camera (DEFAULT_CAMERA_FOV_DEG)."""
        cam = self.camera_model()
        if cam is not None:
            return math.degrees(2 * math.atan(cam.width / (2 * cam.fx))), "the keyframe's camera model"
        if float(geometry.get("mast_fov_deg") or 0) > 0:
            return float(geometry["mast_fov_deg"]), "the description's mast_fov_deg"
        return DEFAULT_CAMERA_FOV_DEG, f"the default for this rover's camera ({DEFAULT_CAMERA_FOV_DEG:g} degrees)"

    @staticmethod
    def pan_rad(geometry: dict, state: pb.State | None, has_pan: bool) -> float:
        """The head's pan in radians, counter-clockwise from straight ahead, from the State's pan actuator (0 when there
        is no pan or no State yet)."""
        act = next((a for a in state.actuators if a.name == "pan"), None) if state is not None and has_pan else None
        if act is None:
            return 0.0
        sign = -1.0 if geometry.get("pan_positive", "left") == "right" else 1.0
        return math.radians((act.applied - float(geometry.get("pan_zero_deg", 90))) * sign)

    def view_wedge(self, geometry: dict, state: pb.State | None, has_pan: bool, reach_m: float = DEFAULT_VIEW_RANGE_M
                   ) -> Wedge | None:
        """The camera's field of view as a wedge on the map: from the camera (on the mast `mast_x_m` ahead of the
        origin) along the heading plus the pan, `reach_m` out; None without a pose."""
        if self.pose is None or reach_m <= 0:
            return None
        mp = self.pose.map_pose
        yaw = mp.yaw_rad + self.pan_rad(geometry, state, has_pan)
        mast = float(geometry.get("mast_x_m", 0.0))
        fov, source = self.camera_fov(geometry)
        return Wedge(mp.x_m + math.cos(mp.yaw_rad) * mast, mp.y_m + math.sin(mp.yaw_rad) * mast, yaw,
                     math.radians(fov) / 2, reach_m, fov, source)

    def station_at(self, x: float, y: float, slack_m: float) -> pb.Station | None:
        """The station nearest the point, within slack_m."""
        best, best_d = None, slack_m
        for s in self.placed_stations():
            d = math.hypot(s.pose.x_m - x, s.pose.y_m - y)
            if d <= best_d:
                best, best_d = s, d
        return best

    def station_keyframes(self, s: pb.Station) -> list[pb.Keyframe]:
        """The keyframes taken at a station that have been received and have a picture, oldest first."""
        ids = list(s.keyframe_ids) or [k for k, kf in sorted(self.keyframes.items()) if kf.station_id == s.id]
        return [self.keyframes[k] for k in ids if k in self.keyframes and self.keyframes[k].image_url]

    def object_views(self, o: pb.MapObject) -> list[ObjectView]:
        """Every keyframe an object was seen in that has a picture, with the object's box in it where it projects into
        the picture: the newest ones that show the object first, the ones it does not project into after them."""
        views = []
        for kid in reversed(o.keyframe_ids):
            kf = self.keyframes.get(kid)
            if kf is None or not kf.image_url:
                continue
            pts = [project(kf, *c) for c in footprint_corners(o)]
            box = None
            if all(q is not None for q in pts):
                us, vs = [q[0] for q in pts], [q[1] for q in pts]
                w, h = kf.camera.width, kf.camera.height
                b = (max(min(us), 0.0), max(min(vs), 0.0), min(max(us), w), min(max(vs), h))
                if b[2] - b[0] >= 2 and b[3] - b[1] >= 2:
                    box = b
            views.append(ObjectView(kf, box))
        return sorted(views, key=lambda v: v.box is None)

    # -- the sonar --------------------------------------------------------------------------------------
    @staticmethod
    def echo_cm(state: pb.State | None, geometry: dict) -> float | None:
        """The range sensor's reading in cm when it is a real echo: valid, above 0 and within the sensor's reach. The
        firmware reports 999 for no echo (and does so for a sensor that is gone), which is not a reading."""
        reading = next((s for s in state.sensors if s.name == "range"), None) if state is not None else None
        if reading is None or not reading.valid or reading.value <= 0 or reading.value >= NO_ECHO_CM:
            return None
        reach = float(geometry.get("range_max_cm") or 400.0)
        return float(reading.value) if reading.value <= reach else None

    def sonar_cone(self, geometry: dict, state: pb.State | None, has_pan: bool, has_range: bool) -> Cone | None:
        """The range sensor's cone in the map frame from the pose and the State (the pan actuator's applied angle, the
        range sensor's reading in cm) and the description's geometry keys; None when the robot has no pose, no range
        sensor, or no State. A sensor that does not ride on the pan points straight ahead."""
        if self.pose is None or state is None or not has_range:
            return None
        pan_rad = 0.0
        on_pan = geometry.get("range_on") == "pan" and has_pan
        if on_pan:
            act = next((a for a in state.actuators if a.name == "pan"), None)
            if act is None:
                return None
            sign = -1.0 if geometry.get("pan_positive", "left") == "right" else 1.0
            pan_rad = math.radians((act.applied - float(geometry.get("pan_zero_deg", 90))) * sign)
        reach = float(geometry.get("range_max_cm") or 400.0) / 100.0
        echo = self.echo_cm(state, geometry)
        hit = echo / 100.0 if echo is not None else None
        mp = self.pose.map_pose
        yaw = mp.yaw_rad + pan_rad
        face = float(geometry.get("range_sensor_x_m", geometry.get("body_radius_m", 0.1)))
        if on_pan:        # the face is `face` ahead of the pan axis, which is `mast_x_m` ahead of the origin
            mast = float(geometry.get("mast_x_m", 0.0))
            x = mp.x_m + math.cos(mp.yaw_rad) * mast + math.cos(yaw) * face
            y = mp.y_m + math.sin(mp.yaw_rad) * mast + math.sin(yaw) * face
        else:
            x, y = mp.x_m + math.cos(mp.yaw_rad) * face, mp.y_m + math.sin(mp.yaw_rad) * face
        return Cone(x, y, yaw, math.radians(float(geometry.get("range_fov_deg", 15))) / 2, reach, hit)

    # -- pixels -----------------------------------------------------------------------------------------
    def tile_rgba(self, tx: int, ty: int, layers: frozenset[str] | set[str]) -> np.ndarray | None:
        """One tile as RGBA uint8 (n x n x 4), image row 0 at the top (the highest y), for the layers switched on;
        None when none of those layers has this tile. Cells nothing is known about are transparent."""
        n = self.tile_cells
        out = np.zeros((n, n, 4), dtype=np.float32)
        any_layer = False

        def get(layer: str) -> np.ndarray | None:
            held = self.tiles.get((layer, tx, ty)) if layer in layers else None
            return held[1] if held is not None else None

        def phys(layer: str, raw: np.ndarray) -> np.ndarray:
            sp = self.specs[layer]
            return raw.astype(np.float32) * (sp.scale or 1.0) + sp.offset

        def blend(mask: np.ndarray, rgb: np.ndarray | tuple, alpha: np.ndarray | float) -> None:
            a = np.broadcast_to(np.asarray(alpha, dtype=np.float32), mask.shape) * mask
            a = a[..., None]
            out[..., :3] = out[..., :3] * (1 - a) + np.asarray(rgb, dtype=np.float32) * a
            out[..., 3:] = np.maximum(out[..., 3:], a * 255)

        occ = get("occupancy")
        if occ is not None:
            any_layer = True
            v = phys("occupancy", occ)
            known = occ != self.specs["occupancy"].unknown_raw
            t = np.clip(np.abs(v) / OCC_FULL, 0, 1)[..., None]
            free_rgb = np.array([34, 42, 56], np.float32) * (1 - t) + np.array([56, 72, 98], np.float32) * t
            occ_rgb = np.array([128, 138, 158], np.float32) * (1 - t) + np.array([214, 220, 232], np.float32) * t
            blend(known & (v <= 0), free_rgb, 1.0)
            blend(known & (v > 0), occ_rgb, 1.0)
            # An outline: an occupied cell with a cell beside it that is not occupied is drawn bright, so a wall is a
            # crisp line a cell thick whatever the zoom (a tile's own edge is not an edge: the cell beside it is
            # in another tile, taken to be as this one's).
            solid = np.pad(known & (v > 0), 1, mode="edge")
            inside = solid[1:-1, 1:-1] & solid[:-2, 1:-1] & solid[2:, 1:-1] & solid[1:-1, :-2] & solid[1:-1, 2:]
            blend(known & (v > 0) & ~inside, OCC_EDGE_RGB, np.clip(t[..., 0] * 1.5, 0.35, 1.0))   # weak cells stay dim
        gain = get("surface_gain")
        if gain is not None:
            any_layer = True
            g = phys("surface_gain", gain)
            known = (gain != self.specs["surface_gain"].unknown_raw) & (g > 0)
            lo, hi = GAIN_RANGE
            blend(known, _ramp(np.clip((g - lo) / (hi - lo), 0, 1), GAIN_STOPS), 0.8)
        seen = get("seen")
        if seen is not None:
            any_layer = True
            s = phys("seen", seen)
            blend(s > 0, (251, 146, 60), np.clip(np.log1p(np.maximum(s, 0)) / math.log(256), 0, 1) * 0.65)
        off = get("off_limits")
        if off is not None:
            any_layer = True
            blend(off != self.specs["off_limits"].unknown_raw, OFF_LIMITS_RGB, 0.45)
        stuck = get("stuck")
        if stuck is not None:
            any_layer = True
            blend(stuck != self.specs["stuck"].unknown_raw, (239, 68, 68), 1.0)
        if not any_layer:
            return None
        return np.ascontiguousarray(np.flipud(np.clip(out, 0, 255).astype(np.uint8)))
