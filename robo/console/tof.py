"""A robot's time-of-flight range sensor in the console: over its video, in the status line, on the map (docs/console.md
"The range sensor's zones", robo-control#190).

The rover carries a VL53L8CX on its pan head beside the camera: 8 x 8 zones (or 4 x 4), each a range in millimetres with the
sensor's own status. Its frames reach the bus inside the run's record, `rec/events` (docs/interfaces.md section 15): a record of
kind 19 whose payload is the frame as the rover records it (rover-bot `pi/slam/tof_record.hpp`). Nothing else carries them.

Four parts, none of which needs a window except the last:
  * the decoding (`decode_frame`, `frames_in`): a `RecordEvents` in, frames out;
  * the store (`TofStore`): the newest frame, how old it is here, the rate the robot takes them at, what it says in a line;
  * the geometry (`Mount`, `Lens`, `zone_quad`, `map_fan`): where a zone falls in the camera's picture and on the map. The
    sensor's place comes from the robot's description and the camera's model from the mapper's keyframes; what neither says
    is assumed, and `Mount.assumed` and `Lens.source` say so;
  * the painting (`paint_zones`).

The picture and the map show the console's own reading of a frame, for a person to look at. They are not the mapper's
classification of it (rover-bot `pi/slam/tof_geometry.hpp`), which also weighs the sensor's sigma and the mount's pitch.
"""
from __future__ import annotations

import math
import struct
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable, Mapping

import robo_v1_pb2 as pb

EVENTS_FORMAT = "rover-events-1"        # the record format this module reads (RecordEvents.format)
KIND_TOF = 19                           # rover-bot pi/slam/messages.hpp kEvTof
REC_HEAD = struct.Struct("<qHHI")       # a record: int64 boot_ns, u16 kind, u16 0, u32 payload length
STATUS_NO_TARGET = 255                  # the sensor's code for "nothing in this zone" (ST UM3109 table 4)

STALE_S = 0.6             # a frame older than this (since it arrived here) is not drawn: three periods at 5 Hz
RATE_WINDOW_S = 2.0       # the rate is counted over the frames of this long, on the robot's clock
DEFAULT_FOV_DEG = 45.0    # the VL53L8CX's field, each way (ST DS14161 table 2); the description's tof_fov_deg replaces it
DEFAULT_CAMERA_FOV_DEG = 54.0   # as mapmodel.DEFAULT_CAMERA_FOV_DEG: this rover's camera
DEFAULT_CAMERA = "mast"   # the camera the sensor sits beside; the description's tof_camera replaces it
FAR_M = 4.0               # where a zone with no range is drawn in the picture (the sensor's reach)
FLOOR_TOL_M = 0.03        # a return within this of the floor's level is floor ...
FLOOR_TOL_SHARE = 0.06    # ... or within this share of its distance (a degree of pitch is 1.7 % of it)


# ---- decoding -------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class TofFrame:
    """One depth frame. Row 0 is the top row of the sensor's view and column 0 its left column, seen from behind the
    sensor looking out; zone (row, col) is index row * side + col."""
    boot_ns: int                  # the robot's boot clock at the end of the read
    side: int                     # 4 or 8
    range_mm: tuple[int, ...]     # 0: no target
    sigma_mm: tuple[int, ...]     # the sensor's own estimate of the range's sd
    status: bytes                 # the sensor's target status, as it gives it
    valid: bytes                  # 1: a range the sensor vouches for

    def ok(self, k: int) -> bool:
        return bool(self.valid[k]) and self.range_mm[k] > 0


def decode_frame(boot_ns: int, payload: bytes) -> TofFrame | None:
    """A kind-19 record's payload: u8 side, 7 zero bytes, then for the side x side zones in row order u16 range_mm[n],
    u16 sigma_mm[n], u8 status[n], u8 valid[n], little endian. None when it is not the size its side says."""
    if len(payload) < 8 or payload[0] not in (4, 8):
        return None
    side = payload[0]
    n = side * side
    if len(payload) != 8 + 6 * n:
        return None
    words = struct.unpack_from(f"<{2 * n}H", payload, 8)
    return TofFrame(int(boot_ns), side, words[:n], words[n:], bytes(payload[8 + 4 * n:8 + 5 * n]),
                    bytes(payload[8 + 5 * n:8 + 6 * n]))


def encode_frame(f: TofFrame) -> bytes:
    """The payload `decode_frame` reads (for the tests and a fake robot)."""
    n = f.side * f.side
    return bytes([f.side]) + bytes(7) + struct.pack(f"<{2 * n}H", *f.range_mm, *f.sigma_mm) + bytes(f.status) + bytes(f.valid)


def record(f: TofFrame) -> bytes:
    """The frame as one record of `RecordEvents.records`."""
    payload = encode_frame(f)
    return REC_HEAD.pack(f.boot_ns, KIND_TOF, 0, len(payload)) + payload


def frames_in(msg: pb.RecordEvents) -> list[TofFrame]:
    """The time-of-flight frames of one `rec/events` batch, in its order. A batch of another format, or one cut short,
    gives what could be read before the fault (none for another format)."""
    if msg.format != EVENTS_FORMAT:
        return []
    data, out, at = msg.records, [], 0
    while at + REC_HEAD.size <= len(data):
        boot_ns, kind, _zero, length = REC_HEAD.unpack_from(data, at)
        at += REC_HEAD.size
        if at + length > len(data):
            break
        if kind == KIND_TOF:
            f = decode_frame(boot_ns, data[at:at + length])
            if f is not None:
                out.append(f)
        at += length
    return out


# ---- the store ------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class TofStatus:
    heard: bool = False           # a frame has arrived since the console started
    fresh: bool = False           # the newest is younger than STALE_S
    age_s: float = 0.0            # since the newest arrived here
    rate_hz: float = 0.0          # frames a second on the robot's clock, over RATE_WINDOW_S (0: fewer than two frames)
    side: int = 0
    zones: int = 0
    valid: int = 0                # zones with a range the sensor vouches for
    nearest_mm: int = 0           # the nearest of those (0: none)
    no_target: int = 0            # zones in which the sensor saw nothing
    not_vouched: int = 0          # zones with a status the sensor does not vouch for
    frames: int = 0               # frames heard since the console started


class TofStore:
    """The robot's recent frames. `clock` is this machine's (monotonic seconds): a frame's age is counted from its
    arrival here, since its own time is the robot's boot clock."""

    def __init__(self, clock: Callable[[], float] = time.monotonic, keep: int = 64) -> None:
        self.clock = clock
        self.frames: deque[TofFrame] = deque(maxlen=keep)
        self.arrived = 0.0
        self.count = 0

    def add(self, f: TofFrame) -> None:
        if self.frames and f.boot_ns < self.frames[-1].boot_ns:
            self.frames.clear()               # the robot's clock went back: it restarted
        self.frames.append(f)
        self.arrived = self.clock()
        self.count += 1

    def add_events(self, msg: pb.RecordEvents) -> int:
        frames = frames_in(msg)
        for f in frames:
            self.add(f)
        return len(frames)

    def age_s(self) -> float | None:
        return self.clock() - self.arrived if self.frames else None

    def fresh(self) -> TofFrame | None:
        """The newest frame while it is young enough to draw."""
        age = self.age_s()
        return self.frames[-1] if age is not None and age <= STALE_S else None

    def rate_hz(self) -> float:
        if len(self.frames) < 2:
            return 0.0
        newest = self.frames[-1].boot_ns
        window = [f.boot_ns for f in self.frames if newest - f.boot_ns <= RATE_WINDOW_S * 1e9]
        span = (window[-1] - window[0]) / 1e9
        return (len(window) - 1) / span if len(window) >= 2 and span > 0 else 0.0

    def status(self) -> TofStatus:
        if not self.frames:
            return TofStatus(frames=self.count)
        f, age = self.frames[-1], self.age_s()
        n = f.side * f.side
        good = [f.range_mm[k] for k in range(n) if f.ok(k)]
        none = sum(1 for k in range(n) if not f.ok(k) and (f.status[k] == STATUS_NO_TARGET or f.range_mm[k] == 0))
        return TofStatus(heard=True, fresh=age <= STALE_S, age_s=age, rate_hz=self.rate_hz(), side=f.side, zones=n,
                         valid=len(good), nearest_mm=min(good, default=0), no_target=none,
                         not_vouched=n - len(good) - none, frames=self.count)


def metres(mm: float) -> str:
    return f"{mm / 1000:.2f} m"


def status_line(s: TofStatus) -> tuple[str, str]:
    """The status in one line, and how it reads: "ok", "warn" (fresh but no zone has a range), "bad" (frames stopped) or
    "muted" (none heard yet: the console then shows no line at all)."""
    if not s.heard:
        return "no frames heard", "muted"
    if not s.fresh:
        age = f"{s.age_s:.1f} s" if s.age_s < 60 else f"{s.age_s / 60:.0f} min"
        return f"STALE: the last frame came {age} ago", "bad"
    bits = [f"{s.side}x{s.side}", f"{s.rate_hz:.1f} Hz" if s.rate_hz > 0 else "rate not known yet",
            f"nearest {metres(s.nearest_mm)}" if s.valid else "no range in any zone", f"{s.valid} of {s.zones} zones valid"]
    rest = [f"{count} {what}" for count, what in ((s.no_target, "no target"), (s.not_vouched, "not vouched for")) if count]
    if rest:
        bits.append(", ".join(rest))
    return "  ·  ".join(bits), "ok" if s.valid else "warn"


# ---- geometry -------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class Mount:
    """Where the sensor is: on the pan head with the camera, looking where the camera looks."""
    fov_deg: float = DEFAULT_FOV_DEG   # its field, each way
    x_m: float = 0.0                   # its face ahead of the pan axis
    y_m: float = 0.0                   # ... and to the left of it
    lens_x_m: float = 0.0              # the camera's lens ahead of the pan axis
    mast_x_m: float = 0.0              # the pan axis ahead of the robot's origin
    height_m: float | None = None      # above the floor; None: not known
    camera: str = DEFAULT_CAMERA       # the camera it sits beside
    described: bool = False            # the robot's description says it has the sensor
    assumed: tuple[str, ...] = ()      # what was not given and is assumed, in words


def mount_from(geometry: Mapping, camera: pb.CameraModel | None = None) -> Mount:
    """The sensor's place from the description's geometry keys (`tof_fov_deg`, `tof_x_m`, `tof_y_m`, `tof_height_m`,
    `tof_camera`, `mast_lens_x_m`, `mast_x_m`; docs/interfaces.md section 3). A key that is absent is assumed: the field
    is the VL53L8CX's 45 degrees, the sensor is at the lens (no offset), its height is the camera's in the mapper's
    keyframes (`camera`), else not known."""
    def num(key: str) -> float | None:
        try:
            return float(geometry[key]) if geometry.get(key) is not None else None
        except (TypeError, ValueError):
            return None
    assumed = []
    fov = num("tof_fov_deg")
    if not fov or fov <= 0:
        fov = DEFAULT_FOV_DEG
        assumed.append(f"a field of {DEFAULT_FOV_DEG:g} degrees")
    lens_x = num("mast_lens_x_m") or 0.0
    x, y = num("tof_x_m"), num("tof_y_m")
    if x is None or y is None:
        assumed.append("the sensor at the lens")
    height = num("tof_height_m")
    if not height or height <= 0:
        height = camera.mount_height_m if camera is not None and camera.mount_height_m > 0 else None
        assumed.append("the sensor at the camera's height" if height else "no height: only level and rising zones are placed")
    return Mount(fov_deg=fov, x_m=lens_x if x is None else x, y_m=y or 0.0, lens_x_m=lens_x, mast_x_m=num("mast_x_m") or 0.0,
                 height_m=height, camera=str(geometry.get("tof_camera") or DEFAULT_CAMERA),
                 described=any(str(k).startswith("tof_") for k in geometry), assumed=tuple(assumed))


def zone_angles(side: int, fov_deg: float, row: float, col: float) -> tuple[float, float]:
    """A zone's direction from the sensor's axis, radians: azimuth (left positive) and elevation (up positive). Whole
    numbers give a zone's centre; halves between them its edges."""
    pitch = math.radians(fov_deg) / side
    return (0.5 * (side - 1) - col) * pitch, (0.5 * (side - 1) - row) * pitch


def ray(az: float, el: float) -> tuple[float, float, float]:
    """The unit ray in the head's frame: x ahead, y left, z up."""
    return math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)


@dataclass(frozen=True)
class Lens:
    """A pinhole camera in shares of the picture: u = cx - fx * left / ahead across its width, v = cy - fy * up / ahead
    down its height. `source` says where the numbers came from."""
    fx: float
    fy: float
    cx: float = 0.5
    cy: float = 0.5
    source: str = ""


def lens_from(camera: pb.CameraModel | None, geometry: Mapping, aspect: float) -> Lens:
    """The camera's model: the newest keyframe's (the mapper's own calibration), else the description's `mast_fov_deg`
    across a picture `aspect` wide for its height, else 54 degrees. Lens distortion is not applied."""
    if camera is not None and camera.fx > 0 and camera.width > 0 and camera.height > 0:
        return Lens(camera.fx / camera.width, (camera.fy or camera.fx) / camera.height,
                    camera.cx / camera.width if camera.cx > 0 else 0.5, camera.cy / camera.height if camera.cy > 0 else 0.5,
                    "the keyframe's camera model")
    fov = float(geometry.get("mast_fov_deg") or 0)
    source = "the description's mast_fov_deg"
    if fov <= 0:
        fov, source = DEFAULT_CAMERA_FOV_DEG, f"the default for this rover's camera ({DEFAULT_CAMERA_FOV_DEG:g} degrees)"
    fx = 0.5 / math.tan(math.radians(fov) / 2)
    return Lens(fx, fx * aspect, source=source)


def project(lens: Lens, mount: Mount, az: float, el: float, range_m: float) -> tuple[float, float] | None:
    """Where the point `range_m` along a sensor ray falls in the picture, as shares of its width and height (0, 0 the top
    left). The sensor and the camera turn together and look the same way, so only the sensor's offset from the lens
    matters, and less the farther the point is. None when the point is not ahead of the lens."""
    dx, dy, dz = ray(az, el)
    ahead = range_m * dx + (mount.x_m - mount.lens_x_m)
    if ahead <= 1e-3:
        return None
    return lens.cx - lens.fx * (range_m * dy + mount.y_m) / ahead, lens.cy - lens.fy * (range_m * dz) / ahead


def zone_range_m(f: TofFrame, k: int) -> float:
    """The range a zone is drawn at: its own when the sensor vouches for it, else the sensor's reach."""
    return f.range_mm[k] / 1000.0 if f.ok(k) else FAR_M


def zone_quad(lens: Lens, mount: Mount, f: TofFrame, row: int, col: int) -> list[tuple[float, float]] | None:
    """The zone's four corners in the picture (shares of its size; top left, top right, bottom right, bottom left), at the
    zone's range. None when a corner is not ahead of the lens."""
    r = zone_range_m(f, row * f.side + col)
    pts = [project(lens, mount, *zone_angles(f.side, mount.fov_deg, row + dr, col + dc), r)
           for dr, dc in ((-0.5, -0.5), (-0.5, 0.5), (0.5, 0.5), (0.5, -0.5))]
    return None if any(q is None for q in pts) else pts


_STOPS = ((200.0, (255, 77, 77)), (700.0, (255, 176, 32)), (1500.0, (74, 222, 128)), (3000.0, (90, 209, 255)))


def range_colour(mm: float) -> str:
    """Near is red, then amber (0.7 m), green (1.5 m) and blue (3 m and beyond)."""
    if mm <= _STOPS[0][0]:
        rgb = _STOPS[0][1]
    elif mm >= _STOPS[-1][0]:
        rgb = _STOPS[-1][1]
    else:
        (a, ca), (b, cb) = next((lo, hi) for lo, hi in zip(_STOPS, _STOPS[1:]) if lo[0] <= mm <= hi[0])
        t = (mm - a) / (b - a)
        rgb = tuple(round(x + (y - x) * t) for x, y in zip(ca, cb))
    return "#{:02x}{:02x}{:02x}".format(*rgb)


def range_label(mm: int) -> str:
    return f"{mm / 1000:.2f}" if mm < 1000 else f"{mm / 1000:.1f}"


# ---- on the map -----------------------------------------------------------------------------------------------------
STANDING, FLOOR, DROP, NOTHING = "standing", "floor", "drop", "nothing"


@dataclass(frozen=True)
class FanRay:
    """One column of the sensor on the map: from the sensor along `yaw` to (x, y), `dist_m` away along the floor."""
    yaw: float
    dist_m: float
    x: float
    y: float
    kind: str        # STANDING: the nearest return above the floor; DROP: one below it; FLOOR: the floor seen that far; NOTHING


@dataclass(frozen=True)
class Fan:
    x: float                   # the sensor, map frame
    y: float
    yaw: float                 # where it looks
    half_angle: float
    rays: tuple[FanRay, ...]   # left to right

    def nearest_standing_m(self) -> float | None:
        return min((r.dist_m for r in self.rays if r.kind == STANDING), default=None)


def zone_kind(mount: Mount, el: float, range_m: float) -> str | None:
    """What a vouched-for return is, from its height: above the floor (STANDING), at it (FLOOR) or below it (DROP). With
    no height for the sensor, a level or rising zone's return is STANDING (it cannot be the floor) and a falling zone's
    is not placed (None)."""
    if mount.height_m is None:
        return STANDING if el >= 0 else None
    dist, z = range_m * math.cos(el), mount.height_m + range_m * math.sin(el)
    tol = max(FLOOR_TOL_M, FLOOR_TOL_SHARE * dist)
    return STANDING if z > tol else DROP if z < -tol else FLOOR


def map_fan(f: TofFrame, x_m: float, y_m: float, yaw_rad: float, pan_rad: float, mount: Mount) -> Fan:
    """The frame on the map, one ray a column: from the robot's pose (map frame), the head's pan and the mount. A column
    ends at its nearest return that stands above the floor or lies below it; a column with neither ends where its
    farthest floor return is; a column with no placed return has no length."""
    head = yaw_rad + pan_rad
    ox = x_m + math.cos(yaw_rad) * mount.mast_x_m + math.cos(head) * mount.x_m - math.sin(head) * mount.y_m
    oy = y_m + math.sin(yaw_rad) * mount.mast_x_m + math.sin(head) * mount.x_m + math.cos(head) * mount.y_m
    rays = []
    for col in range(f.side):
        az, _ = zone_angles(f.side, mount.fov_deg, 0, col)
        seen: dict[str, list[float]] = {STANDING: [], FLOOR: [], DROP: []}
        for row in range(f.side):
            k = row * f.side + col
            if not f.ok(k):
                continue
            _, el = zone_angles(f.side, mount.fov_deg, row, col)
            r = f.range_mm[k] / 1000.0
            kind = zone_kind(mount, el, r)
            if kind is not None:
                seen[kind].append(r * math.cos(el))
        ends = [(d, kind) for kind in (STANDING, DROP) for d in seen[kind]]
        dist, kind = min(ends) if ends else (max(seen[FLOOR]), FLOOR) if seen[FLOOR] else (0.0, NOTHING)
        rays.append(FanRay(head + az, dist, ox + math.cos(head + az) * dist, oy + math.sin(head + az) * dist, kind))
    return Fan(ox, oy, head, math.radians(mount.fov_deg) / 2, tuple(rays))


# ---- one switch, one store ------------------------------------------------------------------------------------------
class TofState:
    """One switch and one store for every place the sensor is shown (the videos, the status line, the map)."""

    def __init__(self, geometry: Mapping | None = None, enabled: bool = True,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.geometry: Mapping = geometry or {}
        self.enabled = bool(enabled)
        self.store = TofStore(clock)
        self.camera_model: Callable[[], pb.CameraModel | None] = lambda: None    # the mapper's newest, when there is one
        self.mapper_ok = True    # the mapper's word on the sensor (sensorstate.usable); True until it says it is not there
        self._on_change: list[Callable[[bool], None]] = []
        self._on_frames: list[Callable[[], None]] = []

    def on_change(self, fn: Callable[[bool], None]) -> None:
        self._on_change.append(fn)

    def on_frames(self, fn: Callable[[], None]) -> None:
        self._on_frames.append(fn)

    def set_enabled(self, on: bool) -> None:
        on = bool(on)
        if on == self.enabled:
            return
        self.enabled = on
        for fn in list(self._on_change):
            fn(on)

    def add_events(self, msg: pb.RecordEvents) -> None:
        if self.store.add_events(msg):
            for fn in list(self._on_frames):
                fn()

    def reset(self) -> None:
        """Forget every frame, for when another robot answers: the sensor is to be heard again before it is shown.
        Whoever listens for frames is told, since what they show changes."""
        self.store = TofStore(self.store.clock)
        self.mapper_ok = True
        for fn in list(self._on_frames):
            fn()

    def mount(self) -> Mount:
        return mount_from(self.geometry, self.camera_model())

    def lens(self, aspect: float) -> Lens:
        return lens_from(self.camera_model(), self.geometry, aspect)

    def basis(self) -> str:
        """What the zones are placed with, in words: what the mount assumes and where the camera's model came from."""
        mount = self.mount()
        assumed = "; assumed: " + ", ".join(mount.assumed) if mount.assumed else ""
        return (f"placed from the robot's description{assumed}" if mount.described else
                f"the robot's description does not place the sensor{assumed}") + f". The camera: {self.lens(4 / 3).source}."

    def set_mapper_ok(self, ok: bool) -> None:
        """The mapper's word on the sensor (MapStatus.sensors, robo-control#205): False when it says the sensor is not
        configured, absent or failed. Whoever listens for frames is told when that changes, since what they show does."""
        ok = bool(ok)
        if ok == self.mapper_ok:
            return
        self.mapper_ok = ok
        for fn in list(self._on_frames):
            fn()

    def present(self) -> bool:
        """The robot has the sensor: a frame has been heard from it, and the mapper does not say it is not there and
        working. Its description's `tof_*` keys say where the sensor would be, not that it is installed."""
        return self.store.count > 0 and self.mapper_ok

    def applies_to(self, camera_name: str) -> bool:
        return self.enabled and self.mapper_ok and camera_name == str(self.geometry.get("tof_camera") or DEFAULT_CAMERA)

    def fan(self, x_m: float, y_m: float, yaw_rad: float, pan_rad: float) -> Fan | None:
        f = self.store.fresh() if self.enabled and self.mapper_ok else None
        return map_fan(f, x_m, y_m, yaw_rad, pan_rad, self.mount()) if f is not None else None


# ---- painting -------------------------------------------------------------------------------------------------------
INVALID_COLOUR = "#9aa3b5"
DROP_COLOUR = "#e879f9"       # a return from below the floor's level, on the map and the schematic


def paint_zones(p, box, f: TofFrame, mount: Mount, lens: Lens, compact: bool = False) -> None:
    """Draws the frame's zones over the picture that fills `box` (a QRectF): each where a point at its range falls,
    filled in its range's colour and labelled with the range in metres; a zone without a vouched-for range as a grey
    outline where its direction falls, crossed when the sensor gave a range it does not vouch for."""
    from PyQt6.QtCore import QPointF, Qt
    from PyQt6.QtGui import QFont, QPainter, QPen, QPolygonF

    from robo.console import theme

    def P(q: tuple[float, float]) -> QPointF:
        return QPointF(box.x() + q[0] * box.width(), box.y() + q[1] * box.height())

    p.save()
    p.setClipRect(box)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    font = QFont()
    font.setPixelSize(10 if compact else 11)
    font.setBold(True)
    p.setFont(font)
    fm = p.fontMetrics()
    for row in range(f.side):
        for col in range(f.side):
            quad = zone_quad(lens, mount, f, row, col)
            if quad is None:
                continue
            k = row * f.side + col
            poly = QPolygonF([P(q) for q in quad])
            if f.ok(k):
                colour = range_colour(f.range_mm[k])
                pen = QPen(theme.qc(colour, 220), 1.2)
                pen.setCosmetic(True)
                p.setPen(pen)
                p.setBrush(theme.qc(colour, 60))
                p.drawPolygon(poly)
                text = range_label(f.range_mm[k])
                rect = poly.boundingRect()
                if not compact and rect.width() >= fm.horizontalAdvance(text) + 4 and rect.height() >= fm.height():
                    p.setPen(theme.qc("#000000", 200))
                    p.drawText(rect.translated(1, 1), Qt.AlignmentFlag.AlignCenter, text)
                    p.setPen(theme.qc("#ffffff"))
                    p.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)
                continue
            pen = QPen(theme.qc(INVALID_COLOUR, 150), 1.0)
            pen.setStyle(Qt.PenStyle.DotLine)
            pen.setCosmetic(True)
            p.setPen(pen)
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawPolygon(poly)
            if f.range_mm[k] > 0 and f.status[k] != STATUS_NO_TARGET:      # a range the sensor does not vouch for
                c = poly.boundingRect().center()
                d = min(poly.boundingRect().width(), poly.boundingRect().height()) * 0.18
                pen.setStyle(Qt.PenStyle.SolidLine)
                p.setPen(pen)
                p.drawLine(QPointF(c.x() - d, c.y() - d), QPointF(c.x() + d, c.y() + d))
                p.drawLine(QPointF(c.x() - d, c.y() + d), QPointF(c.x() + d, c.y() - d))
    p.restore()
