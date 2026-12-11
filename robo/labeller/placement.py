"""Where on the map a labelled box is: pure functions, no I/O (docs/labeller.md).

Frames and signs, as the rest of the map code has them: the map frame has x ahead and y to the left at yaw 0;
yaw and pan are counter-clockwise positive; a pixel (u, v) has u to the right and v down; the camera's pitch is
below the horizontal, positive down (`Keyframe.camera.mount_pitch_rad`, with the head at pan 0).

**Camera.** The keyframe's camera is a pinhole (fx, fy, cx, cy; lens distortion is not corrected: the rover's
camera is read as a pinhole, `docs/slam.md`) scaled to the size of the JPEG actually fetched. Its optical centre
is `mount_x_m` ahead of the robot's origin and `mount_height_m` above the floor, and it looks along
`yaw + pan`, so the head's pan axis is taken to pass through the optical centre (a real head offsets it by a few
centimetres; that is inside the stated error).

**Ray of a pixel.** With xn = (u - cx) / fx, yn = (v - cy) / fy and the pitch p, in a frame that is level and
turns with the camera:

    forward = cos p - yn sin p        right = xn        down = yn cos p + sin p

(`down` > 0 is a ray that reaches the floor). The ray's bearing in the map frame, counter-clockwise, is

    phi = yaw + pan - atan2(right, forward)

and the horizon (rays with down = 0) is the row v_h = cy - fy tan p.

**Distance from the floor.** A box that stands on the floor has its bottom edge on the floor. The ray of
(u_centre, v_bottom) meets the floor at the scale s = camera_height / down, so the point's horizontal range from
the camera is

    r = s * hypot(forward, right)

and the floor point is `camera + r (cos phi, sin phi)`. Used only when the bottom edge is at least
`FLOOR_MARGIN` of the image height below the horizon (a row at the horizon gives infinity, and a row near it a
range that one pixel moves by metres) and r <= `MAX_RANGE_M`. One pixel of row moves r by about
`r^2 / (fy h)` (0.01 m per pixel at 1 m, 0.04 m at 2 m, with h = 0.165 m, fy = 632 px), so

    sigma_r = r^2 / (fy h) * sigma_px,    sigma_px = hypot(edge error, fy * tilt error)

with an edge error of 1.2 % of the image height (about 6 px) and a tilt error of 1 degree (about 11 px): the
camera's height and tilt are a ruler's measurement, not a calibration. The bearing's error is
`BEARING_SIGMA_RAD` (0.01 rad: the benchmark's boxes sit within 0.1 to 0.3 degrees of the reference at the
median and about 1 degree at the 90th percentile).

**Checking against the map.** When occupancy tiles are at hand, the first occupied cell along the bearing within
`max(2.5 sigma_r, 0.10 m)` either side of r replaces r (the front face of what the sonar and the camera
mapped: source `floor+map`, sigma `MAP_SIGMA_M`); with none in that window the floor distance stands (source
`floor`), unless a wall (a run of at least 1.5 occupied cells along the bearing) lies more than `WALL_CLAMP_MARGIN_M`
nearer: the camera saw the object, so the range is shortened to the wall's front face (source `floor+wall`, sigma
`WALL_SIGMA_M`). Without this a range that is too long put objects beyond the walls (docs/labeller.md, "Placement").

**Objects that do not reach the floor** (the bottom edge above the horizon or too near it: a light, a wall
mount, a shelf's top) are placed at the first occupied cell along the bearing of the box's centre, from
`MIN_RAY_M` to `MAX_RANGE_M` (source `map-ray`, sigma `RAY_SIGMA_M` plus 5 % of the range); with no map, or no
occupied cell on the ray, they are not placed (`place_box` returns None) rather than put anywhere.

**Footprint.** The range found is the object's front face. Its width is the box's angular width at that range,
`r * |atan2(right1, forward1) - atan2(right2, forward2)|` over the box's two columns, its depth is assumed to be
its width but at most `DEPTH_MAX_M`, and the position reported is the footprint's centre, half the depth behind
the front face along the bearing; the footprint's x axis (`yaw`) points along the bearing. The height of a box
placed from the floor is the height of its top edge above the floor at the front face; otherwise 0 (unknown).

`Placement.sigma_m` is the one-sigma error of the position along and across the bearing taken together:
`hypot(sigma_range, r sigma_bearing, depth / 4)`; `source` says which of the three it came from.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

import robo_v1_pb2 as pb

FLOOR_MARGIN = 0.05           # of the image height: the bottom edge must be this far below the horizon
MAX_RANGE_M = 6.0
MIN_RAY_M = 0.15              # a map ray starts this far from the lens (not on the robot's own body)
EDGE_SIGMA = 0.012            # of the image height: how far the model's box edge may be off
TILT_SIGMA_RAD = math.radians(1.0)
BEARING_SIGMA_RAD = 0.01
MAP_SIGMA_M = 0.06
RAY_SIGMA_M = 0.20
DEPTH_MAX_M = 0.6
WIDTH_MIN_M = 0.03
OCCUPIED_LOGODDS = 0.8        # a cell is occupied from this log-odds (the layer's raw values times its scale)

WALL_CLAMP_MARGIN_M = 0.10    # a wall this much nearer than the floor range clamps the range to the wall
WALL_SIGMA_M = 0.12

FLOOR, FLOOR_MAP, MAP_RAY, FLOOR_WALL = "floor", "floor+map", "map-ray", "floor+wall"


@dataclass(frozen=True)
class Camera:
    """The keyframe's camera at the size of the image that was labelled."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    mount_x_m: float
    height_m: float
    pitch_rad: float

    @property
    def horizon_row(self) -> float:
        return self.cy - self.fy * math.tan(self.pitch_rad)


def camera_from_pb(cm: pb.CameraModel, image_w: int | None = None, image_h: int | None = None) -> Camera:
    """The Keyframe's CameraModel as a Camera for an image of image_w x image_h (default: the model's own size);
    intrinsics are scaled by the ratio when the JPEG is not the size the model was made for."""
    w = image_w or cm.width
    h = image_h or cm.height
    sx = w / cm.width if cm.width else 1.0
    sy = h / cm.height if cm.height else 1.0
    return Camera(width=w, height=h, fx=cm.fx * sx, fy=cm.fy * sy, cx=cm.cx * sx, cy=cm.cy * sy,
                  mount_x_m=cm.mount_x_m, height_m=cm.mount_height_m, pitch_rad=cm.mount_pitch_rad)


def camera_valid(cm: pb.CameraModel) -> bool:
    """What placement needs of a keyframe's camera: positive focal lengths, a size, a height above the floor."""
    vals = (cm.fx, cm.fy, cm.cx, cm.cy, cm.mount_height_m, cm.mount_pitch_rad, cm.mount_x_m)
    return (all(math.isfinite(v) for v in vals) and cm.fx > 0 and cm.fy > 0 and cm.width > 0 and cm.height > 0
            and cm.mount_height_m > 0)


def ray(cam: Camera, u: float, v: float) -> tuple[float, float, float]:
    """(forward, right, down) of the ray through pixel (u, v), in the level frame that turns with the camera."""
    xn = (u - cam.cx) / cam.fx
    yn = (v - cam.cy) / cam.fy
    sp, cp = math.sin(cam.pitch_rad), math.cos(cam.pitch_rad)
    return cp - yn * sp, xn, yn * cp + sp


def box_pixels(box: tuple[float, float, float, float], cam: Camera) -> tuple[float, float, float, float]:
    """A box in 0..1000 of the width and height as (u1, v1, u2, v2) pixels."""
    x1, y1, x2, y2 = box
    return x1 / 1000.0 * cam.width, y1 / 1000.0 * cam.height, x2 / 1000.0 * cam.width, y2 / 1000.0 * cam.height


class OccupancyView:
    """The occupancy layer as a boolean grid: `occupied(x, y)` for a map position in metres.

    `cells`: rows = y, columns = x, True = occupied; `cx0`, `cy0` the cell index of cells[0, 0]. A position outside
    the grid is not occupied (and not known)."""

    def __init__(self, cells: np.ndarray, cx0: int, cy0: int, cell_m: float) -> None:
        self.cells, self.cx0, self.cy0, self.cell_m = cells, cx0, cy0, cell_m

    @classmethod
    def from_mirror(cls, mirror, threshold: float = OCCUPIED_LOGODDS) -> "OccupancyView | None":
        got = mirror.physical("occupancy")
        if got is None:
            return None
        arr, cx0, cy0 = got
        return cls(arr >= threshold, cx0, cy0, mirror.cell_m)

    def occupied(self, x: float, y: float) -> bool:
        cx = math.floor(x / self.cell_m) - self.cx0
        cy = math.floor(y / self.cell_m) - self.cy0
        if 0 <= cy < self.cells.shape[0] and 0 <= cx < self.cells.shape[1]:
            return bool(self.cells[cy, cx])
        return False

    def first_hit(self, x0: float, y0: float, phi: float, r_from: float, r_to: float) -> float | None:
        """The range of the first occupied cell along the ray from (x0, y0) at bearing phi, between r_from and r_to."""
        step = self.cell_m / 2.0
        c, s = math.cos(phi), math.sin(phi)
        n = int(max(0.0, r_to - r_from) / step) + 1
        for i in range(n + 1):
            r = r_from + i * step
            if r > r_to:
                break
            if self.occupied(x0 + r * c, y0 + r * s):
                return r
        return None

    def first_run(self, x0: float, y0: float, phi: float, r_from: float, r_to: float, min_cells: float = 1.5) -> float | None:
        """The range where the ray first meets a *run* of occupied cells at least `min_cells` cells thick (a wall or a
        large object, not a stray cell of noise) between r_from and r_to, or None."""
        step = self.cell_m / 2.0
        need = max(1, int(round(min_cells * 2)))
        c, s = math.cos(phi), math.sin(phi)
        run, start = 0, 0.0
        n = int(max(0.0, r_to - r_from) / step) + 1
        for i in range(n + 1):
            r = r_from + i * step
            if r > r_to:
                break
            if self.occupied(x0 + r * c, y0 + r * s):
                if run == 0:
                    start = r
                run += 1
                if run >= need:
                    return start
            else:
                run = 0
        return None


@dataclass(frozen=True)
class Placement:
    x_m: float                # the footprint's centre, map frame
    y_m: float
    range_m: float            # from the camera to the front face
    bearing_rad: float        # map frame, counter-clockwise
    sigma_m: float            # one-sigma error of the position (module docstring)
    source: str               # FLOOR, FLOOR_MAP or MAP_RAY
    width_m: float            # across the bearing
    depth_m: float            # along it (assumed)
    height_m: float           # 0 = not known
    sigma_range_m: float = 0.0    # one-sigma error of the range alone (the weak part; the bearing is good to a degree)
    cam_x_m: float = 0.0          # the camera's map position the bearing starts from
    cam_y_m: float = 0.0


def camera_position(pose: pb.Pose2D, cam: Camera) -> tuple[float, float]:
    return (pose.x_m + cam.mount_x_m * math.cos(pose.yaw_rad), pose.y_m + cam.mount_x_m * math.sin(pose.yaw_rad))


def _angle(cam: Camera, u: float, v: float) -> float:
    """The ray's angle to the right of the camera's heading, in the level frame."""
    fwd, right, _ = ray(cam, u, v)
    return math.atan2(right, fwd)


def bearing_of(pose: pb.Pose2D, pan_rad: float, cam: Camera, u: float, v: float) -> float:
    """The map-frame bearing of pixel (u, v)."""
    fwd, right, _ = ray(cam, u, v)
    return pose.yaw_rad + pan_rad - math.atan2(right, fwd)


def sigma_range_floor(cam: Camera, r: float) -> float:
    sigma_px = math.hypot(EDGE_SIGMA * cam.height, cam.fy * TILT_SIGMA_RAD)
    return r * r / (cam.fy * cam.height_m) * sigma_px


def place_box(pose: pb.Pose2D, pan_rad: float, cam: Camera, box: tuple[float, float, float, float],
              occ: OccupancyView | None = None) -> Placement | None:
    """Place a box (x1, y1, x2, y2 in 0..1000 of the image) on the map, or None when it cannot be (module
    docstring)."""
    u1, v1, u2, v2 = box_pixels(box, cam)
    uc = 0.5 * (u1 + u2)
    cam_x, cam_y = camera_position(pose, cam)
    below = v2 - cam.horizon_row
    fwd, right, down = ray(cam, uc, v2)
    r = None
    if below >= FLOOR_MARGIN * cam.height and down > 1e-6:
        s = cam.height_m / down
        r_floor = s * math.hypot(fwd, right)
        if r_floor <= MAX_RANGE_M:
            r = r_floor
    if r is not None:
        phi = pose.yaw_rad + pan_rad - math.atan2(right, fwd)
        sig_r = sigma_range_floor(cam, r)
        source = FLOOR
        if occ is not None:
            w = max(2.5 * sig_r, 0.10)
            hit = occ.first_hit(cam_x, cam_y, phi, max(0.05, r - w), r + w)
            if hit is not None:
                r, sig_r, source = hit, MAP_SIGMA_M, FLOOR_MAP
            else:
                # The camera saw the object, so nothing solid stands between it and the object: a wall the floor range
                # runs through is where the object is (or the range is too long). Put it at the wall's front face.
                wall = occ.first_run(cam_x, cam_y, phi, MIN_RAY_M, r - WALL_CLAMP_MARGIN_M)
                if wall is not None:
                    r, sig_r, source = wall, WALL_SIGMA_M, FLOOR_WALL
        r_front = r
        # width at row v2 (the same row the range came from)
        width = max(WIDTH_MIN_M, r_front * abs(_angle(cam, u2, v2) - _angle(cam, u1, v2)))
        # height of the top edge above the floor at the front face
        ft, rt, dt = ray(cam, uc, v1)
        height = max(0.0, cam.height_m - dt / math.hypot(ft, rt) * r_front)
    else:
        if occ is None:
            return None
        vm = 0.5 * (v1 + v2)
        fwd, right, _ = ray(cam, uc, vm)
        phi = pose.yaw_rad + pan_rad - math.atan2(right, fwd)
        hit = occ.first_hit(cam_x, cam_y, phi, MIN_RAY_M, MAX_RANGE_M)
        if hit is None:
            return None
        r_front = hit
        sig_r = RAY_SIGMA_M + 0.05 * hit
        source = MAP_RAY
        width = max(WIDTH_MIN_M, r_front * abs(_angle(cam, u2, vm) - _angle(cam, u1, vm)))
        height = 0.0
    depth = min(width, DEPTH_MAX_M)
    # Against a wall the wall is the object's back, not its front: the footprint ends at the wall's face.
    if source == FLOOR_WALL:
        r_front = max(MIN_RAY_M, r_front - depth)
    r_centre = r_front + depth / 2.0
    sigma = math.hypot(sig_r, r_front * BEARING_SIGMA_RAD, depth / 4.0)
    return Placement(x_m=cam_x + r_centre * math.cos(phi), y_m=cam_y + r_centre * math.sin(phi), range_m=r_front,
                     bearing_rad=phi, sigma_m=sigma, source=source, width_m=width, depth_m=depth, height_m=height,
                     sigma_range_m=sig_r, cam_x_m=cam_x, cam_y_m=cam_y)


def in_view(pose: pb.Pose2D, pan_rad: float, cam: Camera, x: float, y: float, *, margin: float = 0.1,
            max_range_m: float = MAX_RANGE_M, min_range_m: float = 0.2) -> bool:
    """Whether a map position is inside the camera's horizontal field of view (shrunk by `margin` of its width on
    each side) and between min_range_m and max_range_m of the lens. Used to decide which objects a keyframe
    should have shown."""
    cam_x, cam_y = camera_position(pose, cam)
    dx, dy = x - cam_x, y - cam_y
    r = math.hypot(dx, dy)
    if not (min_range_m <= r <= max_range_m):
        return False
    psi = pose.yaw_rad + pan_rad
    ahead = dx * math.cos(psi) + dy * math.sin(psi)
    left = -dx * math.sin(psi) + dy * math.cos(psi)
    if ahead <= 0:
        return False
    half = math.atan((0.5 - margin) * cam.width / cam.fx)    # the field's half angle, less the margin
    return abs(math.atan2(left, ahead)) <= half


LOS_CLEARANCE_M = 0.35      # an occupied cell this much nearer than an object hides it from the keyframe


def visible_fn(pose: pb.Pose2D, pan_rad: float, cam: Camera, occ: "OccupancyView | None", truncated: bool):
    """The `visible(track)` test Store.add_keyframe takes: the keyframe should have shown this object (in the field of
    view, nothing occupied in front of it) and the model's list was complete (`truncated`: it was not)."""
    def visible(t) -> bool:
        if truncated or not in_view(pose, pan_rad, cam, t.x_m, t.y_m):
            return False
        if occ is None:
            return True
        cx, cy = camera_position(pose, cam)
        r = math.hypot(t.x_m - cx, t.y_m - cy)
        phi = math.atan2(t.y_m - cy, t.x_m - cx)
        return occ.first_hit(cx, cy, phi, MIN_RAY_M, r - LOS_CLEARANCE_M - t.depth_m / 2) is None
    return visible
