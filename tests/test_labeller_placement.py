"""Box placement (robo/labeller/placement.py): an object at a known place comes back there, within the stated error,
for a range of pans, poses and ranges. The boxes are made by projecting a synthetic object through the pinhole
the other way round from the code under test (a point to a pixel, not a pixel to a ray)."""
import math

import numpy as np
import pytest

import robo_v1_pb2 as pb
from robo.labeller import placement as pl

W, H = 648, 486
# the rover's camera: 632 px at 648 x 486, lens 0.165 m above the floor, level
ROVER_CM = pb.CameraModel(name="mast", width=W, height=H, fx=632.0, fy=632.0, cx=W / 2, cy=H / 2, mount_x_m=0.08,
                          mount_height_m=0.165, mount_pitch_rad=0.0)
TILTED_CM = pb.CameraModel(name="mast", width=W, height=H, fx=632.0, fy=632.0, cx=W / 2, cy=H / 2, mount_x_m=0.08,
                           mount_height_m=0.165, mount_pitch_rad=math.radians(6.0))
CELL = 0.05


def project(cam: pl.Camera, pose: pb.Pose2D, pan: float, point: tuple[float, float, float]):
    """A world point (x, y, z above the floor) to a pixel, or None behind the camera plane."""
    cx, cy = pl.camera_position(pose, cam)
    psi = pose.yaw_rad + pan
    dx, dy, dz = point[0] - cx, point[1] - cy, point[2] - cam.height_m
    a = dx * math.cos(psi) + dy * math.sin(psi)              # ahead
    left = -dx * math.sin(psi) + dy * math.cos(psi)
    p = cam.pitch_rad
    zc = a * math.cos(p) - dz * math.sin(p)                  # along the optical axis
    down = -a * math.sin(p) - dz * math.cos(p)
    if zc <= 1e-6:
        return None
    return cam.cx + cam.fx * (-left) / zc, cam.cy + cam.fy * down / zc


def box_of(cam, pose, pan, centre, size, height):
    """The 0..1000 box of an upright block standing on the floor: footprint size x size centred on `centre`, turned
    by `yaw`... (axis aligned here), `height` tall."""
    cx, cy = centre
    pts = []
    for sx in (-size / 2, size / 2):
        for sy in (-size / 2, size / 2):
            for z in (0.0, height):
                px = project(cam, pose, pan, (cx + sx, cy + sy, z))
                if px is None:
                    return None
                pts.append(px)
    us, vs = [p[0] for p in pts], [p[1] for p in pts]
    if min(us) < 0 or max(us) > W or min(vs) < 0 or max(vs) > H:
        return None
    return (min(us) / W * 1000, min(vs) / H * 1000, max(us) / W * 1000, max(vs) / H * 1000)


def occupancy_with(centre, size, *, walls=False, extent=4.0):
    """A boolean grid, occupied inside the block's footprint (and optionally a wall at x = 3.5)."""
    n = int(2 * extent / CELL)
    cells = np.zeros((n, n), dtype=bool)
    c0 = -int(extent / CELL)
    xs = (np.arange(n) + c0 + 0.5) * CELL
    gx, gy = np.meshgrid(xs, xs)
    cells |= (abs(gx - centre[0]) <= size / 2) & (abs(gy - centre[1]) <= size / 2)
    if walls:
        cells |= gx > 3.5
    return pl.OccupancyView(cells, c0, c0, CELL)


def scenes():
    out = []
    for pose in (pb.Pose2D(x_m=0.0, y_m=0.0, yaw_rad=0.0), pb.Pose2D(x_m=1.0, y_m=-0.5, yaw_rad=1.1),
                 pb.Pose2D(x_m=-0.4, y_m=0.8, yaw_rad=-2.5)):
        for pan in (-0.6, -0.2, 0.0, 0.3, 0.7):
            for rng in (0.6, 1.0, 1.6, 2.2):
                for off in (-0.25, 0.0, 0.3):         # object left or right of the heading, by an angle
                    out.append((pose, pan, rng, off))
    return out


def world_centre(cam, pose, pan, rng, off):
    cx, cy = pl.camera_position(pose, cam)
    phi = pose.yaw_rad + pan + off
    return cx + rng * math.cos(phi), cy + rng * math.sin(phi)


@pytest.mark.parametrize("cm", [ROVER_CM, TILTED_CM], ids=["level", "tilted-6deg"])
def test_floor_distance_returns_the_object_within_its_stated_error(cm):
    cam = pl.camera_from_pb(cm)
    worst, checked = 0.0, 0
    for pose, pan, rng, off in scenes():
        centre = world_centre(cam, pose, pan, rng, off)
        box = box_of(cam, pose, pan, centre, 0.3, 0.3)
        if box is None:
            continue
        got = pl.place_box(pose, pan, cam, box)
        if got is None:
            continue
        assert got.source == pl.FLOOR
        err = math.dist((got.x_m, got.y_m), centre)
        # the footprint's depth is assumed (equal to its width): its half is the allowed share of the error
        assert err <= 0.10 + 0.5 * got.sigma_m + 0.05 * rng, (pose, pan, rng, off, err, got)
        assert got.sigma_m >= 0.05
        worst, checked = max(worst, err), checked + 1
    assert checked >= 40, "the scenes must be mostly in view"
    print(f"floor: {checked} placements, worst error {worst:.3f} m")
    assert worst < 0.12     # measured 0.08 m over 0.6 to 2.2 m, pans of +-0.7 rad, three poses; the stated error


def test_a_square_box_facing_the_camera_is_centred_to_a_few_centimetres():
    cam = pl.camera_from_pb(ROVER_CM)
    pose = pb.Pose2D(x_m=0.0, y_m=0.0, yaw_rad=0.0)
    for rng in (0.7, 1.2, 1.8):
        centre = (cam.mount_x_m + rng, 0.0)
        box = box_of(cam, pose, 0.0, centre, 0.3, 0.3)
        got = pl.place_box(pose, 0.0, cam, box)
        assert math.dist((got.x_m, got.y_m), centre) < 0.12
        assert got.width_m == pytest.approx(0.3, abs=0.04)
        assert got.height_m == pytest.approx(0.3, abs=0.06)
        assert abs(got.y_m) < 0.02, "a box straight ahead is straight ahead"


def test_the_horizon_row_and_the_pan_sign():
    cam = pl.camera_from_pb(TILTED_CM)
    assert cam.horizon_row == pytest.approx(H / 2 - 632 * math.tan(math.radians(6)))
    pose = pb.Pose2D(x_m=0, y_m=0, yaw_rad=0)
    # a box right of the image centre is to the right (clockwise, negative y) of the heading; panning left (+)
    # turns the view left, so the same pixel's bearing grows
    b0 = pl.bearing_of(pose, 0.0, cam, 500, 300)
    assert b0 < 0
    assert pl.bearing_of(pose, 0.5, cam, 500, 300) == pytest.approx(b0 + 0.5)
    assert pl.bearing_of(pb.Pose2D(yaw_rad=1.0), 0.0, cam, 500, 300) == pytest.approx(b0 + 1.0)


def test_the_map_snaps_the_distance_to_the_first_occupied_cell_near_it():
    cam = pl.camera_from_pb(ROVER_CM)
    pose = pb.Pose2D(x_m=0.0, y_m=0.0, yaw_rad=0.0)
    errs = []
    for pan in (-0.4, 0.0, 0.5):
        for rng in (0.8, 1.5, 2.0):
            centre = world_centre(cam, pose, pan, rng, 0.0)
            box = box_of(cam, pose, pan, centre, 0.3, 0.3)
            occ = occupancy_with(centre, 0.3)
            got = pl.place_box(pose, pan, cam, box, occ)
            assert got.source == pl.FLOOR_MAP
            assert got.sigma_m < pl.place_box(pose, pan, cam, box).sigma_m + 0.2
            errs.append(math.dist((got.x_m, got.y_m), centre))
    print(f"floor+map: worst error {max(errs):.3f} m")
    assert max(errs) < 0.08     # measured 0.045 m (a cell is 0.05 m)


def test_an_occupied_cell_far_from_the_floor_distance_is_not_taken():
    cam = pl.camera_from_pb(ROVER_CM)
    pose = pb.Pose2D(x_m=0.0, y_m=0.0, yaw_rad=0.0)
    centre = (cam.mount_x_m + 1.0, 0.0)
    box = box_of(cam, pose, 0.0, centre, 0.3, 0.3)
    wall_only = occupancy_with((9.0, 9.0), 0.1, walls=True)    # nothing near 1 m
    got = pl.place_box(pose, 0.0, cam, box, wall_only)
    assert got.source == pl.FLOOR


def test_an_object_that_does_not_reach_the_floor_goes_to_the_first_occupied_cell_on_the_ray():
    cam = pl.camera_from_pb(ROVER_CM)
    pose = pb.Pose2D(x_m=0.5, y_m=0.5, yaw_rad=0.4)
    pan = -0.3
    # a fire extinguisher on a wall 3 m away: its box is wholly above the horizon
    wall_pt = world_centre(cam, pose, pan, 3.0, 0.1)
    top = project(cam, pose, pan, (*wall_pt, 0.9))
    bot = project(cam, pose, pan, (*wall_pt, 0.45))
    u, v1, v2 = top[0], top[1], bot[1]
    assert v2 < cam.horizon_row
    box = ((u - 10) / W * 1000, v1 / H * 1000, (u + 10) / W * 1000, v2 / H * 1000)
    occ = occupancy_with(wall_pt, 0.1)
    got = pl.place_box(pose, pan, cam, box, occ)
    assert got.source == pl.MAP_RAY
    assert math.dist((got.x_m, got.y_m), wall_pt) < 0.15
    assert got.height_m == 0.0
    # without a map, or with an empty one, it is not placed anywhere
    assert pl.place_box(pose, pan, cam, box, None) is None
    assert pl.place_box(pose, pan, cam, box, occupancy_with((9, 9), 0.1)) is None


def test_a_bottom_edge_just_below_the_horizon_is_not_used_for_a_distance():
    cam = pl.camera_from_pb(ROVER_CM)
    pose = pb.Pose2D()
    v2 = cam.horizon_row + 0.5 * pl.FLOOR_MARGIN * H          # inside the margin: one pixel would move it by metres
    box = (400.0, 300.0, 600.0, v2 / H * 1000)
    assert pl.place_box(pose, 0.0, cam, box, None) is None
    far = pl.place_box(pose, 0.0, cam, (400.0, 300.0, 600.0, (cam.horizon_row + 1.5 * pl.FLOOR_MARGIN * H) / H * 1000))
    assert far is not None and far.source == pl.FLOOR


def test_the_stated_uncertainty_grows_with_range_and_says_where_it_came_from():
    cam = pl.camera_from_pb(ROVER_CM)
    pose = pb.Pose2D()
    sig = []
    for rng in (0.6, 1.2, 2.4):
        centre = (cam.mount_x_m + rng, 0.0)
        got = pl.place_box(pose, 0.0, cam, box_of(cam, pose, 0.0, centre, 0.3, 0.3))
        sig.append(got.sigma_m)
    assert sig[0] < sig[1] < sig[2]
    assert sig[0] == pytest.approx(0.1, abs=0.08) and sig[2] > 0.3


def test_intrinsics_follow_the_size_of_the_image_that_was_labelled():
    half = pl.camera_from_pb(ROVER_CM, W // 2, H // 2)
    assert (half.fx, half.cx, half.fy, half.cy) == (316.0, 162.0, 316.0, 121.5)
    pose = pb.Pose2D()
    full = pl.camera_from_pb(ROVER_CM)
    centre = (full.mount_x_m + 1.0, 0.1)
    box = box_of(full, pose, 0.0, centre, 0.3, 0.3)            # boxes are fractions: the same on any size
    a, b = pl.place_box(pose, 0.0, full, box), pl.place_box(pose, 0.0, half, box)
    assert (a.x_m, a.y_m) == pytest.approx((b.x_m, b.y_m), abs=1e-6)


def test_camera_validity_and_view():
    assert pl.camera_valid(ROVER_CM)
    assert not pl.camera_valid(pb.CameraModel())
    cam = pl.camera_from_pb(ROVER_CM)
    pose = pb.Pose2D(x_m=0, y_m=0, yaw_rad=0)
    assert pl.in_view(pose, 0.0, cam, 1.0, 0.0)
    assert not pl.in_view(pose, 0.0, cam, -1.0, 0.0), "behind"
    assert not pl.in_view(pose, 0.0, cam, 1.0, 1.0), "45 degrees left, the field is about 54 degrees wide"
    assert pl.in_view(pose, 0.7, cam, 1.0, 1.0), "panned left, it is in view"
    assert not pl.in_view(pose, 0.0, cam, 9.0, 0.0), "too far to have been seen"
