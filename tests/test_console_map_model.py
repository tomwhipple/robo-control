"""The Map tab's state (robo/console/mapmodel.py): tiles by revision, stations, objects, the pose's derived shapes."""
from __future__ import annotations

import math

import numpy as np
import pytest

import robo_v1_pb2 as pb
from robo import slam
from robo.console.mapmodel import MapModel, footprint_corners, project
from robo.testing.slam_fake import MAP_ID, FakeSlam
from tests.test_schematic import description, state

OCC = slam.layer_spec("occupancy")
T0 = 1_700_000_000_000_000_000


def cells(v: int) -> np.ndarray:
    return np.full((64, 64), v, dtype=np.int8)


def tiles_msg(revision, base, tiles, *, full=False, map_id="m", layer="occupancy", **kw):
    """tiles: (tx, ty, value) of the layer."""
    spec = slam.layer_spec(layer)
    return slam.tile_messages(map_id, revision, base, [(tx, ty, layer, np.full((64, 64), v, dtype=np.uint8 if layer != "occupancy" else np.int8))
                                                       for tx, ty, v in tiles], [spec], full=full, **kw)


class close:
    """Equal to nested tuples of floats within float32's precision."""

    def __init__(self, want):
        self.want = want

    def __eq__(self, got):
        return np.allclose(np.asarray(got, dtype=float), np.asarray(self.want, dtype=float), atol=1e-5)

    __hash__ = None


def noise(seed: int) -> np.ndarray:
    return np.random.default_rng(seed).integers(-100, 100, (64, 64)).astype(np.int8)


def value(model: MapModel, tx: int, ty: int, layer: str = "occupancy") -> int | None:
    held = model.tiles.get((layer, tx, ty))
    return None if held is None else int(held[1][0, 0])


@pytest.fixture(scope="module")
def run():
    return FakeSlam().messages(30.0, T0)


def test_the_fake_run_gives_the_same_grid_as_the_reference_mirror(run):
    model, mirror = MapModel(), slam.MapMirror()
    for key, msg, _ in run:
        if isinstance(msg, pb.MapTiles):
            model.apply_tiles(msg)
            mirror.apply(msg)
    assert model.map_id == MAP_ID and model.revision == mirror.revision > 1
    for layer in ("occupancy", "surface_gain", "stuck", "seen"):
        assert {k: v[1].tolist() for k, v in model.tiles.items() if k[0] == layer} == \
               {k: v.tolist() for k, v in mirror.tiles.items() if k[0] == layer}
    assert not model.needs_full


def test_a_tile_of_an_older_revision_does_not_overwrite_a_newer_one():
    m = MapModel()
    m.apply_tiles(tiles_msg(1, 0, [(0, 0, 5), (1, 0, 5)], full=True)[0])
    assert m.apply_tiles(tiles_msg(3, 2, [(0, 0, 30)])[0]) == {(0, 0)}
    # revision 2 arrives late: its tile (0, 0) is older than what is held, its tile (1, 0) is news
    dirty = m.apply_tiles(tiles_msg(2, 1, [(0, 0, 20), (1, 0, 21)])[0])
    assert dirty == {(1, 0)}
    assert value(m, 0, 0) == 30 and value(m, 1, 0) == 21
    assert m.revision == 3


def test_a_message_that_repeats_changes_nothing():
    m = MapModel()
    msg = tiles_msg(1, 0, [(0, 0, 5)], full=True)[0]
    m.apply_tiles(msg)
    assert m.apply_tiles(msg) == set()


def test_deltas_in_any_order_end_on_the_same_map():
    seq = [tiles_msg(1, 0, [(0, 0, 1), (1, 0, 1)], full=True)[0], tiles_msg(2, 1, [(0, 0, 2)])[0],
           tiles_msg(3, 2, [(1, 0, 3), (0, 1, 3)])[0], tiles_msg(4, 3, [(0, 0, 4)])[0]]
    results = []
    for order in ([0, 1, 2, 3], [3, 2, 1, 0], [2, 0, 3, 1], [1, 3, 0, 2]):
        m = MapModel()
        for i in order:
            m.apply_tiles(seq[i])
        results.append({k: v[1][0, 0] for k, v in m.tiles.items()})
    # a full map that arrives after newer deltas drops nothing of theirs
    assert all(r == results[0] for r in results[1:]), results
    assert results[0] == {("occupancy", 0, 0): 4, ("occupancy", 1, 0): 3, ("occupancy", 0, 1): 3}


def test_a_full_map_replaces_what_older_tiles_it_does_not_carry():
    m = MapModel()
    m.apply_tiles(tiles_msg(1, 0, [(0, 0, 5), (1, 0, 5), (2, 0, 5)], full=True)[0])
    dirty = m.apply_tiles(tiles_msg(5, 0, [(0, 0, 9)], full=True)[0])
    assert dirty == {(0, 0), (1, 0), (2, 0)}
    assert set(m.tile_keys()) == {(0, 0)} and value(m, 0, 0) == 9


def test_a_full_answer_for_some_layers_leaves_the_others_alone():
    """A MapRequest may ask for some layers; its full answer replaces those layers and drops no other layer's tiles."""
    m = MapModel()
    occ = tiles_msg(1, 0, [(0, 0, 5), (1, 0, 5)], full=True)[0]
    stuck = tiles_msg(1, 0, [(1, 0, 1)], full=True, layer="stuck")[0]
    whole = pb.MapTiles()
    whole.CopyFrom(occ)
    whole.layers.extend(stuck.layers)
    whole.tiles.extend(stuck.tiles)
    m.apply_tiles(whole)
    dirty = m.apply_tiles(tiles_msg(4, 0, [(0, 0, 9)], full=True)[0])     # the answer to a query for occupancy only
    assert value(m, 0, 0) == 9 and value(m, 1, 0) is None                 # occupancy replaced, its tile (1, 0) gone
    assert value(m, 1, 0, "stuck") == 1 and dirty == {(0, 0), (1, 0)}     # stuck kept as it was
    assert not m.needs_full


def test_a_full_map_in_parts_drops_nothing_until_every_part_is_in():
    m = MapModel()
    m.apply_tiles(tiles_msg(1, 0, [(0, 0, 5), (1, 0, 5), (2, 0, 5)], full=True)[0])
    new = [noise(i) for i in range(3)]
    parts = slam.tile_messages("m", 4, 0, [(x, 0, "occupancy", new[x]) for x in range(3)], [OCC], full=True,
                               max_bytes=6000)
    assert len(parts) == 3
    for p in parts[:-1]:
        m.apply_tiles(p)
    assert len(m.tile_keys()) == 3 and value(m, 2, 0) == 5       # nothing has been dropped yet; the tiles of
    m.apply_tiles(parts[-1])                                     # a part that is in are already new
    assert all(np.array_equal(m.tiles[("occupancy", x, 0)][1], new[x]) for x in range(3))


def test_an_older_full_map_after_a_newer_delta_removes_nothing_newer():
    m = MapModel()
    m.apply_tiles(tiles_msg(1, 0, [(0, 0, 1)], full=True)[0])
    m.apply_tiles(tiles_msg(3, 1, [(5, 5, 7)])[0])
    m.apply_tiles(tiles_msg(2, 0, [(0, 0, 2)], full=True)[0])
    assert value(m, 5, 5) == 7 and value(m, 0, 0) == 2


def test_a_gap_in_the_revisions_asks_for_the_whole_map_and_a_full_one_settles_it():
    m = MapModel()
    m.apply_tiles(tiles_msg(1, 0, [(0, 0, 1)], full=True)[0])
    m.apply_tiles(tiles_msg(2, 1, [(0, 0, 2)])[0])
    assert not m.needs_full
    m.apply_tiles(tiles_msg(5, 4, [(0, 0, 5)])[0])       # 3 and 4 never came
    assert m.needs_full
    m.apply_tiles(tiles_msg(5, 0, [(0, 0, 5)], full=True)[0])
    assert not m.needs_full


def test_the_parts_of_one_revision_are_not_a_gap():
    m = MapModel()
    m.apply_tiles(tiles_msg(1, 0, [(0, 0, 1)], full=True)[0])
    parts = slam.tile_messages("m", 2, 1, [(x, 1, "occupancy", noise(x)) for x in range(3)], [OCC], max_bytes=6000)
    assert len(parts) == 3
    for p in parts:
        m.apply_tiles(p)
    assert not m.needs_full and m.revision == 2


def test_a_first_delta_is_a_gap():
    m = MapModel()
    m.apply_tiles(tiles_msg(7, 6, [(0, 0, 1)])[0])
    assert m.needs_full and value(m, 0, 0) == 1      # it is drawn all the same


def test_a_new_map_id_drops_the_old_map():
    m = MapModel()
    m.apply_tiles(tiles_msg(1, 0, [(0, 0, 1)], full=True)[0])
    m.apply_stations(slam.station_messages("m", 1, [pb.Station(id=1)], [])[0])
    assert m.apply_tiles(tiles_msg(1, 0, [(2, 2, 1)], full=True, map_id="other")[0]) is None
    assert set(m.tile_keys()) == {(2, 2)} and not m.stations and m.map_id == "other"


def _stations(rev, pts, edges=()):
    return slam.station_messages("m", rev, [pb.Station(id=i, pose=pb.Pose2D(x_m=x, y_m=y)) for i, (x, y) in pts],
                                 list(edges))[0]


def test_a_correction_moves_the_stations_and_an_older_snapshot_does_not_undo_it():
    m = MapModel()
    pts = [(1, (0.0, 0.0)), (2, (1.0, 0.0)), (3, (1.0, 1.0)), (4, (0.1, 0.1))]
    assert m.apply_stations(_stations(3, pts))
    assert not m.apply_stations(_stations(3, pts))                    # the 30 s repeat changes nothing
    assert m.path() == close([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.1, 0.1)])
    moved = [(1, (0.0, 0.0)), (2, (0.95, -0.05)), (3, (0.9, 0.9)), (4, (0.0, 0.0))]
    assert m.apply_stations(_stations(4, moved))
    assert m.path()[1:3] == close([(0.95, -0.05), (0.9, 0.9)])
    assert not m.apply_stations(_stations(3, pts))                    # a late older one
    assert m.path()[1] == close((0.95, -0.05))


def test_match_edges_are_the_loop_closures():
    m = MapModel()
    edges = [pb.StationEdge(from_id=1, to_id=2, kind="odometry"), pb.StationEdge(from_id=2, to_id=1, kind="match")]
    m.apply_stations(_stations(1, [(1, (0.0, 0.0)), (2, (1.0, 1.0))], edges))
    assert m.match_edges() == close([((1.0, 1.0), (0.0, 0.0))])


def test_an_object_says_what_it_is_and_which_keyframes_saw_it(run):
    m = MapModel()
    for _, msg, _ in run:
        if isinstance(msg, pb.MapObjects):
            m.apply_objects(msg)
        elif isinstance(msg, pb.Keyframe):
            m.apply_keyframe(msg)
    crate = next(o for o in m.objects.values() if o.label == "crate")
    assert m.object_at(crate.x_m, crate.y_m, 0.0) is crate
    assert m.object_at(crate.x_m + 0.5, crate.y_m, 0.0) is None
    assert m.object_at(crate.x_m + 0.25, crate.y_m, 0.1) is crate            # the slack makes it easy to hit
    text = m.describe_object(crate)
    assert "crate" in text and "93%" in text
    kid = crate.keyframe_ids[0]
    assert f"keyframe {kid}" in text and "http://rover.local:8081/keyframes/" in text


def test_a_keyframe_not_received_is_said():
    m = MapModel()
    m.apply_objects(slam.object_messages("m", 1, [pb.MapObject(id=1, label="cup", confidence=0.5, keyframe_ids=[9])])[0])
    assert "keyframe 9 (not received)" in m.describe_object(m.objects[1])


def _pose(**kw) -> pb.PoseEstimate:
    return pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(x_m=1.0, y_m=2.0, yaw_rad=0.5), **kw)


def test_the_uncertainty_ellipse_from_the_covariance():
    m = MapModel()
    m.apply_pose(_pose(covariance=[0.04, 0, 0, 0, 0.01, 0, 0, 0, 0.1]))
    a, b, ang = m.uncertainty()
    assert (round(a, 3), round(b, 3), round(ang, 3)) == (0.2, 0.1, 0.0)
    m.apply_pose(_pose(covariance=[0.01, 0, 0, 0, 0.04, 0, 0, 0, 0.1]))
    a, b, ang = m.uncertainty()
    assert round(a, 3) == 0.2 and round(abs(ang), 3) == round(math.pi / 2, 3)
    m.apply_pose(_pose(covariance=[0.025, 0.015, 0, 0.015, 0.025, 0, 0, 0, 0.1]))   # correlated: along the diagonal
    a, b, ang = m.uncertainty()
    assert (round(a, 3), round(b, 3), round(ang, 3)) == (0.2, 0.1, round(math.pi / 4, 3))
    m.apply_pose(_pose())
    assert m.uncertainty() is None


def test_flags_in_the_order_they_matter():
    m = MapModel()
    m.apply_pose(_pose(flags=["VISION_LOST", "SLIP", "ROCKY", "STUCK"]))
    assert m.flags() == ["STUCK", "SLIP", "VISION_LOST", "ROCKY"]


def test_tilted_flag_sits_after_stuck():
    m = MapModel()
    m.apply_pose(_pose(flags=["SLIP", "TILTED", "STUCK"]))
    assert m.flags() == ["STUCK", "TILTED", "SLIP"]


def test_a_pose_on_another_map_starts_it():
    m = MapModel()
    m.apply_tiles(tiles_msg(1, 0, [(0, 0, 1)], full=True)[0])
    assert m.apply_pose(pb.PoseEstimate(map_id="second")) is True
    assert not m.tiles and m.map_id == "second"


def test_the_lab_pose_is_drawn_only_once_the_frames_are_related():
    m = MapModel()
    m.apply_pose(_pose())
    m.apply_lab_pose(pb.LabPose(x_m=10.0, y_m=-4.0, yaw_deg=90.0))
    assert m.lab_in_map() is None
    assert m.align_lab()
    x, y, yaw = m.lab_in_map()
    assert (round(x, 6), round(y, 6), round(yaw, 6)) == (1.0, 2.0, 0.5)
    m.apply_lab_pose(pb.LabPose(x_m=10.0, y_m=-3.0, yaw_deg=90.0))      # one metre further along the lab's y axis
    x2, y2, _ = m.lab_in_map()
    assert math.dist((x, y), (x2, y2)) == pytest.approx(1.0)


def test_the_sonar_cone_follows_the_pan_and_the_reading():
    m = MapModel()
    m.apply_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(x_m=1.0, y_m=1.0, yaw_rad=0.0)))
    d = description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08)
    cone = m.sonar_cone(d.geometry, state(30, 120), True, True)
    assert cone.yaw == pytest.approx(math.radians(30)) and cone.hit_m == pytest.approx(1.2)
    assert cone.half_angle == pytest.approx(math.radians(7.5)) and cone.reach_m == pytest.approx(4.0)
    assert cone.x == pytest.approx(1.0 + 0.08 + 0.02 * math.cos(cone.yaw))
    assert m.sonar_cone(d.geometry, state(0, None), True, True).hit_m is None      # no echo: no hit arc
    assert m.sonar_cone(d.geometry, None, True, True) is None
    fixed = description(range_sensor_x_m=0.10)
    assert m.sonar_cone(fixed.geometry, state(40, 50), False, True).yaw == 0.0      # not on the pan: straight ahead


def _rgba(m: MapModel, layers, tx=0, ty=0):
    return m.tile_rgba(tx, ty, frozenset(layers))


def test_a_tile_is_painted_with_its_rows_the_right_way_up_and_unknown_cells_clear():
    m = MapModel()
    c = np.zeros((64, 64), dtype=np.int8)
    c[0, 0] = 60            # the lowest y row, the lowest x: the bottom left of the picture
    c[10, 10] = -40         # free
    spec = slam.layer_spec("occupancy")
    m.apply_tiles(slam.tile_messages("m", 1, 0, [(0, 0, "occupancy", c)], [spec], full=True)[0])
    img = _rgba(m, {"occupancy"})
    assert img.shape == (64, 64, 4) and img.dtype == np.uint8
    assert img[63, 0, 3] == 255 and img[63, 0, :3].min() > 140          # occupied: light, bottom left
    assert img[0, 0, 3] == 0                                            # unknown: nothing
    assert img[53, 10, 3] == 255 and img[53, 10, :3].max() < 110        # free: dark
    assert _rgba(m, {"stuck"}) is None                                  # a layer that is off or absent


def test_the_off_limits_layer_tints_its_cells_and_is_on_by_default():
    from robo.console.mapmodel import DEFAULT_LAYERS, OFF_LIMITS_RGB
    m = MapModel()
    off = np.zeros((64, 64), dtype=np.uint8)
    off[0:3, 0:4] = 1                                                     # the lowest rows: the image's bottom
    m.apply_tiles(slam.tile_messages("m", 1, 0, [(0, 0, "off_limits", off)], [slam.layer_spec("off_limits")],
                                     full=True)[0])
    assert "off_limits" in DEFAULT_LAYERS
    img = _rgba(m, {"off_limits"})
    assert img[63, 0, 3] > 0 and img[60, 0, 3] == 0 and img[63, 4, 3] == 0
    r, g, b = (int(v) for v in img[63, 0, :3])
    assert r > g and b > g and (r, g, b) == tuple(int(v * 0.45) for v in OFF_LIMITS_RGB)
    assert _rgba(m, {"occupancy"}) is None


def test_the_stuck_layer_is_red_and_surface_gain_follows_its_scale():
    m = MapModel()
    stuck = np.zeros((64, 64), dtype=np.uint8)
    stuck[5, 5] = 1
    gain = np.zeros((64, 64), dtype=np.uint8)
    gain[1, 1], gain[2, 2] = 10, 55        # 0.10 and 0.55 m/s per volt
    specs = [slam.layer_spec("stuck"), slam.layer_spec("surface_gain")]
    m.apply_tiles(slam.tile_messages("m", 1, 0, [(0, 0, "stuck", stuck), (0, 0, "surface_gain", gain)], specs,
                                     full=True)[0])
    img = _rgba(m, {"stuck", "surface_gain"})
    assert tuple(img[58, 5, :3]) == (239, 68, 68)
    low, high = img[62, 1], img[61, 2]
    assert low[3] > 0 and high[3] > 0 and tuple(low[:3]) != tuple(high[:3])
    assert _rgba(m, {"surface_gain"})[58, 5, 3] == 0            # stuck is off: that cell shows nothing


# -- where an object is in a keyframe's picture --------------------------------------------------------------
def test_a_map_point_projects_to_the_pixel_whose_ray_reaches_it():
    """project() is the inverse of the labeller's ray(): a pixel's ray down to the floor comes back to that pixel."""
    from robo.labeller import placement
    from robo.testing.slam_fake import CAMERA
    kf = pb.Keyframe(pose=pb.Pose2D(x_m=0.3, y_m=-0.2, yaw_rad=0.4), pan_rad=-0.3, camera=CAMERA)
    cam = placement.camera_from_pb(CAMERA)
    psi = kf.pose.yaw_rad + kf.pan_rad
    lx, ly = placement.camera_position(kf.pose, cam)
    for u, v in ((100, 400), (320, 300), (600, 470)):
        fwd, right, down = placement.ray(cam, u, v)
        t = CAMERA.mount_height_m / down
        x = lx + t * (fwd * math.cos(psi) + right * math.sin(psi))
        y = ly + t * (fwd * math.sin(psi) - right * math.cos(psi))
        assert project(kf, x, y) == pytest.approx((u, v), abs=1e-6)
    behind = (kf.pose.x_m - 2 * math.cos(psi), kf.pose.y_m - 2 * math.sin(psi))
    assert project(kf, *behind) is None
    assert project(pb.Keyframe(pose=kf.pose), 1.0, 1.0) is None              # no camera model


def test_an_objects_picture_is_the_newest_keyframe_that_frames_it():
    from robo.testing.slam_fake import CAMERA
    m = MapModel()
    o = pb.MapObject(id=1, label="crate", x_m=2.0, y_m=0.0, size_x_m=0.3, size_y_m=0.3, height_m=0.2,
                     keyframe_ids=[1, 2, 3, 4])
    m.objects[1] = o
    assert m.object_view(o) is None                                         # no keyframe of it received
    facing = dict(pose=pb.Pose2D(x_m=0.0, y_m=0.0), camera=CAMERA, image_url="http://h/k.jpg")
    m.apply_keyframe(pb.Keyframe(id=1, pan_rad=0.0, **facing))                # sees it whole
    m.apply_keyframe(pb.Keyframe(id=2, pan_rad=0.0, **{**facing, "image_url": ""}))   # no picture
    m.apply_keyframe(pb.Keyframe(id=3, pan_rad=math.pi, **facing))            # looks away
    v = m.object_view(o)
    assert v.keyframe.id == 1
    u0, v0, u1, v1 = v.box
    assert 0 <= u0 < 320 < u1 <= CAMERA.width and 0 <= v0 < v1 <= CAMERA.height
    pts = [project(v.keyframe, *c) for c in footprint_corners(o)]
    assert u0 == pytest.approx(min(q[0] for q in pts)) and v1 == pytest.approx(max(q[1] for q in pts))
    m.apply_keyframe(pb.Keyframe(id=4, pan_rad=0.52, **facing))               # newer, its centre in view, cut off
    assert m.object_view(o).keyframe.id == 1                                  # the whole box wins over the newer
    del m.keyframes[1]
    assert m.object_view(o).keyframe.id == 4 and m.object_view(o).box is not None
    del m.keyframes[4]
    v = m.object_view(o)
    assert v.keyframe.id == 3 and v.box is None                               # a picture, though not of it
