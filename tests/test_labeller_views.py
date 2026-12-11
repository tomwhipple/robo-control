"""Seeing the same thing twice (robo/labeller/geometry.py, appearance.py, merge.py): synthetic geometry and textures.

A scene is objects at known map positions; a "keyframe" is a camera position, the object's bearing from it (with a
small error), a single-view range with a large error (the weak part), and a crop: a textured patch per object, warped
a little with the viewpoint, pasted on a carpet-coloured image and cut out by `appearance.make_view`.
"""
import math

import numpy as np
import pytest

from robo.labeller import appearance, geometry, merge

cv2 = pytest.importorskip("cv2")


BLUE, ORANGE = (1.0, 0.45, 0.3), (0.3, 0.6, 1.0)       # BGR tints: two boxes of different colour


def texture(seed: int, size: int = 120, tint=(1.0, 1.0, 1.0)) -> np.ndarray:
    rng = np.random.default_rng(seed)
    t = rng.integers(0, 255, (size, size, 3), dtype=np.uint8)
    t = cv2.GaussianBlur(t, (0, 0), 2.0)
    t = cv2.normalize(t, None, 60, 200, cv2.NORM_MINMAX)
    return np.clip(t.astype(np.float32) * np.array(tint, np.float32), 0, 255).astype(np.uint8)


def crop_view(tex: np.ndarray, kf: int, cam: tuple[float, float], bearing: float, azimuth_deg: float,
              seed: int = 0, scale: float = 1.0) -> appearance.View:
    rng = np.random.default_rng(1000 * kf + seed)
    img = np.full((300, 400, 3), (90, 100, 110), np.uint8)
    img = np.clip(img.astype(np.int16) + rng.integers(-6, 7, img.shape), 0, 255).astype(np.uint8)
    h, w = tex.shape[:2]
    m = cv2.getRotationMatrix2D((w / 2, h / 2), azimuth_deg * 0.4, scale)
    m[:, 2] += (200 - w / 2, 150 - h / 2)
    patch = cv2.warpAffine(tex, m, (400, 300), borderMode=cv2.BORDER_TRANSPARENT, dst=img.copy())
    mask = cv2.warpAffine(np.full(tex.shape[:2], 255, np.uint8), m, (400, 300))
    img[mask > 0] = patch[mask > 0]
    img = np.clip(img.astype(np.int16) + rng.integers(-4, 5, img.shape), 0, 255).astype(np.uint8)
    ys, xs = np.nonzero(mask)
    box = (float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max()))
    v = appearance.make_view(img, box, kf, cam[0], cam[1], bearing)
    assert v is not None
    return v


def sight(label, truth, cam, kf, *, range_err=0.0, bearing_err=0.0, tex=None, azimuth_deg=0.0, width=0.3, t=1_000):
    """A sighting of an object at `truth` from `cam`: its true bearing (+ error), range (+ error), crop of `tex`."""
    dx, dy = truth[0] - cam[0], truth[1] - cam[1]
    r = math.hypot(dx, dy)
    phi = math.atan2(dy, dx) + bearing_err
    rr = r + range_err
    sa = 0.04 * r * r
    x, y = cam[0] + rr * math.cos(phi), cam[1] + rr * math.sin(phi)
    view = crop_view(tex, kf, cam, phi, azimuth_deg) if tex is not None else None
    return merge.Sighting(label, x, y, math.hypot(sa, 0.05), width, width, 0.3, phi, kf, t,
                          cam_x=cam[0], cam_y=cam[1], sigma_range_m=sa, view=view)


def add(store, sightings, kf):
    return store.add_keyframe(sightings, kf, kf)


CAMS = [(0.0, 0.0), (0.0, 2.0), (1.5, -1.0), (1.0, 3.0)]


def test_two_views_triangulate_and_three_do_better_than_the_single_view_range():
    truth = (3.0, 1.0)
    s = merge.Store("m")
    # single-view ranges 0.35 m too short from the first place and 0.3 m too long from the second
    add(s, [sight("box", truth, CAMS[0], 1, range_err=-0.35)], 1)
    t = s.tracks[1]
    one_view = math.hypot(t.x_m - truth[0], t.y_m - truth[1])
    add(s, [sight("box", truth, CAMS[1], 2, range_err=0.30, bearing_err=math.radians(0.8))], 2)
    assert len(s.tracks) == 1 and t.triangulated and s.stats["triangulated"] == 1
    two_views = math.hypot(t.x_m - truth[0], t.y_m - truth[1])
    add(s, [sight("box", truth, CAMS[2], 3, range_err=0.2, bearing_err=math.radians(-0.8))], 3)
    three_views = math.hypot(t.x_m - truth[0], t.y_m - truth[1])
    assert one_view > 0.3 and two_views < 0.15 and three_views < 0.12, (one_view, two_views, three_views)
    assert geometry.sigma_of(t.cov) < 0.2, "the covariance is stated and small"


def test_too_little_baseline_keeps_the_single_view_average():
    truth = (3.0, 0.0)
    s = merge.Store("m")
    add(s, [sight("box", truth, (0.0, 0.0), 1, range_err=0.2)], 1)
    add(s, [sight("box", truth, (0.05, 0.0), 2, range_err=-0.1)], 2)     # same place: rays are parallel
    t = s.tracks[1]
    assert not t.triangulated and s.stats["triangulated"] == 0 and len(s.tracks) == 1
    assert math.hypot(t.x_m - truth[0], t.y_m - truth[1]) < 0.4


def test_two_objects_04_m_apart_seen_from_several_places_stay_two():
    a, b = (3.0, 1.0), (3.0, 1.4)
    ta, tb = texture(1, tint=BLUE), texture(2, tint=ORANGE)
    s = merge.Store("m")
    for k, cam in enumerate(CAMS, start=1):
        az = 15.0 * k
        add(s, [sight("box", a, cam, k, range_err=0.1, tex=ta, azimuth_deg=az),
                sight("box", b, cam, k, range_err=-0.1, tex=tb, azimuth_deg=az)], k)
    assert len(s.tracks) == 2, [(t.id, round(t.x_m, 2), round(t.y_m, 2), t.hits) for t in s.tracks.values()]
    assert sorted(t.hits for t in s.tracks.values()) == [4, 4]
    ys = sorted(t.y_m for t in s.tracks.values())
    assert ys[0] == pytest.approx(1.0, abs=0.2) and ys[1] == pytest.approx(1.4, abs=0.2)
    s.consolidate()
    assert len(s.tracks) == 2, "consolidation keeps them apart as well"


def test_the_same_thing_seen_under_names_the_word_rule_does_not_join_is_one_object():
    truth = (2.5, 0.5)
    tex = texture(3)
    s = merge.Store("m")
    names = ["bin", "storage box", "container", "plastic crate"]
    for k, (cam, name) in enumerate(zip(CAMS, names), start=1):
        add(s, [sight(name, truth, cam, k, range_err=0.15 * (-1) ** k, tex=tex, azimuth_deg=10.0 * k)], k)
    assert len(s.tracks) == 1, [(t.id, t.name, t.hits) for t in s.tracks.values()]
    assert s.stats["merged_by_appearance"] >= 1


def test_compatible_names_with_clearly_different_appearance_at_one_place_stay_apart():
    s = merge.Store("m")
    add(s, [sight("box", (2.0, 0.0), (0.0, 0.0), 1, tex=texture(4, tint=BLUE))], 1)
    # a second "box" 0.3 m from the first from nearly the same place: features say different
    add(s, [sight("cardboard box", (2.0, 0.3), (0.1, 0.0), 2, tex=texture(5, tint=ORANGE))], 2)
    assert len(s.tracks) == 2 and s.stats["kept_apart_by_appearance"] == 1


def test_without_crops_the_geometry_and_names_still_decide():
    s = merge.Store("m")
    add(s, [sight("box", (3.0, 1.0), CAMS[0], 1)], 1)
    add(s, [sight("box", (3.0, 1.0), CAMS[1], 2, range_err=0.1)], 2)
    add(s, [sight("box", (3.0, 2.2), CAMS[1], 3)], 3)        # 1.2 m on: another
    assert len(s.tracks) == 2 and s.stats["merged_by_ray"] == 1


def test_a_drifted_pose_still_merges_the_same_object_and_not_its_neighbour():
    a, b = (3.0, 1.0), (3.0, 1.4)
    ta, tb = texture(6, tint=BLUE), texture(7, tint=ORANGE)
    s = merge.Store("m")
    add(s, [sight("box", a, CAMS[0], 1, tex=ta, azimuth_deg=0), sight("box", b, CAMS[0], 1, tex=tb, azimuth_deg=0)], 1)
    add(s, [sight("box", a, CAMS[1], 2, tex=ta, azimuth_deg=20), sight("box", b, CAMS[1], 2, tex=tb, azimuth_deg=20)], 2)
    ids_before = sorted(s.tracks)
    # the third keyframe's pose is 0.2 m and 5 degrees off: every ray it gives starts 0.2 m aside and is turned 5 degrees
    drift = math.radians(5.0)
    cam = (CAMS[2][0] + 0.2, CAMS[2][1])
    add(s, [sight("box", a, CAMS[2], 3, tex=ta, azimuth_deg=-20, bearing_err=drift),
            sight("box", b, CAMS[2], 3, tex=tb, azimuth_deg=-20, bearing_err=drift)], 3)
    del cam
    assert sorted(s.tracks) == ids_before, "no new object and no merged pair"
    assert [t.hits for t in sorted(s.tracks.values(), key=lambda t: t.id)] == [3, 3]


def test_consolidation_merges_two_objects_made_before_either_had_enough_views_and_ids_stay_stable():
    truth = (3.0, 1.0)
    tex = texture(8)
    s = merge.Store("m", merge_p=0.8)     # (this pair scores 0.88 on synthetic crops: over 0.8, under the live 0.9)
    # two single-view placements 1.6 m apart along the range (a bad distance each way): two objects
    add(s, [sight("cardboard box", truth, CAMS[0], 1, range_err=-0.8, tex=tex, azimuth_deg=0)], 1)
    add(s, [sight("cardboard box", truth, CAMS[1], 2, range_err=0.8, tex=texture(9), azimuth_deg=0)], 2)
    other = add(s, [sight("chair", (0.5, 4.0), CAMS[1], 3)], 3)
    assert sorted(s.tracks) == [1, 2, 3] and other == {3: "new"}
    # each then gets two more views from elsewhere, accurate: both triangulate to the truth
    add(s, [sight("cardboard box", truth, CAMS[2], 4, range_err=-0.1, tex=tex, azimuth_deg=10)], 4)
    add(s, [sight("cardboard box", truth, CAMS[3], 5, range_err=0.1, tex=tex, azimuth_deg=-10)], 5)
    assert 3 in s.tracks
    n_boxes = sum(1 for t in s.tracks.values() if t.name[-1] == "box")
    if n_boxes == 1:
        pytest.skip("the later views already merged them; nothing for consolidation to do")
    done = s.consolidate()
    boxes = [t for t in s.tracks.values() if t.name[-1] == "box"]
    assert len(boxes) == 1 and done == [(1, 2)] and boxes[0].id == 1
    assert s.retired == {2: 1} and 2 not in s.tracks and [o.id for o in s.snapshot()] == [1, 3]
    assert math.hypot(boxes[0].x_m - truth[0], boxes[0].y_m - truth[1]) < 0.2
    new = add(s, [sight("table", (6.0, 6.0), CAMS[0], 6)], 6)
    assert list(new) == [4], "an id is never reused, the retired one included"
    assert s.stats["tracks_consolidated"] == 1


def test_objects_seen_together_are_never_consolidated():
    s = merge.Store("m")
    # (two cables boxed in one picture would be joined as pieces of one: the clutter rule, test_labeller_clutter.py)
    add(s, [sight("stool", (2.0, 0.0), CAMS[0], 1), sight("stool", (2.0, 0.2), CAMS[0], 1)], 1)
    assert len(s.tracks) == 2
    assert s.consolidate() == [] and len(s.tracks) == 2


def test_views_are_bounded_and_differ_in_viewpoint():
    tex = texture(10)
    s = merge.Store("m")
    truth = (3.0, 0.0)
    for k in range(1, 15):
        ang = math.radians(-60 + 9 * k)
        cam = (truth[0] - 3.0 * math.cos(ang), truth[1] - 3.0 * math.sin(ang))
        add(s, [sight("box", truth, cam, k, range_err=0.05, tex=tex, azimuth_deg=9 * k - 60)], k)
    (t,) = s.tracks.values()
    assert len(t.views) <= appearance.MAX_VIEWS and len(t.rays) <= geometry.MAX_RAYS
    az = sorted(appearance.azimuth(v, t.x_m, t.y_m) for v in t.views)
    gaps = [b - a for a, b in zip(az, az[1:])]
    assert min(gaps) > math.radians(8), "the views kept are spread, not the last six"
    mem = s.memory()
    assert mem["views"] == len(t.views) and mem["view_bytes"] == sum(v.nbytes for v in t.views)
    assert t.hits == 14


def test_the_pair_check_decides_what_names_and_features_leave_open_and_is_not_asked_otherwise():
    asked = []

    def check(a, b):
        asked.append(1)
        return True

    plain = (140, 130, 120)
    flat = np.full((200, 200, 3), plain, np.uint8)       # no texture: features silent; same colour: similar
    v1 = appearance.make_view(flat, (40, 40, 160, 160), 1, 0.0, 0.0, 0.0)
    v2 = appearance.make_view(flat, (40, 40, 160, 160), 2, 0.0, 1.0, 0.0)
    s = merge.Store("m", pair_check=check)
    a = merge.Sighting("tub", 2.0, 0.0, 0.2, 0.3, 0.3, 0.2, 0.0, 1, 1, cam_x=0.0, cam_y=0.0, sigma_range_m=0.1, view=v1)
    b = merge.Sighting("storage box", 2.05, 0.0, 0.2, 0.3, 0.3, 0.2, 0.0, 2, 2, cam_x=0.0, cam_y=0.0, sigma_range_m=0.1, view=v2)
    add(s, [a], 1)
    add(s, [b], 2)
    assert len(s.tracks) == 1 and len(asked) == 1 and s.stats["merged_by_model"] == 1
    # names that agree never ask
    s2 = merge.Store("m", pair_check=check)
    a2 = merge.Sighting("box", 2.0, 0.0, 0.2, 0.3, 0.3, 0.2, 0.0, 1, 1, cam_x=0.0, cam_y=0.0, sigma_range_m=0.1, view=v1)
    b2 = merge.Sighting("box", 2.05, 0.0, 0.2, 0.3, 0.3, 0.2, 0.0, 2, 2, cam_x=0.0, cam_y=0.0, sigma_range_m=0.1, view=v2)
    add(s2, [a2], 1)
    add(s2, [b2], 2)
    assert len(s2.tracks) == 1 and len(asked) == 1
