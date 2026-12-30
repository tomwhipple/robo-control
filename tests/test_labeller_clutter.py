"""What the labeller does about clutter, walls, the driven line and one-off sightings (robo-control#99, "Part of #99").

Measured on map-20261210-222933 (docs/labeller.md, "Why the map was a mess"): a "cable" per segment, objects behind
walls and on the line the rover drove, a third of the objects seen once. The unit tests here are synthetic; the last
one replays a slice of that map (the model's replies, the poses and the occupancy, no pictures:
`tests/data/labeller_map-20261210-222933_slice.json`) through the service's own `label`.
"""
import collections
import json
import math
from pathlib import Path

import numpy as np
import pytest

import robo_v1_pb2 as pb
from robo import slam
from robo.labeller import appearance, merge, ollama, pairscore, placement
from robo.labeller.service import Labeller, Settings

SLICE = Path(__file__).parent / "data" / "labeller_map-20261210-222933_slice.json"


# -- placement: the wall ---------------------------------------------------------------------------------------
def rover_camera() -> placement.Camera:
    return placement.Camera(648, 486, 632.0, 632.0, 324.0, 243.0, 0.13, 0.165, 0.0)


def wall_view(x_from: float, x_to: float, cell: float = 0.05) -> placement.OccupancyView:
    """Cells from x = -0.5 to 2.5 and y = -1 to 1, occupied for x in [x_from, x_to)."""
    nx, ny = 60, 40
    cells = np.zeros((ny, nx), bool)
    for i in range(nx):
        x = -0.5 + i * cell
        if x_from - 1e-9 <= x < x_to - 1e-9:
            cells[:, i] = True
    return placement.OccupancyView(cells, -10, -20, cell)


BOX = (460.0, 640.0, 540.0, 720.0)        # 0..1000 of the picture: bottom edge at row 350, a floor range of about 1 m


def test_a_wall_in_front_of_the_floor_range_clamps_it():
    pose = pb.Pose2D(x_m=0.0, y_m=0.0, yaw_rad=0.0)
    open_floor = placement.place_box(pose, 0.0, rover_camera(), BOX, wall_view(9.0, 9.5))
    assert open_floor.source == placement.FLOOR and 0.9 < open_floor.range_m < 1.2
    got = placement.place_box(pose, 0.0, rover_camera(), BOX, wall_view(0.45, 0.60))
    assert got.source == placement.FLOOR_WALL
    assert got.x_m < 0.45 and got.range_m < 0.33, "the object stands in front of the wall's face, not behind it"
    stray = placement.place_box(pose, 0.0, rover_camera(), BOX, wall_view(0.45, 0.50))       # one cell of noise
    assert stray.source == placement.FLOOR


# -- merging: names, clutter, the driven line, established ----------------------------------------------------
def sight(label, x, y, kf, *, cam=(0.0, 0.0), station=-1, sigma_range=0.1, width=0.15, yaw=None):
    yaw = math.atan2(y - cam[1], x - cam[0]) if yaw is None else yaw
    return merge.Sighting(label, x, y, 0.2, width, width, 0.0, yaw, kf, 1_000 + kf, cam_x=cam[0], cam_y=cam[1],
                          sigma_range_m=sigma_range, station=station)


def test_near_synonyms_are_one_name():
    c = lambda a, b: merge.compatible(merge.normalise(a), merge.normalise(b))      # noqa: E731
    assert c("power cord", "cables") and c("cable", "wire") and c("papers", "document")
    assert c("stack of papers", "paper") and c("sofa", "couch")
    assert not c("cable", "chair") and not c("paper", "chair")


def test_a_cable_boxed_in_pieces_is_one_sighting_and_clutter_is_capped():
    st = merge.Store("m")
    st.add_keyframe([sight("cable", 1.0, 0.0, 1), sight("cable", 1.3, 0.2, 1), sight("cables", 1.5, 0.3, 1),
                     sight("chair", 1.1, 0.1, 1)], 1, 1)
    assert sorted(t.name for t in st.tracks.values()) == [("cable",), ("chair",)]      # the pieces are one; the chair stays
    assert st.stats["clutter_joined"] == 2
    st2 = merge.Store("m")
    st2.add_keyframe([sight("cable", 1.0 + 1.5 * i, 0.0, 1) for i in range(5)], 1, 1)
    assert len(st2.tracks) == merge.CLUTTER_PER_KEYFRAME and st2.stats["clutter_capped"] == 2
    # a box and a chair are not clutter: two of them in one picture stay two
    st3 = merge.Store("m")
    st3.add_keyframe([sight("box", 1.0, 0.0, 1), sight("box", 1.3, 0.2, 1)], 1, 1)
    assert len(st3.tracks) == 2


def drive(st: merge.Store, *pts):
    for i, (x, y) in enumerate(pts):
        st.note_pose(i, x, y)


def test_a_sighting_on_the_driven_line_is_moved_along_its_ray_or_refused():
    st = merge.Store("m")
    drive(st, (0.0, 0.0), (0.8, 0.0), (1.6, 0.0))
    # seen from the side: the range is the weak part, so the sighting slides along its bearing to the line's edge
    st.add_keyframe([sight("box", 0.8, 0.05, 5, cam=(0.8, 1.5), yaw=-math.pi / 2, sigma_range=0.2)], 1, 5)
    (t,) = st.tracks.values()
    assert t.y_m >= merge.DRIVEN_CLEAR_M - 1e-9 and st.stats["snapped_off_path"] == 1
    # seen along the line: every position its range allows is on it, so it is refused
    st.add_keyframe([sight("chair", 1.2, 0.0, 6, cam=(-1.0, 0.0), yaw=0.0, sigma_range=0.1)], 2, 6)
    assert st.stats["rejected_on_driven_path"] == 1 and len(st.tracks) == 1


def test_an_object_the_robot_later_drives_through_is_held_back_and_comes_back():
    st = merge.Store("m")
    for k in range(3):
        st.add_keyframe([sight("chair", 1.0, 1.0, k, cam=(0.0, 0.0))], k, k)
    assert [o.label for o in st.snapshot()] == ["chair"]
    st.note_pose(10, 0.2, 0.9)
    st.note_pose(11, 1.0, 1.05)                    # the line now runs through it
    assert st.snapshot() == [] and st.stats["suppressed_on_driven_path"] == 1
    assert st.take_dirty()
    st.path.clear()
    st.posed.clear()
    st._segs = None
    st.note_pose(20, 0.0, 0.0)
    assert [o.label for o in st.snapshot()] == ["chair"] and st.stats["restored_off_driven_path"] == 1


def test_established_needs_three_keyframes_from_two_stations():
    st = merge.Store("m")
    k = 0

    def see(label, x, y, station):
        nonlocal k
        k += 1
        st.add_keyframe([sight(label, x, y, k, station=station)], k, k)

    see("box", 1.0, 1.0, 0)
    see("chair", 2.0, 2.0, 1)                       # a second station exists: stations now count
    (box,) = [t for t in st.tracks.values() if t.name == ("box",)]
    assert not box.established and box.confidence <= merge.TENTATIVE_MAX_CONF
    for _ in range(2):
        see("box", 1.02, 1.0, 0)                    # again, from the same station: still one vantage
        assert not box.established and box.confidence <= merge.TENTATIVE_MAX_CONF < box.raw_confidence
    see("box", 1.0, 1.02, 1)                        # from another one
    assert box.established and box.confidence >= merge.ESTABLISHED_MIN_CONF
    for station in (0, 1):
        see("cable", 3.0, 0.0, station)
    (cable,) = [t for t in st.tracks.values() if t.name == ("cable",)]
    assert not cable.established and cable.raw_confidence >= 0.5      # two keyframes are not enough, whatever the stations
    see("cable", 3.0, 0.0, 0)
    assert cable.established
    pub = {o.id: o for o in st.snapshot()}
    tentative_max = merge.TENTATIVE_MAX_CONF + 1e-6        # (a float32 on the wire)
    assert {i for i, o in pub.items() if slam.established(o)} == {box.id, cable.id}         # what a reader is told
    assert all(o.confidence <= tentative_max for i, o in pub.items() if i not in (box.id, cable.id))


def test_stations_that_are_not_given_do_not_hold_objects_back():
    st = merge.Store("m")
    for k in (1, 2, 3):
        st.add_keyframe([sight("box", 1.0, 1.0, k, station=0)], k, k)        # a sender that leaves every station 0
    (t,) = st.tracks.values()
    assert t.established and t.confidence >= 0.5


VIEW = merge.VIEW_STATION


@pytest.mark.parametrize("taken, established", [
    ([(0, 0.0), (0, 0.0), (VIEW, 0.0)], False),              # a view at the station's own spot adds no place
    ([(0, 0.0), (0, 0.0), (VIEW, 0.26)], False),             # ... nor one after turning on the spot
    ([(0, 0.0), (0, 0.0), (VIEW, 0.5)], True),               # one taken elsewhere does
    ([(VIEW, 0.0), (VIEW, 0.0), (VIEW, 0.0)], False),        # only views, all from one spot
    ([(VIEW, 0.0), (VIEW, 0.3), (VIEW, 0.6)], True),         # only views, the outer two apart
    ([(0, 0.0), (1, 0.1), (VIEW, 0.0)], True),               # two stations are two, however near, as without views
])
def test_a_view_keyframe_is_no_station_but_counts_as_a_place_of_its_own(taken, established):
    st = merge.Store("m")
    for k, (station, cam_y) in enumerate(taken, start=1):
        st.add_keyframe([sight("box", 1.0, 0.2, k, cam=(0.0, cam_y), station=station)], k, k)
    (box,) = st.tracks.values()
    assert len(box.kfs) == 3 and box.raw_confidence >= 0.5
    assert VIEW not in box.stations and VIEW not in st.seen_stations
    assert box.established is established and slam.established(st.snapshot()[0]) is established


def test_a_view_far_from_the_object_s_others_still_counts_after_a_merge():
    st = merge.Store("m")
    st.add_keyframe([sight("box", 1.0, 0.0, 1, station=0)], 1, 1)
    st.add_keyframe([sight("box", 1.0, 0.0, 2, station=0)], 2, 2)
    st.add_keyframe([sight("chair", 1.0, 0.0, 3, cam=(0.0, 1.0), station=VIEW)], 3, 3)
    a, b = st.tracks.values()
    assert not a.established and not b.established
    st._absorb(a, b)
    assert a.established


def test_two_views_are_not_from_one_station():
    def pair(station):
        got = []
        for kf in (1, 2):
            s = sight("box", 1.0, 0.0, kf, station=station)
            s.box, s.bearing_a, s.bearing_b = (100.0, 100.0, 200.0, 200.0), 0.1, -0.1
            store = merge.Store("m")
            store.add_keyframe([s], kf, kf)
            got += store.tracks.values()
        return pairscore.stitch_count(*got)
    assert pair(3) == 1 and pair(VIEW) == 0


def test_the_colour_objection_is_ignored_when_the_places_agree_or_the_thing_is_flat():
    st = merge.Store("m")
    v = appearance.Verdict(appearance.NEUTRAL, 0, 0.7)
    c = collections.Counter()
    assert st._decide(0.1, 0.03, True, v, None, c, "") is not None             # one place, whatever the colours
    assert st._decide(9.0, 0.5, True, v, None, c, "") is None                  # a few sigmas apart and the colours object
    assert st._decide(9.0, 0.5, True, v, None, c, "", clutter=True) is not None    # a cable's crop is mostly floor


# -- a slice of the real map -------------------------------------------------------------------------------------
class Bus:
    def publish(self, *a):
        pass

    def subscribe(self, *a, **k):
        pass


class Replies:
    """The model, answering with the recorded replies in the order the keyframes are labelled."""
    model, host, num_ctx = "recorded", "none", 8192

    def __init__(self, kfs):
        self.kfs, self.i = kfs, 0

    def ask(self, jpeg, w, h):
        k = self.kfs[self.i]
        self.i += 1
        return ollama.Answer(k["reply"], k["done_reason"], 1.0, 10, 10, 0.0)

    def unload(self):
        pass


def replay_slice(n: int | None = None):
    cv2 = pytest.importorskip("cv2")
    doc = json.loads(SLICE.read_text())
    kfs = doc["keyframes"][:n]
    jpeg = cv2.imencode(".jpg", np.full((486, 648, 3), 120, np.uint8))[1].tobytes()       # no pictures are kept
    lab = Labeller(Bus(), Settings(appearance=True, unload_on_stop=False), model=Replies(kfs), fetch=lambda url: jpeg)
    oc = doc["occupancy"]
    view = placement.OccupancyView(np.array([[ch == "#" for ch in row] for row in oc["rows"]]), oc["cx0"], oc["cy0"],
                                   oc["cell_m"])
    rb = lab._robot("rover")
    rb.occupancy = lambda: view
    for k in kfs:
        kf = pb.Keyframe(map_id=doc["map_id"], id=k["id"], station_id=k["station"], pan_rad=math.radians(k["pan_deg"]),
                         image_url="x", capture_ns=1, map_revision=1)
        kf.pose.x_m, kf.pose.y_m, kf.pose.yaw_rad = k["x"], k["y"], k["yaw"]
        for a, v in doc["camera"].items():
            setattr(kf.camera, a, v)
        lab.label("rover", kf)
    return rb.store, kfs


def test_a_slice_of_the_real_map_is_readable():
    st, kfs = replay_slice()
    objs = st.snapshot()
    stations = len({k["station"] for k in kfs})
    established = [o for o in objs if o.confidence >= merge.ESTABLISHED_MIN_CONF]
    print(f"{len(kfs)} keyframes, {stations} stations: {len(objs)} published, {len(established)} established, "
          f"stats {dict(st.stats)}")
    assert stations == 6
    assert len(objs) <= 9 * stations and len(established) <= 5 * stations      # 44 and 22 for these 6 stations; 9.7 a station before
    assert all(st.driven_clearance(o.x_m, o.y_m) >= merge.DRIVEN_CLEAR_M - 1e-9 for o in objs), "none on driven floor"
    assert all(o.confidence >= 0.5 or o.confidence <= merge.TENTATIVE_MAX_CONF + 1e-6 for o in objs)   # float32 on the wire
    assert all(len(o.keyframe_ids) >= 3 for o in established)
    assert st.stats["clutter_joined"] > 10, "the cables boxed in pieces are joined"
    cables = [o for o in objs if merge.head(merge.normalise(o.label)) == "cable"]
    assert len(cables) <= 3 * stations
