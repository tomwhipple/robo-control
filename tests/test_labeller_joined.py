"""The labelled objects of a map joined from saved ones (robo/labeller/joined.py; rover-bot#164): synthetic maps of one
room (generated numbers; a thing's crop is a patch of generated noise; no model), joined as rover-bot's map_join.hpp joins them: A's ids kept, B's offset, every
station at a new pose, the times kept to the nanosecond."""
import json
import math
import threading
import time

import numpy as np
import pytest

import robo_v1_pb2 as pb
from robo import slam
from robo.labeller import joined, merge, placement
from robo.labeller import edits as edits_mod
from robo.labeller import splits as splits_mod
from robo.labeller.joined import VIEW_STATION, compose, inverse
from robo.labeller.service import Labeller, Settings
from tests.test_labeller_views import crop_view, texture

TEXTURES = {"chair": texture(1), "plant": texture(2)}
K = pb.ObjectEditKind
S = 1_000_000_000
CAM = placement.Camera(648, 486, 632.0, 632.0, 324.0, 243.0, 0.0, 0.165, 0.0)
HALF = math.radians(20)


class FakeBus:
    def __init__(self):
        self.published = []

    def publish(self, key, msg):
        self.published.append((key, msg))

    def subscribe(self, *a, **k):
        pass

    def of(self, topic):
        return [m for k, m in self.published if k.endswith(topic)]


class Map:
    """A map of the room: `frame` is its origin in the room; its stations are at places of the room, each looked at from in
    five keyframes, with a view keyframe (no station) half way to the next one."""

    def __init__(self, map_id, frame, places, t0, drift=(0.0, 0.0, 0.0), kf0=0, station0=0):
        self.map_id, self.frame = map_id, frame
        self.keyframes, self.stations = [], []        # (message, true pose in the room)
        kf_id = kf0
        for n, place in enumerate(places):
            t = t0 + n * 40 * S
            # as announced: in the map's frame, off by what the odometry had drifted by then
            pose = compose(compose(inverse(frame), place), tuple(d * n for d in drift))
            ids = []
            for k in range(5):
                self.keyframes.append((self._kf(kf_id, station0 + n, pose, (k - 2) * 0.6, t + (k + 1) * S), place))
                ids.append(kf_id)
                kf_id += 1
            self.stations.append((pb.Station(id=station0 + n, stamp_ns=t, keyframe_ids=ids, pose=pb2d(pose)), place))
            if n + 1 < len(places):
                self.keyframes.append((self._kf(kf_id, VIEW_STATION, pose, 0.2, t + 20 * S), place))
                kf_id += 1

    def _kf(self, kf_id, station, pose, pan, t):
        cm = pb.CameraModel(name="mast", width=CAM.width, height=CAM.height, fx=CAM.fx, fy=CAM.fy, cx=CAM.cx, cy=CAM.cy,
                            mount_height_m=CAM.height_m)
        return pb.Keyframe(map_id=self.map_id, id=kf_id, station_id=station, pose=pb2d(pose), pan_rad=pan, capture_ns=t,
                           capture_clock=pb.TIME_BASE_UTC, camera=cm, image_url=f"http://rover.local:8081/keyframes/{kf_id}.jpg",
                           map_revision=3)


def pb2d(p):
    return pb.Pose2D(x_m=p[0], y_m=p[1], yaw_rad=p[2])


def join(map_id, frame, *maps, revision=1):
    """The joined map's `Map`-like (stations and station keyframes; views are not kept by a join) and its graph."""
    out = Map(map_id, frame, [], 0)
    st_off = kf_off = 0
    for m in maps:
        ids = {}
        for kf, place in m.keyframes:
            if kf.station_id == VIEW_STATION:
                continue
            new = pb.Keyframe()
            new.CopyFrom(kf)
            new.map_id, new.id, new.station_id = map_id, kf.id + kf_off, kf.station_id + st_off
            new.pose.CopyFrom(pb2d(compose(inverse(frame), place)))
            out.keyframes.append((new, place))
            ids[kf.id] = new.id
        for s, place in m.stations:
            out.stations.append((pb.Station(id=s.id + st_off, stamp_ns=s.stamp_ns, keyframe_ids=[ids[k] for k in s.keyframe_ids],
                                            pose=pb2d(compose(inverse(frame), place))), place))
        # (rover-bot's offsets: one past the largest id of the map before, its view keyframes counted)
        kf_off = kf_off + 1 + max(kf.id for kf, _ in m.keyframes)
        st_off = st_off + 1 + max(s.id for s, _ in m.stations)
    return out, graph(out, revision)


def graph(m, revision=1):
    return pb.MapStations(map_id=m.map_id, revision=revision, stations=[s for s, _ in m.stations])


def sightings(m, kf, place, things, noise=0.0):
    """What the labeller would have made of the keyframe, in the map's frame as the robot believed it: every thing in view."""
    pose = (kf.pose.x_m, kf.pose.y_m, kf.pose.yaw_rad)
    out = []
    for name, x, y in things:
        dx, dy, _ = compose(inverse(place), (x, y, 0.0))
        r, phi = math.hypot(dx, dy), math.atan2(dy, dx)
        if not 0.3 < r < 2.5 or abs(joined.wrap(phi - kf.pan_rad)) > HALF:
            continue
        b = joined.wrap(pose[2] + phi)
        r += noise * math.sin(kf.id)                        # the range is the weak part
        out.append(merge.Sighting(name, pose[0] + r * math.cos(b), pose[1] + r * math.sin(b), 0.1, 0.2, 0.1, 0.0, b, kf.id,
                                  kf.capture_ns, cam_x=pose[0], cam_y=pose[1], sigma_range_m=0.05 + 0.03 * r * r, station=kf.station_id,
                                  box=(300.0, 200.0, 350.0, 300.0), bearing_a=joined.wrap(b + 0.04), bearing_b=joined.wrap(b - 0.04),
                                  view=crop_view(TEXTURES[name], kf.id, pose[:2], b, 20.0 * math.sin(place[2] + phi))))
    return out


def label(lab, m, things, only=lambda kf: True, noise=0.03):
    """The labeller on map `m`: each keyframe told of, and what it saw recorded, as `Labeller.label` does after the model."""
    for kf, place in m.keyframes:
        if not only(kf):
            continue
        with lab._lock:
            rb = lab._robot("rover")
            store = lab._store_of(rb, kf.map_id)
            store.note_pose(kf.id, kf.pose.x_m, kf.pose.y_m)
            rb.history.pose(kf.id, kf.pose.x_m, kf.pose.y_m)
            ss = sightings(m, kf, place, things, noise)
            store.add_keyframe(ss, kf.capture_ns, kf.id, placement.visible_fn(kf.pose, kf.pan_rad, CAM, None, False))
            rb.history.record(kf, CAM, ss, kf.capture_ns, None, False, "{}", "stub")
            rb.save_ids()
    lab.consolidate()
    return lab._robot("rover")


def make(tmp_path):
    return Labeller(FakeBus(), Settings(state_dir=tmp_path, snapshot_period_s=3600))


def on(lab, g):
    """The mapper publishes the station graph `g`, and the worker takes it."""
    lab._on_stations_msg("robo/robot/rover/map/stations", g)
    while lab._graphs:
        lab._handle_graph(*lab._graphs.popitem())
    return lab._robot("rover")


def near(rb, x, y, reach=0.35, frame=(0.0, 0.0, 0.0)):
    """The objects within `reach` of a place in the room."""
    out = []
    for t in rb.store.tracks.values():
        px, py, _ = compose(frame, (t.x_m, t.y_m, 0.0))
        if math.hypot(px - x, py - y) <= reach:
            out.append(t)
    return sorted(out, key=lambda t: t.id)


def notes(lab):
    return [n.text for n in lab.bus.of("session/note")]


A_PLACES = [(0.0, 0.0, 0.0), (0.6, 0.0, 0.3), (0.9, 0.5, -0.4), (0.5, 0.8, -0.9)]
B_PLACES = [(0.2, -0.3, 0.4), (0.7, -0.4, 0.8), (1.0, 0.2, 0.2), (0.4, 0.5, -0.2)]
B_FRAME = (0.9, -0.6, 0.8)
CHAIR = ("chair", 1.9, 0.4)
CHAIR_2 = ("chair", -1.4, -0.9)                 # a look-alike at the other end of the room
CHAIR_2_PLACES = [(-0.3, -0.6, 3.0), (-0.4, -1.1, 2.8), (-0.7, -0.3, -2.4)]
PLANT = ("plant", 1.6, -0.9)


def two_maps(b_places=B_PLACES, drift=(0.02, -0.015, 0.02)):
    return (Map("map-a", (0.0, 0.0, 0.0), A_PLACES, 1000 * S),
            Map("map-b", B_FRAME, b_places, 90_000 * S, drift=drift))


def edit(lab, kind, ids=(), kfs=(), undo=0, id_=1):
    lab._handle_edit("rover", pb.ObjectEdit(sender="console test", edit_id=id_, kind=kind, object_ids=list(ids),
                                            keyframe_ids=list(kfs), undo_edit_id=undo))
    ack = lab.bus.of("object_edit_ack")[-1]
    assert ack.accepted, ack.detail
    return list(ack.object_ids)


# --- one thing, two things ------------------------------------------------------------------------------------------
def test_a_thing_seen_in_both_maps_is_one_object_and_the_model_is_not_asked(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps()
    lab.model.ask = lambda *k, **kw: pytest.fail("a labelled keyframe is not asked about again")
    in_a = near(label(lab, a, [CHAIR]), *CHAIR[1:])
    in_b = near(label(lab, b, [CHAIR]), *CHAIR[1:], frame=B_FRAME)
    assert len(in_a) == len(in_b) == 1
    files = {p: p.read_bytes() for m in ("map-a", "map-b") for p in (tmp_path / m).rglob("*") if p.is_file()}

    j, g = join("join-map-a--map-b", (0.0, 0.0, 0.0), a, b)
    rb = on(lab, g)
    assert rb.store.map_id == j.map_id and len(rb.store.tracks) == 1
    t, = near(rb, *CHAIR[1:], reach=0.15)
    assert t.id == in_a[0].id, "A's object keeps its id"
    assert t.hits == in_a[0].hits + in_b[0].hits and t.established
    offset = 1 + max(kf.id for kf, _ in a.keyframes)
    assert {k for k in t.kfs if k >= offset} == {k + offset for k in in_b[0].kfs}
    msg = lab.bus.of("map/objects")[-1]
    assert msg.map_id == j.map_id and [o.id for o in msg.objects] == [t.id] and msg.keyframes_named == len(a.keyframes + b.keyframes)
    assert not lab._queue and "objects carried from map-a" in notes(lab)[-1] and "have no keyframe" not in notes(lab)[-1]
    assert {p: p.read_bytes() for p in files} == files, "A and B are only read"


def test_the_running_service_takes_the_graph_in_its_parts(tmp_path):
    before = make(tmp_path)
    a, b = two_maps()
    label(before, a, [CHAIR])
    label(before, b, [CHAIR])
    j, g = join("j", (0.0, 0.0, 0.0), a, b, revision=7)
    lab = Labeller(FakeBus(), Settings(host="http://127.0.0.1:9", state_dir=tmp_path, snapshot_period_s=3600, unload_on_stop=False)).start()
    try:
        parts = slam.station_messages(g.map_id, g.revision, list(g.stations), [], max_bytes=250)
        assert len(parts) > 1
        for m in parts:
            lab._on_stations_msg("robo/robot/rover/map/stations", m)
        deadline = time.monotonic() + 30
        while not (lab.bus.of("map/objects") and lab.idle()) and time.monotonic() < deadline:
            time.sleep(0.02)
        msg = lab.bus.of("map/objects")[-1]
        assert (msg.map_id, msg.revision, len(msg.objects)) == ("j", 7, 1) and lab.bus.of("map/object_edits")[-1].map_id == "j"
    finally:
        lab.stop()


def test_the_state_directory_stays_bounded_and_the_joined_map_needs_nothing_of_the_others(tmp_path):
    lab = make(tmp_path)
    lab.s.history_max_maps = 2
    a, b = two_maps()
    label(lab, a, [CHAIR])
    label(lab, b, [CHAIR])
    on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    kept = {p.name for p in tmp_path.iterdir()}
    assert "j" in kept and len(kept) == 2
    again = make(tmp_path)
    with again._lock:
        store = again._store_of(again._robot("rover"), "j")
    t, = store.tracks.values()
    assert t.views and t.hits == sum(1 for m in (a, b) for kf, p in m.keyframes for _ in sightings(m, kf, p, [CHAIR]))


def test_the_pose_the_join_gave_a_station_moves_what_was_seen_from_it(tmp_path):
    """B's announced poses drift (0.1 m and 6 degrees by its last station); the joined stations are where they were."""
    lab = make(tmp_path)
    a, b = two_maps(drift=(0.035, -0.03, 0.035))
    label(lab, a, [])
    label(lab, b, [CHAIR, PLANT], noise=0.0)
    rb = on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    for m in (m for t in rb.store.tracks.values() for m in t.members.values()):
        _, x, y = CHAIR if m.label == "chair" else PLANT
        assert math.hypot(m.x_m - x, m.y_m - y) < 0.02
        assert abs(joined.wrap(math.atan2(y - m.cam_y, x - m.cam_x) - m.yaw_rad)) < 0.01
        assert abs(joined.wrap(0.5 * (m.bearing_a + m.bearing_b) - m.yaw_rad)) < 0.01


def test_two_look_alikes_far_apart_stay_two(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps(b_places=CHAIR_2_PLACES)
    label(lab, a, [CHAIR])
    label(lab, b, [CHAIR_2])
    rb = on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    assert len(rb.store.tracks) == 2
    assert len(near(rb, *CHAIR[1:])) == len(near(rb, *CHAIR_2[1:])) == 1


def test_a_keyframe_of_one_map_neither_takes_nor_misses_the_other_maps_objects_before_the_consolidation():
    st = merge.Store("j")
    s = dict(sigma_m=0.1, width_m=0.2, depth_m=0.1, height_m=0.0, yaw_rad=0.0, t_ns=1, cam_x=0.0, cam_y=0.0, sigma_range_m=0.1,
             box=(1.0, 1.0, 2.0, 2.0))
    st.add_keyframe([merge.Sighting("chair", 1.0, 0.0, keyframe_id=1, station=0, **s)], 1, 1, block=("a",))
    st.add_keyframe([merge.Sighting("chair", 1.0, 0.0, keyframe_id=9, station=5, **s)], 1, 9, lambda t: True, ("b",))
    assert [sorted(t.kfs) for t in st.tracks.values()] == [[1], [9]] and not any(t.misses for t in st.tracks.values())
    st.add_keyframe([merge.Sighting("chair", 1.0, 0.0, keyframe_id=10, station=5, **s)], 1, 10, block=("b",))
    assert [sorted(t.kfs) for t in st.tracks.values()] == [[1], [9, 10]]
    st.add_keyframe([], 1, 20, lambda t: True)                    # the joined map's own keyframe has a say about both
    assert [t.misses for t in st.tracks.values()] == [1, 1]


def test_the_bound_on_the_objects_is_a_maps_own(monkeypatch):
    """Two maps each near the store's bound: the second one's objects do not push the first one's out."""
    monkeypatch.setattr(merge, "MAX_OBJECTS", 3)
    st = merge.Store("j")
    for kf, block in ((1, ("a",)), (2, ("b",))):
        st.add_keyframe([merge.Sighting("chair", 10.0 * kf + 3.0 * i, 0.0, 0.1, 0.2, 0.1, 0.0, 0.0, kf, kf) for i in range(4)], kf, kf, block=block)
    assert sorted(min(t.kfs) for t in st.tracks.values()) == [1, 1, 1, 2, 2, 2]


# --- the operator's edits -------------------------------------------------------------------------------------------
def test_edits_of_both_maps_are_carried_and_can_be_undone(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps(b_places=CHAIR_2_PLACES)
    rb = label(lab, a, [CHAIR, PLANT])
    ids = sorted(rb.store.tracks)
    assert len(ids) == 2
    edit(lab, K.OBJECT_EDIT_COMBINE, ids, id_=101)                # in A: these are one
    rb = label(lab, b, [CHAIR_2])
    t, = rb.store.tracks.values()
    leaves = sorted(t.kfs)[:3]
    edit(lab, K.OBJECT_EDIT_SEPARATE, [t.id], leaves, id_=201)    # in B: these are two
    assert len(rb.store.tracks) == 2

    rb = on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    assert len(rb.store.tracks) == 3
    one = [t for t in rb.store.tracks.values() if t.kfs and max(t.kfs) < 30 and "plant" in str(t.names) and "chair" in str(t.names)]
    assert len(one) == 1 and one[0].edited and one[0].merged_from
    apart = near(rb, *CHAIR_2[1:])
    assert len(apart) == 2 and all(t.edited for t in apart)
    log = lab.bus.of("map/object_edits")[-1]
    assert log.map_id == "j" and [(e.edit_id, e.undone) for e in log.edits] == [(101, False), (201, False)]
    assert set(log.edits[1].object_ids) <= set(rb.store.tracks), "an edit names objects by the numbers they have now"

    edit(lab, K.OBJECT_EDIT_UNDO, undo=201, id_=301)
    edit(lab, K.OBJECT_EDIT_UNDO, undo=101, id_=302)
    rb = lab._robot("rover")
    assert len(near(rb, *CHAIR_2[1:])) == len(near(rb, *CHAIR[1:])) == len(near(rb, *PLANT[1:])) == 1


def test_an_edit_undone_before_the_join_stays_undone(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps()
    rb = label(lab, a, [CHAIR, PLANT])
    edit(lab, K.OBJECT_EDIT_COMBINE, sorted(rb.store.tracks), id_=101)
    edit(lab, K.OBJECT_EDIT_UNDO, undo=101, id_=102)
    label(lab, b, [])
    rb = on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    assert len(rb.store.tracks) == 2 and [e.undone for e in rb.edits.edits] == [True, False]


def test_one_made_one_in_a_and_kept_two_in_b_both_hold(tmp_path):
    """A's operator says two chairs side by side are one, B's that they are two. Each edit holds for the sightings it was
    made on: A's object may take one of B's, never both."""
    left, right = ("chair", 1.8, 0.15), ("chair", 1.8, 0.6)
    lab = make(tmp_path)
    a, b = two_maps(drift=(0.0, 0.0, 0.0))
    rb = label(lab, a, [left, right], noise=0.0)
    assert len(rb.store.tracks) == 2
    edit(lab, K.OBJECT_EDIT_COMBINE, sorted(rb.store.tracks), id_=101)
    rb = label(lab, b, [left, right], noise=0.0)
    members = {q: compose(B_FRAME, (m.x_m, m.y_m, 0.0)) for t in rb.store.tracks.values() for q, m in t.members.items()}
    x, y = (sorted(q for q, p in members.items() if math.hypot(p[0] - c[1], p[1] - c[2]) < 0.1) for c in (left, right))
    assert x and y
    apart = edits_mod.Edit("console test", 201, K.OBJECT_EDIT_SEPARATE, cannot=[(x, y)])
    rb.edits.commit(apart)
    rb.edits.persist(apart)
    rb = on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    for _ in range(3):
        rb.store.consolidate()
    (one,), ((x, y),) = rb.edits.constraints()
    owner = rb.store._owner
    assert len({owner[q] for q in one}) == 1
    assert {owner[q] for q in x}.isdisjoint({owner[q] for q in y})
    assert len(rb.store.tracks) >= 2


def test_an_edit_that_loses_sightings_is_named(tmp_path):
    """B gone on with after the join: what was seen since has no place in the joined map, and an edit that holds it says so."""
    lab = make(tmp_path)
    a, b = two_maps()
    label(lab, a, [])
    after = Map("map-b", B_FRAME, B_PLACES[:2], 200_000 * S, kf0=1 + max(k.id for k, _ in b.keyframes), station0=len(B_PLACES))
    label(lab, b, [CHAIR, PLANT])
    rb = label(lab, after, [CHAIR, PLANT])
    ids = sorted(rb.store.tracks)[:2]
    edit(lab, K.OBJECT_EDIT_COMBINE, ids, id_=201)
    rb = on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    assert "keyframes not in the joined map" in notes(lab)[-1] and "edits that lost some of their sightings: 201" in notes(lab)[-1]
    assert len({rb.store._owner[r] for r in rb.edits.edits[0].must[0]}) == 1, "what is left of it still holds"


def test_the_labellers_own_splits_are_carried_under_new_numbers(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps(b_places=CHAIR_2_PLACES)
    for m, thing in ((a, CHAIR), (b, CHAIR_2)):
        rb = label(lab, m, [thing])
        t, = rb.store.tracks.values()
        refs = sorted(t.refs)
        rb.splits.record({"reason": "same_keyframe", "keyframes": [refs[0][0]], "from": t.id, "ids": [t.id, 9], "groups": [refs[:2], refs[2:]]})
    rb = on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    assert [s["split_id"] for s in rb.splits.splits] == [1, 2]
    assert len(near(rb, *CHAIR[1:])) == len(near(rb, *CHAIR_2[1:])) == 2
    offset = 1 + max(kf.id for kf, _ in a.keyframes)
    assert all(k >= offset for k, _ in rb.splits.splits[1]["a"] + rb.splits.splits[1]["b"])


# --- a side that is missing, a join that goes on --------------------------------------------------------------------
def test_a_side_without_records_is_said_and_the_map_is_labelled_as_any(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps()
    label(lab, b, [CHAIR])
    j, g = join("join-map-a--map-b", (0.0, 0.0, 0.0), a, b)
    rb = on(lab, g)
    assert len(rb.store.tracks) == 1
    assert "objects carried from map-b" in notes(lab)[-1]
    assert "4 of its 8 stations (0 to 3) have no keyframe the labeller knows" in notes(lab)[-1]
    on(lab, g)
    assert len(notes(lab)) == 1, "said once, not with every graph"
    lab = make(tmp_path)
    on(lab, g)
    assert not notes(lab), "nor after a restart"


def test_no_records_of_either_side(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps()
    j, g = join("join-map-a--map-b", (0.0, 0.0, 0.0), a, b)
    on(lab, g)
    assert "no objects were carried into it; 8 of its 8 stations" in notes(lab)[-1]
    more = Map(j.map_id, (0.0, 0.0, 0.0), A_PLACES, 300_000 * S, kf0=60, station0=8)
    rb = label(lab, more, [CHAIR])
    assert len(rb.store.tracks) == 1 and rb.store.map_id == j.map_id


def test_an_ordinary_map_is_left_alone(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps()
    label(lab, a, [CHAIR])
    rb = on(lab, graph(b))
    assert rb.store.map_id == "map-a" and not notes(lab) and not (tmp_path / "map-b").exists()


def test_the_joined_map_goes_on_and_survives_a_restart(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps()
    label(lab, a, [CHAIR])
    label(lab, b, [CHAIR])
    j, g = join("j", (0.0, 0.0, 0.0), a, b)
    rb = on(lab, g)
    before = dict(rb.store._owner)
    first = max(kf.id for kf, _ in j.keyframes) + 1               # rover-bot: the next id after those the joined map holds
    more = Map("j", (0.0, 0.0, 0.0), A_PLACES, 300_000 * S, kf0=first, station0=len(j.stations))
    rb = label(lab, more, [CHAIR, PLANT])
    chair, = near(rb, *CHAIR[1:])
    plant, = near(rb, *PLANT[1:])
    assert {rb.store._owner[r] for r in before} == {chair.id} and max(chair.kfs & {kf.id for kf, _ in more.keyframes}) >= first
    assert plant.id not in before.values()
    g2 = pb.MapStations(map_id="j", revision=5, stations=[*g.stations, *(s for s, _ in more.stations)])
    rows = (tmp_path / "j" / "keyframes.jsonl").read_bytes()
    on(lab, g2)
    assert (tmp_path / "j" / "keyframes.jsonl").read_bytes() == rows, "nothing is carried twice"

    again = make(tmp_path)
    with again._lock:
        rb2 = again._robot("rover")
        again._store_of(rb2, "j")
    assert {t.id: sorted(t.refs) for t in rb2.store.tracks.values()} == {t.id: sorted(t.refs) for t in rb.store.tracks.values()}


def test_keyframes_labelled_before_the_graph_came_are_kept(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps()
    label(lab, a, [CHAIR])
    label(lab, b, [CHAIR])
    j, g = join("j", (0.0, 0.0, 0.0), a, b)
    more = Map("j", (0.0, 0.0, 0.0), A_PLACES[:2], 300_000 * S, kf0=max(kf.id for kf, _ in j.keyframes) + 1, station0=8)
    label(lab, more, [CHAIR])
    rb = on(lab, g)
    assert len(rb.store.tracks) == 1
    t, = rb.store.tracks.values()
    assert t.id == 1 and {kf.id for kf, _ in more.keyframes} & t.kfs
    assert len(rb.history.labelled) == len(a.keyframes) + len(b.keyframes) + len(more.keyframes), "no id is used twice"


@pytest.mark.parametrize("first_join_known", [True, False])
def test_a_join_of_a_join(tmp_path, first_join_known):
    lab = make(tmp_path)
    a, b = two_maps()
    c = Map("map-c", (-0.4, 0.3, -1.1), CHAIR_2_PLACES + A_PLACES[1:3], 400_000 * S)
    rb = label(lab, a, [CHAIR, PLANT])
    if not first_join_known:
        edit(lab, K.OBJECT_EDIT_COMBINE, sorted(rb.store.tracks), id_=101)
    label(lab, b, [CHAIR, PLANT])
    j1, g1 = join("join-map-a--map-b", (0.0, 0.0, 0.0), a, b)
    if first_join_known:
        rb = on(lab, g1)
        edit(lab, K.OBJECT_EDIT_COMBINE, sorted(rb.store.tracks), id_=101)
    label(lab, c, [CHAIR, CHAIR_2])
    frame = (0.2, 0.1, 0.5)
    _, g2 = join("join-join-map-a--map-b--map-c", frame, j1, c)
    rb = on(lab, g2)
    assert len(near(rb, *CHAIR_2[1:], frame=frame)) == 1
    assert [e.edit_id for e in rb.edits.edits] == [101] and len({rb.store._owner[r] for r in rb.edits.edits[0].must[0]}) == 1
    captures = [kf.capture_ns for _, kf in joined.with_keyframes(joined.read_rows(rb.history.dir, "keyframes.jsonl"))]
    assert len(captures) == len(set(captures)) == sum(len(m.keyframes) for m in (a, b, c)), "each picture once"
    doc = json.loads((rb.history.dir / "joined.json").read_text())
    assert [s["map"] for s in doc["sources"]] == (["join-map-a--map-b", "map-c"] if first_join_known else ["map-a", "map-b", "map-c"])
    assert doc["stations_without_records"] == []


def test_a_map_is_not_given_what_a_join_of_it_has(tmp_path):
    """The robot goes back to A (or to another join of A) while the labeller has the join of A and B: the join is no part of it."""
    lab = make(tmp_path)
    a, b = two_maps()
    label(lab, a, [CHAIR], only=lambda kf: kf.station_id != 3)     # (a station the labeller was never told of: A is looked into)
    label(lab, b, [CHAIR], only=lambda kf: kf.id < 8)
    on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    ga = graph(a)
    assert joined.unknown_stations(ga, {int(p["id"]) for p in joined.read_rows(tmp_path / "map-a", "poses.jsonl")}) == [3]
    assert joined.find_sources(tmp_path, ga)[0] == []
    c = Map("map-c", (0.0, 0.0, 0.0), A_PLACES, 500_000 * S)
    label(lab, c, [])
    found, _ = joined.find_sources(tmp_path, join("j2", (0.0, 0.0, 0.0), a, c)[1])
    assert [s.map_id for s in found] == ["map-a", "map-c"]


# --- finding the maps -----------------------------------------------------------------------------------------------
def test_the_offsets_are_found_or_nothing_is_taken():
    a, b = two_maps()
    _, g = join("j", (0.0, 0.0, 0.0), a, b)
    kfs = [kf for kf, _ in b.keyframes]
    at, n, why = joined.match(kfs, list(g.stations))
    assert at == joined.Offsets(4, 1 + max(kf.id for kf, _ in a.keyframes)) and n == 20 and not why
    assert joined.match([k for k in kfs if k.id in (1, 2)], list(g.stations))[0] is None, "two of five pictures fit in four ways"
    assert "fit in" in joined.match([k for k in kfs if k.id in (1, 2)], list(g.stations))[2]
    other = Map("map-d", (0.0, 0.0, 0.0), A_PLACES, 7_000_000 * S)
    assert joined.match([kf for kf, _ in other.keyframes], list(g.stations)) == (None, 0, "")
    untimed = [pb.Station(id=s.id, keyframe_ids=s.keyframe_ids, pose=s.pose) for s in g.stations]
    assert joined.match(kfs, untimed) == (None, 0, "")


def test_keyframes_still_waiting_are_asked_under_their_new_ids(tmp_path):
    """The rover serves the pictures of the map it is on, by id: after the join B's id 7 is A's picture."""
    lab = make(tmp_path)
    a, b = two_maps()
    label(lab, a, [CHAIR])
    label(lab, b, [CHAIR], only=lambda kf: kf.id < 10)
    for kf, _ in b.keyframes:
        if kf.id >= 10:
            lab.submit("rover", kf)
    views = sum(kf.id >= 10 and kf.station_id == VIEW_STATION for kf, _ in b.keyframes)
    j, g = join("j", (0.0, 0.0, 0.0), a, b)
    on(lab, g)
    want = {kf.id: kf for kf, _ in j.keyframes}
    offset = 1 + max(kf.id for kf, _ in a.keyframes)
    queued = [kf for _, kf, _ in lab._queue]
    assert [kf.id for kf in queued] == [kf.id + offset for kf, _ in b.keyframes if kf.id >= 10 and kf.station_id != VIEW_STATION]
    for kf in queued:
        assert kf.map_id == "j" and kf.image_url.endswith(f"/{kf.id}.jpg") and kf.station_id == want[kf.id].station_id
        assert kf.pose.x_m == pytest.approx(want[kf.id].pose.x_m, abs=1e-5)
    assert views and lab.status()["counts"]["dropped_not_in_join"] == views


def test_the_occupancy_a_keyframe_was_checked_against_is_looked_at_where_it_was_drawn(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps(drift=(0.0, 0.0, 0.0))
    label(lab, a, [])
    # B's own grid: a wall right in front of B's first station, so its keyframe 2 (pan 0) cannot have seen past it
    cells = np.zeros((200, 200), bool)
    pose = b.keyframes[2][0].pose
    for k in range(-20, 21):
        x = pose.x_m + 0.5 * math.cos(pose.yaw_rad) - 0.02 * k * math.sin(pose.yaw_rad)
        y = pose.y_m + 0.5 * math.sin(pose.yaw_rad) + 0.02 * k * math.cos(pose.yaw_rad)
        cells[int(math.floor(y / 0.05)) + 100, int(math.floor(x / 0.05)) + 100] = True
    occ = placement.OccupancyView(cells, -100, -100, 0.05)
    rb = label(lab, b, [CHAIR])
    rows = joined.read_rows(tmp_path / "map-b", "keyframes.jsonl")
    rows[2]["occ"] = rb.history._occupancy(occ)
    (tmp_path / "map-b" / "keyframes.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    rb = on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    row = next(r for r in joined.read_rows(rb.history.dir, "keyframes.jsonl") if r["block"] == ["map-b"] and "occ_at" in r)
    (_, kf), = joined.with_keyframes([row])
    sees = rb.history._visible(row, kf, CAM, rb.history._occ(row["occ"], {}))
    free = rb.history._visible(dict(row, occ=None), kf, CAM, None)
    px, py, yaw = kf.pose.x_m, kf.pose.y_m, kf.pose.yaw_rad

    def ahead(r):
        return type("T", (), dict(x_m=px + r * math.cos(yaw), y_m=py + r * math.sin(yaw), depth_m=0.1))
    assert free(ahead(1.5)) and not sees(ahead(1.5)) and sees(ahead(0.4))


def test_a_second_map_does_not_start_where_the_first_one_ended():
    st = merge.Store("j")
    st.note_pose(1, 0.0, 0.0)
    st.note_pose(2, 1.0, 0.0)
    st.note_pose(3, 1.0, 1.0, gap=True)
    assert st.driven_clearance(0.5, 0.0) == 0.0 and st.driven_clearance(1.0, 0.5) == pytest.approx(0.5)


def test_the_logs_read_what_was_carried(tmp_path):
    """The carried lines are of the format the edit and split logs read (a line has more keys than they know)."""
    lab = make(tmp_path)
    a, b = two_maps()
    rb = label(lab, a, [CHAIR, PLANT])
    edit(lab, K.OBJECT_EDIT_COMBINE, sorted(rb.store.tracks), id_=101)
    label(lab, b, [])
    rb = on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    assert json.loads((rb.history.dir / "edits.jsonl").read_text().splitlines()[0])["from_map"] == "map-a"
    assert [e.edit_id for e in edits_mod.EditLog(rb.history.dir).edits] == [101] and splits_mod.SplitLog(rb.history.dir).splits == []


# --- the driven line ------------------------------------------------------------------------------------------------
def lines(directory, name="poses.jsonl"):
    return joined.read_rows(directory, name)


def at_their_stations(directory, g):
    """Every pose of a station's keyframe is where the station is; returns the poses by id."""
    where = {k: (s.pose.x_m, s.pose.y_m) for s in g.stations for k in s.keyframe_ids}
    poses = {p["id"]: p for p in lines(directory)}
    for k, p in poses.items():
        assert k not in where or (p["x"], p["y"]) == pytest.approx(where[k], abs=1e-6), f"pose {k} is another keyframe's"
    return poses


def test_the_line_of_one_map_does_not_run_into_the_next_ones(tmp_path):
    """A ends with two view keyframes that were never labelled: a join keeps no views, so the ids after A's last station are B's."""
    lab = make(tmp_path)
    a, b = two_maps(drift=(0.0, 0.0, 0.0))
    rb = label(lab, a, [])
    end = a.keyframes[-1][0]
    for i in (1, 2):
        rb.history.pose(end.id + i, end.pose.x_m + 0.05 * i, end.pose.y_m)
    label(lab, b, [])
    g = join("j", (0.0, 0.0, 0.0), a, b)[1]
    rb = on(lab, g)
    poses = at_their_stations(tmp_path / "j", g)
    first_of_b = end.id + 1
    assert set(poses) == {k.id for k, _ in a.keyframes} | {k.id + first_of_b for k, _ in b.keyframes}
    assert [i for i, p in poses.items() if p.get("gap")] == [0, first_of_b]
    middle = [(p + q) / 2 for p, q in zip(A_PLACES[-1][:2], B_PLACES[0][:2])]
    assert rb.store.driven_clearance(*middle) > 0.2, "no line from A's end to B's start"


def test_a_map_gone_on_with_after_the_join_does_not_stand_in_for_the_next_one(tmp_path):
    """What A got after the join has the ids the joined map gives to B's: B has no records here, and that is said."""
    lab = make(tmp_path)
    a, b = two_maps()
    label(lab, a, [CHAIR])
    more = Map("map-a", (0.0, 0.0, 0.0), B_PLACES, 5000 * S, kf0=1 + max(k.id for k, _ in a.keyframes), station0=4)
    label(lab, more, [CHAIR], only=lambda kf: kf.id < 30)
    g = join("j", (0.0, 0.0, 0.0), a, b)[1]
    on(lab, g)
    at_their_stations(tmp_path / "j", g)
    assert "4 of its 8 stations (4 to 7) have no keyframe the labeller knows" in notes(lab)[-1]


def test_a_map_gone_on_with_right_after_the_last_stop_of_the_join(tmp_path):
    """A gone on with a minute after B's last stop, for twice its length: A's later stations fall at B's last one by their time, and
    one of them has its ids too. A is carried, without them."""
    lab = make(tmp_path)
    a, b = two_maps(drift=(0.0, 0.0, 0.0))
    label(lab, a, [CHAIR])
    last_stop = b.stations[-1][0].stamp_ns
    more = Map("map-a", (0.0, 0.0, 0.0), CHAIR_2_PLACES + CHAIR_2_PLACES + B_PLACES[:3], last_stop + 60 * S,
               kf0=1 + max(k.id for k, _ in a.keyframes), station0=4)
    label(lab, more, [CHAIR_2])
    label(lab, b, [CHAIR])
    j, g = join("j", (0.0, 0.0, 0.0), a, b)
    rb = on(lab, g)
    assert "not placed" not in notes(lab)[-1]
    at_their_stations(tmp_path / "j", g)
    here = {kf.id: kf.capture_ns for kf, _ in j.keyframes}
    kept = {kf.id: kf.capture_ns for _, kf in joined.with_keyframes(lines(rb.history.dir, "keyframes.jsonl")) if kf.station_id != VIEW_STATION}
    assert kept == here


def test_a_view_moves_with_the_station_it_was_taken_after(tmp_path):
    """A's last view has an id of its own (900000000) in the first join, far from A's: the second join moves it with A all the same."""
    lab = make(tmp_path)
    a, b = two_maps(drift=(0.0, 0.0, 0.0))
    rb = label(lab, a, [])
    end = a.keyframes[-1][0]
    view = pb.Keyframe()
    view.CopyFrom(end)
    view.id, view.station_id, view.capture_ns = end.id + 1, VIEW_STATION, end.capture_ns + 5 * S
    rb.history.pose(view.id, view.pose.x_m, view.pose.y_m)
    rb.history.record(view, CAM, [], view.capture_ns, None, False, "{}", "stub")
    label(lab, b, [])
    c = Map("map-c", (0.0, 0.0, 0.0), A_PLACES[:2], 400_000 * S)
    j, g = join("j", (0.0, 0.0, 0.0), a, b)
    on(lab, g)
    label(lab, c, [])
    g2 = join("j2", (0.0, 0.0, 0.0), j, c)[1]
    for s in g2.stations[4:8]:
        s.pose.x_m += 0.3                                          # the second solve moves B's part, not A's
    on(lab, g2)
    kf, = (k for _, k in joined.with_keyframes(lines(tmp_path / "j2", "keyframes.jsonl")) if k.capture_ns == view.capture_ns)
    pose, = (p for p in lines(tmp_path / "j2") if p["id"] == kf.id)
    assert kf.id >= joined.OWN_IDS
    for x, y in ((kf.pose.x_m, kf.pose.y_m), (pose["x"], pose["y"])):
        assert (x, y) == pytest.approx((end.pose.x_m, end.pose.y_m), abs=1e-5)


def test_the_poses_are_told_when_they_were(tmp_path):
    """`n`, the keyframes labelled before a pose was told: `label` tells of each just before it labels it, so in the joined map too
    it is the keyframe's place in the file, for the map's own keyframes as for those carried."""
    lab = make(tmp_path)
    a, b = two_maps()
    label(lab, a, [])
    label(lab, b, [])
    j, g = join("j", (0.0, 0.0, 0.0), a, b)
    label(lab, Map("j", (0.0, 0.0, 0.0), A_PLACES[:2], 300_000 * S, kf0=max(kf.id for kf, _ in j.keyframes) + 1, station0=8), [])
    on(lab, g)
    assert {p["id"]: p["n"] for p in lines(tmp_path / "j")} == {r["id"]: i for i, r in enumerate(lines(tmp_path / "j", "keyframes.jsonl"))}


def test_a_keyframe_still_waiting_is_on_the_driven_line(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps(drift=(0.0, 0.0, 0.0))
    label(lab, a, [])
    for kf, _ in b.keyframes:                                      # nothing of B is labelled yet
        lab.submit("rover", kf)
    g = join("j", (0.0, 0.0, 0.0), a, b)[1]
    rb = on(lab, g)
    poses = at_their_stations(tmp_path / "j", g)
    assert lab._queue and {kf.id for _, kf, _ in lab._queue} <= set(poses) == rb.store.posed
    assert "have no keyframe" not in notes(lab)[-1]


# --- object ids -----------------------------------------------------------------------------------------------------
def test_the_ids_of_the_second_map_go_above_the_first_ones_and_the_retired_ones_come_along(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps(b_places=CHAIR_2_PLACES)
    rb = label(lab, a, [CHAIR, PLANT])
    one, two = sorted(rb.store.tracks)
    kept, = edit(lab, K.OBJECT_EDIT_COMBINE, [one, two], id_=101)
    gone = one + two - kept
    assert rb.store.retired == {gone: kept}
    up = rb.store._next - 1
    rb = label(lab, b, [CHAIR_2])
    in_b, = rb.store.tracks
    rb.store.retired[in_b + 7] = in_b                              # (an id B retired at some time)
    rb.store._next = in_b + 8
    rb.save_ids()
    rb = on(lab, join("j", (0.0, 0.0, 0.0), a, b)[1])
    assert set(rb.store.tracks) == {kept, in_b + up}
    assert [t.id for t in near(rb, *CHAIR_2[1:])] == [in_b + up]
    assert rb.store.retired == {gone: kept, in_b + 7 + up: in_b + up} and rb.store._next == up + in_b + 8
    assert rb.history.read_ids()[2] == rb.store.retired


# --- which maps, when most of one is not in the graph ---------------------------------------------------------------
def test_a_map_that_is_mostly_not_in_the_graph_is_not_taken_for_a_part_of_it():
    a, b = two_maps()
    g = join("j", (0.0, 0.0, 0.0), a, b)[1]
    # another map whose last three stops, whose last one, or whose first one, is at the time of one of the graph's
    long = Map("map-d", (0.0, 0.0, 0.0), A_PLACES + B_PLACES + A_PLACES[:1], 1000 * S - 6 * 40 * S)
    assert joined.match([kf for kf, _ in long.keyframes], list(g.stations)) == (None, 15, "only 15 of its 45 keyframes fit")
    ends = Map("map-e", (0.0, 0.0, 0.0), A_PLACES, 1000 * S - 3 * 40 * S)
    assert joined.match([kf for kf, _ in ends.keyframes], list(g.stations)) == (None, 5, "only 5 of its 20 keyframes fit")
    starts = Map("map-f", (0.0, 0.0, 0.0), A_PLACES, b.stations[-1][0].stamp_ns)
    assert joined.match([kf for kf, _ in starts.keyframes], list(g.stations)) == (None, 5, "only 5 of its 20 keyframes fit")


# --- a carrying that is cut short -----------------------------------------------------------------------------------
@pytest.mark.parametrize("restarted", [False, True])
@pytest.mark.parametrize("cut, with_edits", [
    *((f, True) for f in ("keyframes.jsonl", "edits.jsonl", "splits.jsonl", "ids.json", "joined.json", "poses.jsonl")),
    *((f, False) for f in ("keyframes.jsonl", "ids.json", "joined.json", "poses.jsonl"))])
def test_a_carrying_cut_short_is_finished_with_the_next_graph(tmp_path, monkeypatch, cut, with_edits, restarted):
    def maps(root):
        root.mkdir()
        lab = make(root)
        a, b = two_maps()
        rb = label(lab, a, [CHAIR, PLANT])
        if with_edits:
            edit(lab, K.OBJECT_EDIT_COMBINE, sorted(rb.store.tracks), id_=101)
        rb = label(lab, b, [CHAIR, PLANT])
        if with_edits:
            t = min(rb.store.tracks.values(), key=lambda t: t.id)
            refs = sorted(t.refs)
            rb.splits.record({"reason": "same_keyframe", "keyframes": [refs[0][0]], "from": t.id, "ids": [t.id, 9], "groups": [refs[:2], refs[2:]]})
        j, g = join("j", (0.0, 0.0, 0.0), a, b)
        label(lab, Map("j", (0.0, 0.0, 0.0), A_PLACES[:1], 300_000 * S, kf0=max(kf.id for kf, _ in j.keyframes) + 1, station0=8), [CHAIR])
        return lab, g

    def result(lab):
        d = lab._robot("rover").history.dir
        doc, = lines(d, "joined.json")
        return ([{k: v for k, v in r.items() if k != "time_ns"} for n in ("keyframes.jsonl", "poses.jsonl", "splits.jsonl", "edits.jsonl")
                 for r in lines(d, n)], doc["sources"], doc["stations_without_records"],
                {frozenset(t.refs) for t in lab._robot("rover").store.tracks.values()})

    whole, g = maps(tmp_path / "whole")
    on(whole, g)
    lab, g = maps(tmp_path / "cut")
    replace = joined.os.replace

    def full(src, dst):
        if str(dst).endswith(f"/cut/j/{cut}"):
            raise OSError(28, "No space left on device")
        replace(src, dst)
    with monkeypatch.context() as m:
        m.setattr(joined.os, "replace", full)
        for _ in range(2):                                         # (a lasting error: once for each graph)
            with pytest.raises(OSError):
                on(lab, g)
    if restarted:
        lab = make(tmp_path / "cut")
    on(lab, g)
    assert result(lab) == result(whole)
    assert notes(lab) == notes(whole)
    on(lab, g)
    assert len(notes(lab)) == 1


def test_an_occupancy_grid_that_was_half_copied_is_copied_again(tmp_path, monkeypatch):
    lab = make(tmp_path)
    a, b = two_maps()
    rb = label(lab, a, [])
    name = rb.history._occupancy(placement.OccupancyView(np.ones((40, 40), bool), -20, -20, 0.05))
    rows = lines(tmp_path / "map-a", "keyframes.jsonl")
    rows[0]["occ"] = name
    (tmp_path / "map-a" / "keyframes.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    label(lab, b, [])
    g = join("j", (0.0, 0.0, 0.0), a, b)[1]

    def half(src, dst):
        dst.write_bytes(src.read_bytes()[:50])
        raise OSError(28, "No space left on device")
    with monkeypatch.context() as m:
        m.setattr(joined.shutil, "copyfile", half)
        with pytest.raises(OSError):
            on(lab, g)
    on(lab, g)
    assert (tmp_path / "j" / name).read_bytes() == (tmp_path / "map-a" / name).read_bytes()


# --- what comes while the graph waits -------------------------------------------------------------------------------
def test_an_edit_that_was_queued_before_the_graph_is_made_on_its_map_and_carried(tmp_path):
    lab = make(tmp_path)
    a, b = two_maps()
    label(lab, a, [])
    rb = label(lab, b, [CHAIR, PLANT])
    lab._on_edit_msg("robo/robot/rover/map/object_edit", pb.ObjectEdit(map_id="map-b", sender="console test", edit_id=7,
                                                                      kind=K.OBJECT_EDIT_COMBINE, object_ids=sorted(rb.store.tracks)))
    lab._on_stations_msg("robo/robot/rover/map/stations", join("j", (0.0, 0.0, 0.0), a, b)[1])
    worker = threading.Thread(target=lab._work_loop, daemon=True)
    worker.start()
    deadline = time.monotonic() + 30
    while not lab.idle() and time.monotonic() < deadline:
        time.sleep(0.02)
    lab._stop.set()
    worker.join(timeout=10)
    ack, = lab.bus.of("object_edit_ack")
    rb = lab._robot("rover")
    assert ack.accepted and ack.map_id == "map-b", ack.detail
    assert rb.store.map_id == "j" and [e.edit_id for e in rb.edits.edits] == [7] and len(rb.store.tracks) == 1


@pytest.mark.parametrize("fails_first", [False, True])
def test_a_map_is_not_pruned_before_it_is_carried(tmp_path, monkeypatch, fails_first):
    """The joined map's first own keyframe comes while the graph waits for the worker: a new map, so the oldest would be removed."""
    lab = make(tmp_path)
    lab.s.history_max_maps = 3
    a, b = two_maps()
    c = Map("map-c", (0.0, 0.0, 0.0), A_PLACES, 50_000 * S)
    for m in (a, c, b):
        label(lab, m, [CHAIR])
    j, g = join("j", (0.0, 0.0, 0.0), a, b)
    if fails_first:
        with monkeypatch.context() as m:
            m.setattr(joined, "carry", lambda *a: (_ for _ in ()).throw(OSError(28, "No space left on device")))
            with pytest.raises(OSError):
                on(lab, g)
    else:
        lab._on_stations_msg("robo/robot/rover/map/stations", g)
    lab.submit("rover", Map("j", (0.0, 0.0, 0.0), A_PLACES[:1], 300_000 * S, kf0=60, station0=8).keyframes[0][0])
    assert {p.name for p in tmp_path.iterdir()} == {"map-a", "map-b", "map-c", "j"}
    on(lab, g)
    assert "objects carried from map-a" in notes(lab)[-1] and "and map-b" in notes(lab)[-1]
    kept = {p.name for p in tmp_path.iterdir()}
    assert "j" in kept and len(kept) == 3, "and then it is"
