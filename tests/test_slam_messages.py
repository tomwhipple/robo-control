"""A robot's own pose and map on the bus (docs/interfaces.md §9): the messages, their keys and delivery, the
splitting and re-assembling of maps, the fake publisher, recording and reading back."""
import threading
import time

import numpy as np
import pytest

import robo_v1_pb2 as pb
from robo import bus, slam
from robo.logger import reader
from robo.logger.recorder import Recorder
from robo.logger.synth import T0_NS, write_demo_session
from robo.testing.slam_fake import MAP_ID, FakeSlam
from robo.testing.wire import free_port

pytestmark = pytest.mark.timeout(60)
T0 = 1_800_000_000_000_000_000


def _samples() -> dict[str, object]:
    """One fully filled message of each kind, keyed by the topic it travels on."""
    pose = pb.Pose2D(x_m=1.25, y_m=-0.5, yaw_rad=-2.5)
    tiles = slam.tile_messages("m1", 7, 6, [(-1, 2, "occupancy", np.arange(-2048, 2048).reshape(64, 64) % 127 - 60)],
                               [slam.layer_spec("occupancy")], stamp_ns=T0)[0]
    return {
        "pose": pb.PoseEstimate(
            map_id="m1", map_revision=7, stamp_ns=T0, stamp_clock=pb.TIME_BASE_BOOT, map_pose=pose,
            odom_pose=pb.Pose2D(x_m=3, y_m=4, yaw_rad=0.5), covariance=[1, 0, 0, 0, 2, 0, 0, 0, 3],
            forward_mps=0.2, turn_radps=-0.4, surface_gains={"gain_left": 0.4, "deadband_v": 0.9},
            state=pb.POSE_STUCK, flags=["STUCK", "VISION_LOST"], sources=["wheels", "imu"]),
        "map/tiles": tiles,
        "map/stations": pb.MapStations(
            map_id="m1", revision=7, stamp_clock=pb.TIME_BASE_UTC, part=1, parts=1,
            stations=[pb.Station(id=3, pose=pose, stamp_ns=T0, keyframe_ids=[5, 6])],
            edges=[pb.StationEdge(from_id=2, to_id=3, kind="match", relative=pose, sigma_m=0.05)]),
        "map/keyframe": pb.Keyframe(
            map_id="m1", id=5, station_id=3, pose=pose, pan_rad=0.5, capture_ns=T0, capture_clock=pb.TIME_BASE_UTC,
            camera=pb.CameraModel(name="mast", width=640, height=480, fx=500, fy=501, cx=320, cy=240,
                                  distortion_model="plumb_bob", distortion=[0.1, 0.01], mount_x_m=0.06,
                                  mount_height_m=0.22, mount_pitch_rad=0.3),
            image_url="http://rover.local:8081/keyframes/5.jpg", map_revision=7),
        "map/objects": pb.MapObjects(
            map_id="m1", revision=7, labeller="qwen-vl", part=1, parts=1, stamp_clock=pb.TIME_BASE_UTC,
            objects=[pb.MapObject(id=1, label="chair", confidence=0.9, x_m=1, y_m=2, size_x_m=.4, size_y_m=.5,
                                  yaw_rad=.1, height_m=.8, keyframe_ids=[5], first_seen_ns=T0, last_seen_ns=T0 + 1)]),
    }


# -- keys and types ------------------------------------------------------------------------------------
def test_keys_and_types(monkeypatch):
    monkeypatch.setenv("ROBO_NS", "t42")
    keys = {"pose": bus.pose_key("rover"), "map/tiles": bus.map_tiles_key("rover"),
            "map/stations": bus.map_stations_key("rover"), "map/keyframe": bus.map_keyframe_key("rover"),
            "map/objects": bus.map_objects_key("rover")}
    for topic, key in keys.items():
        assert key == f"t42/robot/rover/{topic}" == bus.robot_key("rover", topic)
        assert bus.topic_of(key) == ("rover", topic)
        assert bus.message_type(key) is type(_samples()[topic])
        assert bus.MESSAGE_TYPES[topic] is type(_samples()[topic])


def test_delivery_never_blocks_the_publisher():
    assert "pose" in bus.BEST_EFFORT
    assert not {"map/tiles", "map/stations", "map/keyframe", "map/objects"} & bus.BEST_EFFORT   # reliable ...
    assert {"pose", "map/tiles", "map/stations", "map/keyframe", "map/objects"} <= bus.DROP_ON_CONGESTION  # ... never BLOCK
    assert not {"event", "cmd/stop", "cmd/home", "info", "control/state"} & bus.DROP_ON_CONGESTION  # the rest as before


def test_existing_messages_are_untouched():
    """Additive only: the fields of the first messages keep their numbers."""
    assert pb.Header.DESCRIPTOR.fields_by_name["source_time_ns"].number == 1
    assert pb.State.DESCRIPTOR.fields_by_name["at_home"].number == 11
    assert pb.State.DESCRIPTOR.fields_by_name["adapter_instance"].number == 12    # rover-bot#164: read by number in roverslam
    assert pb.State.DESCRIPTOR.fields_by_name["motion_commands"].number == 13
    assert pb.LabPose.DESCRIPTOR.fields_by_name["timestamp_source"].number == 18


# -- messages ------------------------------------------------------------------------------------------
@pytest.mark.parametrize("topic", list(_samples()))
def test_every_message_round_trips(topic):
    msg = _samples()[topic]
    assert type(msg)().FromString(msg.SerializeToString()) == msg
    assert msg.ByteSize() > 0 and hasattr(msg, "header")


def test_every_message_has_a_header_and_a_clock_for_its_stamps():
    for name in ("PoseEstimate", "MapTiles", "MapStations", "Keyframe", "MapObjects", "MapRequest"):
        assert "header" in getattr(pb, name).DESCRIPTOR.fields_by_name
    for name, stamp in (("PoseEstimate", "stamp_clock"), ("MapTiles", "stamp_clock"), ("MapStations", "stamp_clock"),
                        ("Keyframe", "capture_clock"), ("MapObjects", "stamp_clock")):
        assert stamp in getattr(pb, name).DESCRIPTOR.fields_by_name


# -- cells, tiles, splitting ---------------------------------------------------------------------------
@pytest.mark.parametrize("ctype,dtype", [(pb.CELL_INT8, "i1"), (pb.CELL_UINT8, "u1"), (pb.CELL_INT16, "<i2"),
                                         (pb.CELL_UINT16, "<u2"), (pb.CELL_FLOAT32, "<f4")])
@pytest.mark.parametrize("compression", [pb.TILE_NONE, pb.TILE_ZLIB])
def test_cells_round_trip_for_every_type(ctype, dtype, compression):
    spec = pb.LayerSpec(name="x", type=ctype)
    cells = (np.arange(64 * 64).reshape(64, 64) % 100 - 20).astype(dtype)
    got = slam.decode_cells(slam.encode_cells(cells, spec, compression), spec, compression, 64)
    assert got.dtype == np.dtype(dtype) and np.array_equal(got, cells)
    with pytest.raises(ValueError):
        slam.decode_cells(b"\0" * 10, spec, pb.TILE_NONE, 64)


def test_a_new_layer_needs_no_schema_change():
    spec = pb.LayerSpec(name="temperature", type=pb.CELL_FLOAT32, unit="C")
    cells = np.full((64, 64), 21.5, dtype="<f4")
    (m,) = slam.tile_messages("m", 1, 0, [(0, 0, "temperature", cells)], [spec], full=True)
    mirror = slam.MapMirror()
    assert mirror.apply(pb.MapTiles.FromString(m.SerializeToString()))
    arr, _, _ = mirror.physical("temperature")
    assert mirror.layers() == ["temperature"] and np.allclose(arr, 21.5)


def _noise_tiles(n: int):
    rng = np.random.default_rng(1)
    return [(i, 0, "occupancy", rng.integers(-127, 127, (64, 64)).astype("i1")) for i in range(n)]  # incompressible


def test_a_big_revision_is_split_into_parts_each_under_the_limit():
    msgs = slam.tile_messages("m", 5, 4, _noise_tiles(20), [slam.layer_spec("occupancy")])
    assert len(msgs) > 2 and [m.part for m in msgs] == list(range(1, len(msgs) + 1))
    assert all(m.parts == len(msgs) and m.revision == 5 and m.base_revision == 4 for m in msgs)
    assert all(m.ByteSize() <= slam.MAX_MESSAGE_BYTES for m in msgs)
    assert sum(len(m.tiles) for m in msgs) == 20


def test_mirror_follows_deltas_and_asks_after_a_gap():
    spec = [slam.layer_spec("occupancy")]
    t = lambda v: [(0, 0, "occupancy", np.full((64, 64), v, "i1"))]  # noqa: E731
    full = slam.tile_messages("m", 1, 0, t(5), spec, full=True)[0]
    d2 = slam.tile_messages("m", 2, 1, t(6), spec)[0]
    d3 = slam.tile_messages("m", 3, 2, t(7), spec)[0]
    mirror = slam.MapMirror()
    assert not mirror.apply(d2) and mirror.revision == 0         # a late subscriber: needs the whole map
    assert mirror.apply(full) and mirror.apply(d2) and mirror.revision == 2
    assert not mirror.apply(slam.tile_messages("m", 5, 4, t(9), spec)[0])   # 3 and 4 were lost
    assert mirror.revision == 2 and mirror.array("occupancy")[0][0, 0] == 6  # keeps what it had
    assert mirror.apply(d3) and mirror.array("occupancy")[0][0, 0] == 7
    assert not mirror.apply(slam.tile_messages("other", 4, 3, t(1), spec)[0])  # another map: a delta cannot apply
    assert mirror.apply(slam.tile_messages("other", 4, 0, t(1), spec, full=True)[0]) and mirror.map_id == "other"


def test_mirror_keeps_the_layers_a_full_answer_does_not_name():
    occ, stuck = slam.layer_spec("occupancy"), slam.layer_spec("stuck")
    both = slam.tile_messages("m", 1, 0, [(0, 0, "occupancy", np.full((64, 64), 5, "i1")),
                                           (0, 0, "stuck", np.full((64, 64), 1, "u1"))], [occ, stuck], full=True)[0]
    only_occ = slam.tile_messages("m", 3, 0, [(1, 0, "occupancy", np.full((64, 64), 7, "i1"))], [occ], full=True)[0]
    mirror = slam.MapMirror()
    assert mirror.apply(both) and mirror.apply(only_occ) and mirror.revision == 3
    assert mirror.layers() == ["occupancy", "stuck"]
    assert mirror.array("stuck")[0][0, 0] == 1                         # not named by the answer: kept
    assert mirror.array("occupancy")[1:] == (64, 0)                    # named: replaced, tile (0, 0) gone
    other = slam.tile_messages("n", 1, 0, [(0, 0, "occupancy", np.full((64, 64), 2, "i1"))], [occ], full=True)[0]
    assert mirror.apply(other) and mirror.layers() == ["occupancy"]   # another map keeps nothing of the old one


def test_mirror_waits_for_every_part_of_a_revision():
    spec = [slam.layer_spec("occupancy")]
    msgs = slam.tile_messages("m", 2, 0, _noise_tiles(12), spec, full=True)
    assert len(msgs) > 1
    mirror = slam.MapMirror()
    for m in msgs[:-1]:
        assert mirror.apply(m) and mirror.revision == 0 and not mirror.tiles
    assert mirror.apply(msgs[-1]) and mirror.revision == 2 and len(mirror.tiles) == 12


def test_negative_tiles_and_missing_tiles():
    spec = slam.layer_spec("occupancy")
    tile = np.full((64, 64), 3, "i1")
    (m,) = slam.tile_messages("m", 1, 0, [(-2, -1, "occupancy", tile), (1, 0, "occupancy", tile)], [spec], full=True)
    mirror = slam.MapMirror()
    mirror.apply(m)
    arr, x0, y0 = mirror.array("occupancy")
    assert (x0, y0) == (-128, -64) and arr.shape == (128, 256)
    assert arr[0, 0] == 3 and arr[0, 64] == 0 and arr[-1, -1] == 3     # the tile between, never reached, is unknown


def test_snapshot_parts_assemble_in_any_order_and_newer_revision_wins():
    objs = [pb.MapObject(id=i, label="x" * 200, keyframe_ids=list(range(50))) for i in range(300)]
    parts = slam.object_messages("m", 3, objs, "l", max_bytes=4096)
    assert len(parts) > 3 and all(p.ByteSize() <= 4096 for p in parts)
    asm = slam.SnapshotAssembler("objects")
    out = None
    for p in reversed(parts):
        assert out is None
        out = asm.add(p)
    assert [o.id for o in out.objects] == [o.id for o in sorted(objs, key=lambda o: o.id)][:len(out.objects)]
    assert len(out.objects) == 300 and out.parts == 1 and out.labeller == "l"
    assert asm.add(slam.object_messages("m", 4, objs[:1], "l")[0]).revision == 4
    # stations: stations and edges in separate parts
    st = [pb.Station(id=i, keyframe_ids=[i]) for i in range(2000)]
    ed = [pb.StationEdge(from_id=i, to_id=i + 1, kind="odometry") for i in range(1999)]
    sm = slam.station_messages("m", 1, st, ed, max_bytes=8192)
    assert all(m.ByteSize() <= 8192 for m in sm)
    got = None
    asm = slam.SnapshotAssembler("stations", "edges")
    for m in sm:
        got = asm.add(m)
    assert len(got.stations) == 2000 and len(got.edges) == 1999


# -- the fake publisher: sizes and rates the docs state ------------------------------------------------
def test_fake_publisher_stays_within_the_stated_sizes_and_rates():
    msgs = FakeSlam().messages(40, T0)
    by = {}
    for key, m, t in msgs:
        by.setdefault(bus.topic_of(key)[1], []).append((m, t))
    assert set(by) == {"pose", "map/tiles", "map/stations", "map/keyframe", "map/objects"}
    assert all(m.ByteSize() <= slam.MAX_MESSAGE_BYTES for ms in by.values() for m, _ in ms)
    assert max(m.ByteSize() for m, _ in by["pose"]) < 400
    assert len(by["pose"]) == pytest.approx(40 * slam.POSE_HZ, abs=2)
    tiles = [t for _, t in by["map/tiles"]]
    assert all(b - a >= 0.99e9 for a, b in zip(tiles, tiles[1:]))                  # at most one revision a second
    assert [m.base_revision for m, _ in by["map/tiles"][1:]] == [m.revision for m, _ in by["map/tiles"][:-1]]
    assert all(m.header.seq == i + 1 for i, (m, _) in enumerate(by["pose"]))        # a counter per key


def test_fake_map_rebuilds_exactly_in_a_mirror_and_late_join_uses_a_full_map():
    fake = FakeSlam()
    msgs = fake.messages(40, T0, full_period_s=15)
    tiles = [m for k, m, _ in msgs if isinstance(m, pb.MapTiles)]
    assert sum(m.full for m in tiles) >= 2
    always = slam.MapMirror()
    assert all(always.apply(m) for m in tiles)
    late = slam.MapMirror()                              # joins at the 10th message: ignores deltas until a full map
    results = [late.apply(m) for m in tiles[9:]]
    assert results[0] is False and late.revision == always.revision
    for layer in fake.specs:
        assert np.array_equal(late.array(layer)[0], always.array(layer)[0])
    assert always.tiles.keys() == fake.published.keys()           # exactly what the fake last sent, tile by tile
    assert all(np.array_equal(always.tiles[k], fake.published[k]) for k in fake.published)
    occ, _, _ = always.array("occupancy")
    assert (occ > 0).any() and (occ < 0).any()                  # walls seen, floor seen


# -- the bus: pub/sub, and the whole map by query ------------------------------------------------------
@pytest.fixture
def pair(monkeypatch):
    port = free_port()
    monkeypatch.setenv("ROBO_NS", f"t_slam{port}")
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
    a = bus.Bus()
    monkeypatch.delenv("ROBO_ZENOH_LISTEN")
    monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
    b = bus.Bus()
    yield a, b
    a.close()
    b.close()


def test_each_message_travels_on_its_key_with_its_type(pair):
    a, b = pair
    got: dict[str, object] = {}
    done = threading.Event()

    def on(key, msg):
        got[key] = msg
        if len(got) >= 5:
            done.set()

    b.subscribe(f"{bus.namespace()}/robot/rover/**", on)
    samples = _samples()
    keys = {t: bus.robot_key("rover", t) for t in samples}
    deadline = time.time() + 15
    while time.time() < deadline and not done.is_set():
        for t, m in samples.items():
            a.publish(keys[t], type(m).FromString(m.SerializeToString()))
        done.wait(0.2)
    assert done.is_set()
    for t, m in samples.items():
        sent = got[keys[t]]
        assert type(sent) is type(m) and sent.header.source_time_ns > 0 and sent.header.seq >= 1
        sent.ClearField("header")
        want = type(m).FromString(m.SerializeToString())
        want.ClearField("header")
        assert sent == want


def test_a_query_on_the_tiles_key_answers_with_the_whole_map(pair):
    a, b = pair
    fake = FakeSlam()
    msgs = [m for k, m, _ in fake.messages(30, T0) if isinstance(m, pb.MapTiles)]
    whole = slam.tile_messages(MAP_ID, msgs[-1].revision, 0,
                               [(tx, ty, n, c) for (n, tx, ty), c in _final_tiles(msgs).items()],
                               fake.specs.values(), full=True, max_bytes=1500)   # small parts: several replies
    assert len(whole) > 1
    seen = []
    key = bus.map_tiles_key("rover")
    a.serve(key, lambda req: (seen.append(req) or whole), pb.MapRequest)
    time.sleep(1.0)
    replies: list = []
    for _ in range(20):
        replies = b.request_all(key, pb.MapRequest(map_id=MAP_ID), pb.MapTiles, 3.0)
        if replies:
            break
        time.sleep(0.3)
    assert len(replies) == len(whole) and seen[0].map_id == MAP_ID
    mirror = slam.MapMirror()
    assert all(mirror.apply(r) for r in replies) and mirror.revision == whole[0].revision
    assert all(r.full and r.header.source_time_ns > 0 for r in replies)


def _body(m):
    c = type(m).FromString(m.SerializeToString())
    c.ClearField("header")
    return c.SerializeToString(deterministic=True)


def _final_tiles(msgs):
    m = slam.MapMirror()
    for x in msgs:
        m.apply(x)
    return m.tiles


# -- recording and reading back ------------------------------------------------------------------------
class _NullBus:
    def subscribe(self, *a, **k): ...
    def publish(self, *a, **k): ...


def test_a_pose_stream_alone_does_not_start_a_recording(tmp_path):
    rec = Recorder(_NullBus(), tmp_path, idle_s=1e6, preroll_s=0.0)
    for key, m, t in FakeSlam().messages(10, T0):
        rec._handle(key, m, t)
    assert rec._sess is None and not rec._recording and not list(tmp_path.iterdir())
    # driving does start one, and the pose stream is recorded from the pre-roll on
    rec = Recorder(_NullBus(), tmp_path, idle_s=1e6, preroll_s=60.0)
    msgs = FakeSlam().messages(10, T0)
    for key, m, t in msgs[:50]:
        rec._handle(key, m, t)
    assert rec._sess is None
    rec._handle(bus.robot_key("rover", "cmd/stop"), pb.Stop(sender_id="t"), T0 + 5_000_000_000)
    assert rec._recording and rec._sess["topics"][bus.robot_key("rover", "pose")] > 0
    rec._close_session()


def test_a_recorded_session_reads_back_every_slam_message_with_its_type(tmp_path):
    sess = write_demo_session(tmp_path, robot="rover", seconds=24, slam=True)
    recs = list(reader.iter_messages(sess))
    want = FakeSlam("rover").messages(24, T0_NS + 100_000_000, full_period_s=8, snapshot_period_s=8)
    for topic in ("pose", "map/tiles", "map/stations", "map/keyframe", "map/objects"):
        key = bus.robot_key("rover", topic)
        got = [r for r in recs if r.key == key]
        sent = [m for k, m, _ in want if k == key]
        assert len(got) == len(sent) > 0, topic
        assert all(type(r.message) is bus.message_type(key) and r.schema == "robo.v1." + type(r.message).__name__
                   for r in got)
        assert [_body(r.message) for r in got] == [_body(m) for m in sent]   # the synthetic session restamps headers
        assert all(r.publish_time == r.message.header.source_time_ns for r in got)
    mirror = slam.MapMirror()
    for r in recs:
        if isinstance(r.message, pb.MapTiles):
            mirror.apply(r.message)
    assert mirror.map_id == MAP_ID and mirror.revision > 1
    manifest = reader.read_manifest(sess)
    assert manifest["topics"][bus.robot_key("rover", "pose")] == len([1 for k, *_ in want if k.endswith("/pose")])
