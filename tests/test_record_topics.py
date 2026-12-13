"""A run's record on the bus (docs/interfaces.md §15): the keys, the messages and their delivery, the fields added to
Header, SessionState and VideoRecording, and the fake publisher's ring answering `rec/replay` within its limits
(robo/testing/record_fake.py, robo/record.py). The logger's side (holes, catching up) is tested where it is built."""
import threading
import time

import pytest

import robo_v1_pb2 as pb
from robo import bus, record, slam
from robo.testing.record_fake import (BOOT0_NS, KIND_IMU, KIND_STATE, RECORD_FORMAT, FakeRecord, Pacer, Ring,
                                      decode_records)
from robo.testing.wire import free_port

pytestmark = pytest.mark.timeout(60)
T0 = 1_800_000_000_000_000_000
STREAM = 1_800_000_000_000_000


# -- keys, types, delivery ---------------------------------------------------------------------------------------
def test_keys_types_and_delivery(monkeypatch):
    monkeypatch.setenv("ROBO_NS", "t42")
    keys = {"rec/events": (bus.rec_events_key("rover"), pb.RecordEvents),
            "rec/frames": (bus.rec_frames_key("rover"), pb.FrameIndex),
            "rec/table/odom": (bus.rec_table_key("rover", "odom"), pb.RecordRows),
            "rec/table/explore-trace": (bus.rec_table_key("rover", "explore-trace"), pb.RecordRows),
            "rec/run": (bus.rec_run_key("rover"), pb.RunRecord),
            "rec/status": (bus.rec_status_key("rover"), pb.RecordStatus),
            "rec/replay": (bus.rec_replay_key("rover"), pb.RecordRequest)}
    for topic, (key, cls) in keys.items():
        assert key == f"t42/robot/rover/{topic}" == bus.robot_key("rover", topic)
        assert bus.topic_of(key) == ("rover", topic)
        assert bus.message_type(key) is cls
    assert bus.session_hole_key() == "t42/session/hole" == bus.session_key("hole")
    assert bus.message_type(bus.session_hole_key()) is pb.RecordHole
    assert bus.message_type(bus.robot_key("rover", "rec/table/")) is None
    for bad in ("", "a/b", "*", "**"):
        with pytest.raises(ValueError):
            bus.rec_table_key("rover", bad)
    # Reliable, but never blocks the robot: what is dropped stays in its ring.
    for topic in ("rec/events", "rec/frames", "rec/run", "rec/status", "rec/table/odom", "rec/table/home-fixes"):
        assert bus.drop_on_congestion(topic) and topic not in bus.BEST_EFFORT
    assert not bus.drop_on_congestion("rec/replay") and not bus.drop_on_congestion("session/hole")
    assert not any(bus.drop_on_congestion(t) for t in ("event", "cmd/stop", "cmd/home", "info", "control/state"))
    assert all(bus.drop_on_congestion(t) for t in bus.DROP_ON_CONGESTION)


def test_existing_fields_keep_their_numbers_and_the_new_ones_follow():
    nums = lambda m: {f.name: f.number for f in m.DESCRIPTOR.fields}          # noqa: E731
    assert nums(pb.Header) == {"source_time_ns": 1, "synced": 2, "seq": 3, "sim_time_ns": 4, "stream": 5}
    session = nums(pb.SessionState)
    assert [session[n] for n in ("header", "recording", "session_id", "path", "idle_s", "messages", "bytes", "service",
                                 "host", "pid", "sessions_dir", "recovering", "holes")] == list(range(1, 14))
    video = nums(pb.VideoRecording)
    assert [video[n] for n in ("header", "session_id", "camera", "path", "frames_path", "start_ns", "end_ns", "frames",
                               "active", "format", "timestamp_source", "drops", "holes", "camera_stream")] == \
        list(range(1, 15))
    for m in (pb.RecordEvents, pb.FrameIndex, pb.RecordRows, pb.RunRecord, pb.RecordStatus, pb.RecordRequest,
              pb.RecordReply, pb.RecordHole):
        assert nums(m)["header"] == 1 and sorted(nums(m).values()) == list(range(1, len(nums(m)) + 1))


def test_a_reader_of_the_old_header_still_reads_a_new_one():
    """A message with Header.stream set parses where only the old fields are known (stream is an unknown field)."""
    new = pb.State(header=pb.Header(source_time_ns=T0, synced=True, seq=9, stream=STREAM), mode="IDLE")
    old_header = pb.Header(source_time_ns=T0, synced=True, seq=9)
    back = pb.State.FromString(new.SerializeToString())
    assert back.header.stream == STREAM and back.mode == "IDLE"
    back.header.ClearField("stream")
    assert back.header == old_header
    # And an old message, without the new fields, reads as stream 0: "no ring keeps it".
    assert pb.Header.FromString(old_header.SerializeToString()).stream == 0


# -- messages ----------------------------------------------------------------------------------------------------
def _samples() -> dict[str, object]:
    h = pb.Header(source_time_ns=T0, synced=True, seq=4, stream=STREAM)
    return {
        "RecordEvents": pb.RecordEvents(header=h, format=RECORD_FORMAT, count=2, records=b"\x01\x02" * 40,
                                        first_boot_ns=BOOT0_NS, last_boot_ns=BOOT0_NS + 99_000_000),
        "FrameIndex": pb.FrameIndex(header=h, camera="mast", camera_stream=STREAM + 3, seq=[10, 11],
                                    sensor_boot_ns=[BOOT0_NS, BOOT0_NS + 66_000_000],
                                    arrival_boot_ns=[BOOT0_NS + 40_000_000, BOOT0_NS + 106_000_000], size=[19_876, 31_000],
                                    crc32=[0xDEADBEEF, 1], pan_mrad=[-800, 785], flags=[1, 0]),
        "RecordRows": pb.RecordRows(header=h, table="odom", columns="a,b,c", rows=["1,2,3", "4,,6"],
                                    run_id="20261212-212816"),
        "RunRecord": pb.RunRecord(header=h, phase=pb.RUN_END, run_id="20261212-212816", kind="explore", map_id="m1",
                                  request_id=12, start_boot_ns=BOOT0_NS, start_utc_ns=T0, pre_ns=4_000_000_000,
                                  end_boot_ns=BOOT0_NS + 10**11, tail_ns=4_000_000_000, end_reason=pb.END_TIME_LIMIT,
                                  end_text="300 s", run=[pb.KeyValue(key="map", value="m1")],
                                  meta=[pb.KeyValue(key="preroll_s", value="4"), pb.KeyValue(key="", value="x")]),
        "RecordStatus": pb.RecordStatus(header=h, boot_ns=BOOT0_NS, run_id="20261212-212816", ring_bytes=6_000_000,
                                        ring_capacity=record.RING_BYTES, ring_seconds=179.9, replies=3,
                                        topics=[pb.RecordTopic(topic="rec/events", newest_seq=1800, oldest_seq=2,
                                                               oldest_ns=T0 - 10**11, run_first_seq=40)]),
        "RecordRequest": pb.RecordRequest(header=h, topic="map/keyframe", stream=STREAM, from_seq=5, to_seq=9,
                                          requester="mira logger 12345"),
        "RecordReply": pb.RecordReply(header=h, topic="map/keyframe", stream=STREAM, known_stream=True, oldest_seq=2,
                                      newest_seq=10, messages=[b"\x0a\x00", b""], more=True),
        "RecordHole": pb.RecordHole(header=h, session_id="20261213-010203-rover", key="robo/robot/rover/camera/mast",
                                    stream=STREAM, from_seq=5, to_seq=9, from_ns=T0, to_ns=T0 + 1, reason="no answer"),
        "SessionState": pb.SessionState(header=h, recording=True, session_id="s", messages=5, sessions_dir="/x",
                                        recovering=2, holes=1),
        "VideoRecording": pb.VideoRecording(header=h, camera="mast", frames=10, drops=1, camera_stream=STREAM,
                                            holes=[pb.SeqRange(from_seq=3, to_seq=4), pb.SeqRange(from_seq=9, to_seq=9)]),
    }


@pytest.mark.parametrize("name", list(_samples()))
def test_every_message_round_trips(name):
    msg = _samples()[name]
    back = type(msg).FromString(msg.SerializeToString())
    assert back == msg and back.header.stream == STREAM and back.ByteSize() > 0


# -- the fake publisher ------------------------------------------------------------------------------------------
def test_the_fake_numbers_every_message_and_stays_within_the_sizes_and_rates():
    fake = FakeRecord(run=(5.0, 25.0))
    msgs = fake.messages(30, T0)
    by_topic: dict[str, list] = {}
    for key, m, t in msgs:
        assert m.header.stream == fake.stream == record.stream_now(T0 + 100_000_000) and m.header.source_time_ns == t
        assert m.ByteSize() < slam.MAX_MESSAGE_BYTES
        assert type(m) is bus.message_type(key)
        by_topic.setdefault(bus.topic_of(key)[1], []).append(m)
    for topic, ms in by_topic.items():
        assert [m.header.seq for m in ms] == list(range(1, len(ms) + 1)), topic
    assert len(by_topic["rec/events"]) == 300 and len(by_topic["rec/status"]) == 30
    total = sum(m.ByteSize() for _, m, _ in msgs) / 30
    assert 15_000 < total < 32_000                         # about 24 KB/s
    recs = [r for m in by_topic["rec/events"] for r in decode_records(m.records)]
    assert sum(m.count for m in by_topic["rec/events"]) == len(recs) == 30 * (324 + 20 + 20)
    assert [r[0] for r in recs] == sorted(r[0] for r in recs)
    assert {KIND_IMU, KIND_STATE} <= {r[1] for r in recs}
    frames = by_topic["rec/frames"]
    assert sum(len(f.seq) for f in frames) == 450 and [s for f in frames for s in f.seq] == list(range(1, 451))
    runs = by_topic["rec/run"]
    assert [r.phase for r in runs] == [pb.RUN_START, pb.RUN_END] and runs[0].run_id == runs[1].run_id != ""
    assert runs[1].end_boot_ns - runs[1].start_boot_ns == 20 * 10**9 and runs[1].start_boot_ns == runs[0].start_boot_ns
    trace = by_topic["rec/table/explore-trace"]
    assert all(t.run_id == runs[0].run_id and t.columns for t in trace) and sum(len(t.rows) for t in trace) == 200
    during = [s for s in by_topic["rec/status"] if s.run_id]
    assert during and all(t.run_first_seq for s in during for t in s.topics if t.topic == "rec/events")
    first = {t.topic: t.run_first_seq for t in during[0].topics}
    assert first["rec/events"] == 10                      # the run began at 5 s (batch 50), its record 4 s earlier


def test_the_ring_answers_a_seq_range_exactly_as_published():
    fake = FakeRecord()
    sent = {m.header.seq: m.SerializeToString() for k, m, _ in fake.messages(30, T0)
            if bus.topic_of(k)[1] == "rec/events"}
    reply = fake.answer(pb.RecordRequest(topic="rec/events", stream=fake.stream, from_seq=10, to_seq=20))
    assert reply.known_stream and reply.oldest_seq == 1 and reply.newest_seq == 300 and not reply.more
    assert list(reply.messages) == [sent[s] for s in range(10, 21)]
    assert [pb.RecordEvents.FromString(m).header.seq for m in reply.messages] == list(range(10, 21))
    assert record.unfilled(pb.RecordRequest(topic="rec/events", stream=fake.stream, from_seq=10, to_seq=20), reply) == []
    # to_seq 0: up to the newest
    tail = fake.answer(pb.RecordRequest(topic="rec/events", stream=fake.stream, from_seq=295))
    assert [record.header_of(m).seq for m in tail.messages] == [295, 296, 297, 298, 299, 300]
    # a table, by its topic
    odom = fake.answer(pb.RecordRequest(topic="rec/table/odom", stream=fake.stream, from_seq=2, to_seq=3))
    assert [pb.RecordRows.FromString(m).table for m in odom.messages] == ["odom", "odom"]
    # nothing yet published, and a topic it never published: an empty reply, no hole
    future = pb.RecordRequest(topic="rec/events", stream=fake.stream, from_seq=301, to_seq=305)
    assert not fake.answer(future).messages and record.unfilled(future, fake.answer(future)) == []
    assert not fake.answer(pb.RecordRequest(topic="map/tiles", stream=fake.stream, from_seq=1)).messages


def test_a_range_older_than_the_ring_is_answered_with_the_explicit_hole():
    fake = FakeRecord(ring_s=5.0)                                  # 5 s of the 30 s
    fake.messages(30, T0)
    req = pb.RecordRequest(topic="rec/events", stream=fake.stream, from_seq=100, to_seq=280)
    reply = fake.answer(req)
    assert reply.oldest_seq == 250 and reply.newest_seq == 300
    assert [record.header_of(m).seq for m in reply.messages] == list(range(250, 281))
    assert record.unfilled(req, reply) == [(100, 249, record.OUT_OF_THE_RING)]
    hole = record.hole(bus.rec_events_key("rover"), req.stream, 100, 249, record.OUT_OF_THE_RING, session_id="s1",
                       from_ns=T0 + 99 * 10**8, to_ns=T0 + 250 * 10**8)
    assert pb.RecordHole.FromString(hole.SerializeToString()) == hole and hole.reason == "out of the ring"
    # all of it gone
    gone = pb.RecordRequest(topic="rec/events", stream=fake.stream, from_seq=1, to_seq=50)
    assert not fake.answer(gone).messages and record.unfilled(gone, fake.answer(gone)) == [(1, 50, "out of the ring")]
    # a stream the publisher no longer has (it restarted), and no answer at all
    old = pb.RecordRequest(topic="rec/events", stream=fake.stream - 1, from_seq=5, to_seq=9)
    restarted = fake.answer(old)
    assert not restarted.known_stream and not restarted.messages
    assert record.unfilled(old, restarted) == [(5, 9, "publisher restarted")]
    assert record.unfilled(old, None) == [(5, 9, "no answer")]


def test_the_ring_drops_the_oldest_when_full():
    ring = Ring(capacity=1000, seconds=1e6)
    for s in range(1, 31):
        ring.add("a" if s % 2 else "b", (s + 1) // 2, s, bytes(100))
    assert ring.bytes == 1000 and ring.oldest("a") == (11, 21) and ring.oldest("b") == (11, 22)
    assert [s for s, _ in ring.get("a", 1, 99)] == [11, 12, 13, 14, 15]
    with pytest.raises(ValueError):
        ring.add("a", 99, 40, b"x")                               # a publisher's seq never skips
    fake = FakeRecord(ring_bytes=200_000)
    fake.messages(30, T0)
    st = fake.status(0, 0)
    assert st.ring_bytes <= 200_000 and st.ring_capacity == 200_000 and 0 < st.ring_seconds < 30
    events = {t.topic: t for t in st.topics}["rec/events"]
    assert events.newest_seq == 300 and events.oldest_seq > 1


def test_a_reply_holds_at_most_256_KiB_and_more_asks_for_the_rest():
    fake = FakeRecord()
    sent = [m.SerializeToString() for k, m, _ in fake.messages(180, T0) if bus.topic_of(k)[1] == "rec/events"]
    assert sum(map(len, sent)) > 4 * record.REPLY_MAX_BYTES
    req = pb.RecordRequest(topic="rec/events", stream=fake.stream, from_seq=1, to_seq=len(sent))
    got, replies = [], 0
    while True:
        reply = fake.answer(req)
        replies += 1
        assert record.reply_bytes(reply) <= record.REPLY_MAX_BYTES
        got += reply.messages
        nxt = record.next_from(req, reply)
        if not nxt:
            assert not reply.more
            break
        assert reply.more and record.reply_bytes(reply) > record.REPLY_MAX_BYTES - 32 * 1024
        req.from_seq = nxt
    assert got == sent and replies >= 5


def test_replies_are_paced_to_2_MB_a_second_one_query_at_a_time():
    clock = [100.0]
    slept: list[float] = []

    def sleep(s):
        slept.append(s)
        clock[0] += s

    fake = FakeRecord(pacer=Pacer(clock=lambda: clock[0], sleep=sleep))
    fake.messages(180, T0)
    req = pb.RecordRequest(topic="rec/events", stream=fake.stream, from_seq=1)
    t0, sent_at, sizes = clock[0], [], []
    while True:
        reply = fake.serve_request(req)
        sent_at.append(clock[0])
        sizes.append(record.reply_bytes(reply))
        if not reply.more:
            break
        req.from_seq = record.next_from(req, reply)
    assert fake.replies == len(sizes) >= 5
    # Each reply waits until the ones before it went at 2 MB/s: by the time reply i goes, at least sizes[:i] / rate
    # has passed since the first.
    for i in range(len(sizes)):
        assert sent_at[i] - t0 >= sum(sizes[:i]) / record.REPLAY_BYTES_PER_S - 1e-9
    assert sum(slept) == pytest.approx(sum(sizes[:-1]) / record.REPLAY_BYTES_PER_S)

    # Two askers at once are answered one after the other.
    fake2 = FakeRecord()
    fake2.messages(20, T0)
    inside, most = [0], [0]
    lock = threading.Lock()
    real = fake2.answer

    def counting(r):
        with lock:
            inside[0] += 1
            most[0] = max(most[0], inside[0])
        time.sleep(0.05)
        with lock:
            inside[0] -= 1
        return real(r)

    fake2.answer = counting
    ask = pb.RecordRequest(topic="rec/events", stream=fake2.stream, from_seq=1, to_seq=3)
    threads = [threading.Thread(target=fake2.serve_request, args=(ask,)) for _ in range(4)]
    for th in threads:
        th.start()
    for th in threads:
        th.join()
    assert most[0] == 1 and fake2.replies == 4


def test_header_of_reads_any_ringed_message():
    for m in _samples().values():
        assert record.header_of(m.SerializeToString()) == m.header
    assert record.header_of(b"") == pb.Header()


# -- on the wire -------------------------------------------------------------------------------------------------
@pytest.fixture
def pair(monkeypatch):
    port = free_port()
    monkeypatch.setenv("ROBO_NS", f"t_rec{port}")
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
    a = bus.Bus()
    monkeypatch.delenv("ROBO_ZENOH_LISTEN")
    monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
    b = bus.Bus()
    yield a, b
    a.close()
    b.close()


def test_a_subscriber_that_missed_messages_gets_them_from_the_ring(pair):
    a, b = pair
    fake = FakeRecord(run=None)
    fake.serve(a)
    got: dict[str, list] = {}
    lock = threading.Lock()

    def on(key, msg):
        with lock:
            got.setdefault(bus.topic_of(key)[1], []).append(msg)

    b.subscribe(f"{bus.namespace()}/robot/rover/rec/**", on)
    time.sleep(1.0)                                                # the subscription reaches the publisher
    missed = range(5, 10)
    fake.publish_live(a, 1.5, skip=lambda k, m: bus.topic_of(k)[1] == "rec/events" and m.header.seq in missed)
    deadline = time.time() + 5
    while time.time() < deadline and len(got.get("rec/events", [])) < 10:
        time.sleep(0.05)
    with lock:
        live = [m.header.seq for m in got["rec/events"]]
        assert all(type(m) is pb.RecordRows for m in got.get("rec/table/odom", []))
    assert live[:4] == [1, 2, 3, 4] and not set(live) & set(missed) and live[4] == 10
    reply = None
    for _ in range(20):
        reply = b.request(bus.rec_replay_key("rover"),
                          pb.RecordRequest(topic="rec/events", stream=fake.stream, from_seq=5, to_seq=9,
                                           requester="test"), pb.RecordReply, 3.0)
        if reply is not None:
            break
        time.sleep(0.2)
    assert reply is not None and reply.known_stream and reply.header.source_time_ns > 0
    back = [pb.RecordEvents.FromString(m) for m in reply.messages]
    assert [m.header.seq for m in back] == list(missed) and all(m.header.stream == fake.stream for m in back)
    assert all(m.format == RECORD_FORMAT and m.count > 30 for m in back)
