"""The logger with a gap (docs/recording.md, "The logger with a gap", "A 10 s Wi-Fi gap"; docs/interfaces.md §15): it
tracks Header.stream and seq per key, asks rec/replay for what it missed, records it in order with its own times, and
marks what cannot be had as a RecordHole on session/hole and in the manifest. Against the fake robot's ring
(robo/testing/record_fake.py), directly and through a proxy that takes the link away for 10 s."""
import os
import socket
import threading
import time
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus, record
from robo.logger import catchup, reader
from robo.logger.catchup import CatchUp
from robo.logger.recorder import Recorder
from robo.testing.gap_proxy import GapProxy
from robo.testing.record_fake import FakeRecord
from robo.testing.wire import free_port

pytestmark = pytest.mark.timeout(120)
S = 1_800_000_000_000_000           # a stream
T0 = 1_800_000_000_000_000_000
NS = 1_000_000_000


# -- the bookkeeping, no bus -------------------------------------------------------------------------------------
def h(seq, stream=S, t=None):
    return pb.Header(stream=stream, seq=seq, source_time_ns=t if t is not None else T0 + seq * 100_000_000)


KEY = "robo/robot/rover/rec/events"


def test_a_seq_jump_opens_a_hole_a_reply_fills_it_and_a_repeat_is_dropped():
    c = CatchUp("test")
    assert [c.accept(KEY, h(s), T0) for s in (1, 2, 3)] == [True] * 3
    assert c.accept(KEY, h(8), T0) and c.recovering == 1
    (hole,) = c.open_holes()
    assert (hole.from_seq, hole.to_seq, hole.from_ns, hole.to_ns) == (4, 7, h(3).source_time_ns, h(8).source_time_ns)
    (ask,) = c.due(T0)
    assert ask.robot == "rover" and ask.request.topic == "rec/events" and ask.request.stream == S
    assert (ask.request.from_seq, ask.request.to_seq) == (4, 7) and c.due(T0) == []       # one query per robot
    for s in (4, 5, 6, 7):
        assert c.accept(KEY, h(s), T0, recovered=True)
    assert not c.accept(KEY, h(5), T0, recovered=True) and not c.accept(KEY, h(8), T0)    # already had
    reply = pb.RecordReply(topic="rec/events", stream=S, known_stream=True, oldest_seq=1, newest_seq=8)
    assert c.on_reply(ask, reply, T0) == [] and c.recovering == 0 and c.marked == []
    assert c.recovered == {"rover": 4}


def test_a_message_from_a_reply_that_the_ring_no_longer_has_is_marked_out_of_the_ring():
    c = CatchUp("test")
    c.reset("sess-1")
    c.accept(KEY, h(1), T0)
    c.accept(KEY, h(20), T0)
    (ask,) = c.due(T0)
    for s in range(12, 16):           # what the ring still has; `more`: the rest comes in the next reply
        c.accept(KEY, h(s), T0, recovered=True)
    reply = pb.RecordReply(topic="rec/events", stream=S, known_stream=True, oldest_seq=12, newest_seq=20, more=True)
    (marked,) = c.on_reply(ask, reply, T0)
    assert (marked.key, marked.stream, marked.from_seq, marked.to_seq, marked.reason, marked.session_id) == \
        (KEY, S, 2, 11, record.OUT_OF_THE_RING, "sess-1")
    assert marked.from_ns == h(1).source_time_ns
    (ask,) = c.due(T0)
    assert (ask.request.from_seq, ask.request.to_seq) == (16, 19)        # asked again at once from where it stopped
    for s in range(16, 20):
        c.accept(KEY, h(s), T0, recovered=True)
    assert c.on_reply(ask, pb.RecordReply(known_stream=True, oldest_seq=12, newest_seq=20), T0) == []
    assert c.recovering == 0 and len(c.marked) == 1


def test_a_restarted_publisher_and_no_answer_are_marked():
    c = CatchUp("test")
    c.accept(KEY, h(1), T0)
    c.accept(KEY, h(5), T0)
    (ask,) = c.due(T0)
    (m,) = c.on_reply(ask, pb.RecordReply(known_stream=False), T0)
    assert (m.from_seq, m.to_seq, m.reason) == (2, 4, record.PUBLISHER_RESTARTED)
    # Nobody answers: asked again after 1, 2, 4 and then every 10 s, and marked "no answer" after 180 s.
    c.accept(KEY, h(9), T0)
    t, asked = T0, []
    while not c.marked[1:]:
        for ask in c.due(t):
            asked.append((t - T0) / NS)
            c.on_reply(ask, None, t + int(catchup.REQUEST_TIMEOUT_S * NS))
        c.expire(t)
        t += NS // 10
        assert t - T0 < 300 * NS
    gaps = [round(b - a, 1) for a, b in zip(asked, asked[1:])]
    assert gaps[:4] == [4.0, 5.0, 7.0, 13.0] and set(gaps[4:]) == {13.0}
    assert (c.marked[1].from_seq, c.marked[1].to_seq, c.marked[1].reason) == (6, 8, record.NO_ANSWER)
    assert (t - T0) / NS >= catchup.GIVE_UP_S


def test_a_paused_logger_has_no_hole_and_a_session_end_marks_what_is_open():
    c = CatchUp("test")
    c.accept(KEY, h(1), T0)
    c.accept(KEY, h(2), T0)
    c.new_segment()                        # what the paused logger did not write is the gate, not a hole
    assert c.accept(KEY, h(40), T0) and c.recovering == 0
    assert not c.accept(KEY, h(2), T0)
    c.accept(KEY, h(45), T0)
    (m,) = c.give_up()
    assert (m.from_seq, m.to_seq, m.reason) == (41, 44, record.NO_ANSWER) and c.recovering == 0


def status(newest: dict, run_first: dict | None = None, run_id="20261213-101010"):
    return pb.RecordStatus(header=pb.Header(stream=S, seq=1), run_id=run_id if run_first else "", topics=[
        pb.RecordTopic(topic=t, newest_seq=n, oldest_seq=1, run_first_seq=(run_first or {}).get(t, 0))
        for t, n in newest.items()])


def test_a_late_joiner_asks_back_to_the_runs_first_message_and_for_a_key_it_never_saw():
    c = CatchUp("test")
    c.accept(KEY, h(50), T0)
    c.on_status("rover", status({"rec/events": 52, "rec/run": 1}, {"rec/events": 11, "rec/run": 1}), T0)
    holes = sorted((x.key, x.from_seq, x.to_seq) for x in c.open_holes())
    assert holes == [(KEY, 11, 49), ("robo/robot/rover/rec/run", 1, 1)]
    # Without a run on, the record starts where the logger's own pre-roll does.
    c2 = CatchUp("test")
    c2.accept(KEY, h(50), T0)
    c2.on_status("rover", status({"rec/events": 50}), T0)
    assert c2.open_holes() == []


def test_a_status_ahead_of_what_arrived_is_a_tail_gap_after_a_second():
    c = CatchUp("test")
    c.accept(KEY, h(1), T0)
    c.on_status("rover", status({"rec/events": 3}), T0)
    c.accept(KEY, h(2), T0)
    c.check_tails(T0 + NS // 2)
    assert c.open_holes() == []
    c.check_tails(T0 + NS)
    (hole,) = c.open_holes()
    assert (hole.from_seq, hole.to_seq) == (3, 3)
    assert c.accept(KEY, h(3), T0) and c.recovering == 0 and c.accept(KEY, h(4), T0)


def test_a_new_stream_while_recording_is_a_publisher_restart_with_its_own_numbers():
    c = CatchUp("test")
    c.accept(KEY, h(1), T0)
    c.accept(KEY, h(7, stream=S + 5), T0)
    (hole,) = c.open_holes()
    assert (hole.stream, hole.from_seq, hole.to_seq) == (S + 5, 1, 6)


# -- on the wire: the recorder and the fake's ring ---------------------------------------------------------------
class Net:
    """The fake robot's peer listens; the logger's connects to it, directly or through a GapProxy."""

    def __init__(self, monkeypatch, proxy: bool = False):
        self.ns = f"t_cu_{os.getpid()}_{time.monotonic_ns() % 10**6}"
        port = free_port()
        monkeypatch.setenv("ROBO_NS", self.ns)
        monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
        monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
        self.pub = bus.Bus()
        monkeypatch.delenv("ROBO_ZENOH_LISTEN")
        self.proxy = GapProxy(port) if proxy else None
        monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{self.proxy.port if proxy else port}")
        self.logbus = bus.Bus()
        self.holes: list[pb.RecordHole] = []
        self.logbus.subscribe(bus.session_hole_key(), lambda k, m: self.holes.append(m), pb.RecordHole)

    def close(self):
        self.logbus.close()
        if self.proxy:
            self.proxy.close()
        self.pub.close()


@pytest.fixture
def net(monkeypatch):
    n = Net(monkeypatch)
    yield n
    n.close()


@pytest.fixture
def pnet(monkeypatch):
    n = Net(monkeypatch, proxy=True)
    yield n
    n.close()


def start_logger(net, tmp_path, start=True, **kw) -> Recorder:
    rec = Recorder(net.logbus, tmp_path, idle_s=120.0, preroll_s=5.0, **kw)
    if start:
        rec.start()
        ready = threading.Event()
        net.logbus.subscribe(f"{net.ns}/warmup", lambda k, m: ready.set())
        for _ in range(100):
            net.pub.publish(f"{net.ns}/warmup", pb.Note())
            if ready.wait(0.1):
                break
        else:
            raise AssertionError("logger never connected")
    return rec


def settle(rec: Recorder, fake: FakeRecord, pub: bus.Bus, timeout=30.0) -> None:
    """Until the logger has caught up with everything the fake published, or has marked it. Meanwhile the fake goes on
    announcing its rec/status every second on `pub`, as a robot does: rec/* is dropped on congestion, and a logger
    that lost the last messages of publish_live and its last rec/status (a link busy with replies through the gap
    proxy) would otherwise never hear of them (robo-control#192). On a timeout it says what is behind."""
    end = time.monotonic() + timeout
    next_status = time.monotonic() + 1.0
    tops: dict[str, int] = {}
    while time.monotonic() < end:
        try:
            tops = {k[0]: t.top for k, t in list(rec.catchup.tracks.items()) if k[1] == fake.stream}
        except RuntimeError:          # the writer changed the tracks meanwhile
            continue
        if rec.catchup.recovering == 0 and all(tops.get(fake.key(tp), 0) >= n for tp, n in fake.seq.items()):
            return
        if time.monotonic() >= next_status:
            next_status += 1.0
            fake.announce(pub)
        time.sleep(0.1)
    behind = {tp: (tops.get(fake.key(tp), 0), n) for tp, n in fake.seq.items() if tops.get(fake.key(tp), 0) < n}
    raise AssertionError(f"not caught up in {timeout:g} s: recovering {rec.catchup.recovering}, queries in flight to "
                         f"{sorted(rec.catchup.in_flight)}, behind (top, published) {behind}, "
                         f"open holes {rec.catchup.open_holes()}")


def session(tmp_path: Path) -> Path:
    (d,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    return d


def record_of(d: Path, fake: FakeRecord) -> dict[str, list[tuple[int, bytes, int]]]:
    """Per topic of the fake: (seq, message bytes, publish_time) as recorded, in recorded order."""
    out: dict[str, list] = {}
    for r in reader.iter_messages(d):
        rid, topic = bus.topic_of(r.key)
        if rid == "rover" and topic in fake.seq:
            assert r.message.header.stream == fake.stream
            out.setdefault(topic, []).append((r.message.header.seq, r.message.SerializeToString(), r.publish_time))
    return out


def check_whole(d: Path, fake: FakeRecord, holes: list[dict]) -> None:
    """Every message the fake published is recorded exactly once, as published and at its own time, or is in a
    marked hole: nothing is silently missing."""
    got = record_of(d, fake)
    for topic, newest in fake.seq.items():
        seqs = sorted(s for s, _, _ in got.get(topic, []))
        assert len(seqs) == len(set(seqs)), f"{topic}: a message recorded twice"
        marked = {s for x in holes if x["key"] == fake.key(topic) for s in range(x["from_seq"], x["to_seq"] + 1)}
        assert not marked & set(seqs), topic
        assert sorted(set(seqs) | marked) == list(range(1, newest + 1)), f"{topic}: {newest} published"
        held = dict(fake.ring.get(topic, 1, newest))
        for seq, data, pub in got.get(topic, []):
            if seq in held:
                assert data == held[seq], f"{topic} {seq} differs from what was published"
            assert pub == record.header_of(data).source_time_ns


def test_messages_missed_live_come_from_the_ring_in_place(net, tmp_path):
    fake = FakeRecord(run=(0.3, 2.5))
    fake.serve(net.pub)
    rec = start_logger(net, tmp_path)
    missed = set(range(10, 20))
    fake.publish_live(net.pub, 3.0, skip=lambda k, m: (bus.topic_of(k)[1] == "rec/events" and m.header.seq in missed)
                      or (bus.topic_of(k)[1] == "rec/table/odom" and m.header.seq == 2))
    settle(rec, fake, net.pub)
    rec.stop()
    d = session(tmp_path)
    m = reader.read_manifest(d)
    assert m["holes"] == [] and net.holes == []
    assert m["record"] == {"recovered": {"rover": 11}, "recovering": 0}
    check_whole(d, fake, [])
    (run,) = m["runs"]
    assert run["robot"] == "rover" and run["run_id"] and run["kind"] == "explore" and run["map_id"] == "room-1"
    assert not run["open"] and run["end_reason"] == "END_DONE" and run["pre_ns"] == run["tail_ns"] == 4 * NS
    assert abs(run["end_ns"] - run["start_ns"] - int(2.2 * NS)) < NS // 10


def test_the_last_messages_lost_on_the_way_come_from_the_ring_after_the_robots_next_status(net, tmp_path):
    """robo-control#192: rec/* is dropped on congestion, so the last messages of a burst and its last rec/status can be
    lost together. Nothing after them tells the logger; the robot's next rec/status does (a tail gap)."""
    fake = FakeRecord(run=(0.3, 60.0))
    fake.serve(net.pub)
    rec = start_logger(net, tmp_path)
    last = {"rec/events": 30, "rec/frames": 3, "rec/table/odom": 3, "rec/table/explore-trace": 3, "rec/status": 3}
    fake.publish_live(net.pub, 3.0, skip=lambda k, m: last.get(bus.topic_of(k)[1]) == m.header.seq)
    assert {tp: fake.seq[tp] for tp in last} == last             # each was the last of its topic
    settle(rec, fake, net.pub)
    rec.stop()
    d = session(tmp_path)
    m = reader.read_manifest(d)
    assert m["holes"] == [] and net.holes == []
    assert m["record"]["recovered"]["rover"] >= len(last)        # those five, and anything else lost on the way
    check_whole(d, fake, [])


def test_a_gap_older_than_the_ring_is_an_explicit_hole(net, tmp_path):
    fake = FakeRecord(run=(0.3, 60.0), ring_s=1.0)
    fake.serve(net.pub)
    rec = start_logger(net, tmp_path)
    states: list[pb.SessionState] = []
    net.pub.subscribe(bus.session_key("state"), lambda k, m: states.append(m), pb.SessionState)
    fake.publish_live(net.pub, 4.0, skip=lambda k, m: bus.topic_of(k)[1] == "rec/events" and 5 <= m.header.seq <= 30)
    settle(rec, fake, net.pub)
    time.sleep(1.5)                                             # a SessionState after the holes
    rec.stop()
    d = session(tmp_path)
    m = reader.read_manifest(d)
    assert m["holes"] and all(x["reason"] == record.OUT_OF_THE_RING and x["key"] == fake.key("rec/events")
                              and x["stream"] == fake.stream for x in m["holes"])
    assert min(x["from_seq"] for x in m["holes"]) == 5 and m["record"]["recovering"] == 0
    check_whole(d, fake, m["holes"])
    assert sorted((x.from_seq, x.to_seq) for x in net.holes) == sorted((x["from_seq"], x["to_seq"]) for x in m["holes"])
    assert any(s.holes == len(m["holes"]) and s.session_id == d.name for s in states)
    recorded_holes = [r for r in reader.iter_messages(d) if r.key == bus.session_hole_key()]
    assert len(recorded_holes) == len(m["holes"])               # each recorded with the session


def test_a_logger_joining_inside_a_run_asks_back_to_the_runs_first_message(net, tmp_path):
    fake = FakeRecord(run=(0.3, 60.0))
    fake.serve(net.pub)
    rec = start_logger(net, tmp_path, start=False)
    done = threading.Event()
    t = threading.Thread(target=lambda: (fake.publish_live(net.pub, 6.0), done.set()), daemon=True)
    t.start()
    time.sleep(3.0)                                             # the run started 2.7 s ago, its pre-roll before it
    rec.start()
    for _ in range(30):
        net.pub.publish(bus.session_key("note"), pb.Note(author="test", text="joined"))   # activity: recording starts
        if rec._recording:
            break
        time.sleep(0.1)
    done.wait(10)
    t.join(5)
    settle(rec, fake, net.pub)
    rec.stop()
    d = session(tmp_path)
    m = reader.read_manifest(d)
    assert m["holes"] == [] and m["record"]["recovered"]["rover"] > 20
    check_whole(d, fake, [])
    (run,) = m["runs"]
    assert run["run_id"] and run["open"] and run["start_ns"] > 0 and run["pre_ns"] == 4 * NS


# -- through the proxy: the 10 s Wi-Fi gap ------------------------------------------------------------------------
def test_the_proxy_refuses_a_connection_made_in_a_hold_without_park_and_forwards_after_it():
    srv = socket.create_server(("127.0.0.1", 0))
    stop = threading.Event()

    def echo():
        srv.settimeout(0.1)
        while not stop.is_set():
            try:
                c, _ = srv.accept()
            except socket.timeout:
                continue
            with c:
                c.sendall(c.recv(16))
    t = threading.Thread(target=echo, daemon=True)
    t.start()
    proxy = GapProxy(srv.getsockname()[1])
    try:
        proxy.hold(1.0, park=False)
        with socket.create_connection(("127.0.0.1", proxy.port), timeout=0.5) as c:
            assert c.recv(16) == b""                                     # closed at once, nothing parked
        assert proxy.refused == 1 and proxy.connections == 0
        time.sleep(1.1)
        with socket.create_connection(("127.0.0.1", proxy.port), timeout=2) as c:
            c.sendall(b"back")
            assert c.recv(16) == b"back"
        assert proxy.connections == 1
    finally:
        proxy.close()
        stop.set()
        t.join(2)
        srv.close()


@pytest.mark.parametrize("ring_s,whole", [(record.RING_S, True), (4.0, False)], ids=["ring-covers", "ring-short"])
def test_a_10_s_gap_leaves_no_hole_when_the_ring_covers_it(pnet, tmp_path, ring_s, whole):
    fake = FakeRecord(run=(0.3, 60.0), ring_s=ring_s)
    fake.serve(pnet.pub)
    rec = start_logger(pnet, tmp_path)
    # A try to reconnect during the gap is refused, not parked: a handshake parked for the whole 10 s lands on Zenoh's
    # 10 s open timeout and can leave a link that routes nothing (robo-control#192, robo/testing/gap_proxy.py).
    timer = threading.Timer(2.0, pnet.proxy.hold, args=(10.0, False))
    timer.start()
    fake.publish_live(pnet.pub, 15.0)
    timer.join()
    assert pnet.proxy.cuts == 1 and pnet.proxy.connections >= 2      # the link went and came back
    settle(rec, fake, pnet.pub, timeout=40)
    rec.stop()
    d = session(tmp_path)
    m = reader.read_manifest(d)
    if whole:
        assert m["holes"] == [] and pnet.holes == []
        assert m["record"]["recovered"]["rover"] > 80               # about 10 s of rec/events alone
    else:
        assert m["holes"] and {x["reason"] for x in m["holes"]} == {record.OUT_OF_THE_RING}
        assert m["record"]["recovered"]["rover"] > 0                # the part still in the ring came back
    check_whole(d, fake, m["holes"])


# -- a link that routes nothing (robo/logger/watchdog.py, robo-control#192 Next 2) --------------------------------
def test_a_deaf_link_keeps_both_peers_and_routes_nothing_until_the_session_is_reopened(pnet):
    """The gap proxy's deafen() makes the link Zenoh 1.10.2 can be left with after a reconnect race, every time: both
    sessions list each other as peers past the 10 s lease and nothing arrives. Bus.reopen clears it."""
    got: list[float] = []
    pnet.logbus.subscribe(f"{pnet.ns}/tick", lambda k, m: got.append(time.monotonic()), pb.Note)
    stop = threading.Event()

    def pump():
        while not stop.is_set():
            pnet.pub.publish(f"{pnet.ns}/tick", pb.Note(text="x"))
            stop.wait(0.1)
    t = threading.Thread(target=pump, daemon=True)
    t.start()
    try:
        for _ in range(50):
            if got:
                break
            time.sleep(0.1)
        assert got, "never linked"
        old = pnet.logbus.zid()
        assert pnet.proxy.deafen() == 1
        deaf_at = time.monotonic()
        time.sleep(13.0)                                            # past Zenoh's 10 s lease
        assert not [x for x in got if x > deaf_at + 0.5]            # nothing routed ...
        assert pnet.pub.zid() in pnet.logbus.peers() and old in pnet.pub.peers()     # ... and both still peers
        assert pnet.logbus.reopen() and pnet.logbus.reopened == 1 and pnet.logbus.zid() != old
        back = time.monotonic()
        for _ in range(100):
            if [x for x in got if x > back]:
                break
            time.sleep(0.1)
        assert [x for x in got if x > back], "nothing after the session was reopened"
        for _ in range(50):                                         # the old session is gone from the publisher's
            if old not in pnet.pub.peers():
                break
            time.sleep(0.1)
        assert old not in pnet.pub.peers() and pnet.logbus.zid() in pnet.pub.peers()
    finally:
        stop.set()
        t.join(2)


def test_a_deaf_link_is_reopened_by_the_logger_and_its_catch_up_leaves_no_hole(pnet, tmp_path, capsys):
    fake = FakeRecord(run=(0.3, 60.0))
    fake.serve(pnet.pub)
    rec = start_logger(pnet, tmp_path, deaf_after_s=3.0)
    timer = threading.Timer(2.0, pnet.proxy.deafen)
    timer.start()
    fake.publish_live(pnet.pub, 14.0)
    timer.join()
    assert pnet.proxy.deafened == 1
    settle(rec, fake, pnet.pub, timeout=40)
    rec.stop()
    assert rec.watchdog.resets == 1 and pnet.logbus.reopened == 1
    err = capsys.readouterr().err
    assert "rover is still a Zenoh peer" in err and "the link routes nothing" in err and "reopening the bus" in err
    assert "rover heard again" in err
    d = session(tmp_path)
    m = reader.read_manifest(d)
    assert m["holes"] == [] and pnet.holes == []
    assert m["record"]["recovered"]["rover"] > 30                  # at least the 3 s of rec/events before the reset
    check_whole(d, fake, [])


def test_a_robot_that_is_gone_is_absent_and_the_logger_does_not_reset_for_it(pnet, tmp_path):
    fake = FakeRecord(run=(0.3, 60.0))
    rec = start_logger(pnet, tmp_path, deaf_after_s=2.0)
    fake.publish_live(pnet.pub, 2.0)
    assert rec.watchdog.robots["rover"].heard > 0
    pnet.proxy.hold(60.0, park=False)                               # its link closes and it does not come back
    time.sleep(8.0)                                                 # four times the bound
    assert pnet.logbus.peers() == set()
    assert rec.watchdog.resets == 0 and pnet.logbus.reopened == 0
    rec.stop()
