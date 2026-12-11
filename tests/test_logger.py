import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest
from mcap.reader import make_reader

import robo_v1_pb2 as pb
from robo import bus, clock
from robo.testing import procs
from robo.testing.wire import free_port
from robo.logger import reader
from robo.logger.recorder import Recorder

pytestmark = pytest.mark.timeout(60)
REPO = Path(__file__).resolve().parents[1]


class Net:
    """An isolated bus: a publisher peer that listens, and a second peer for the logger."""

    def __init__(self, monkeypatch, ns: str):
        self.ns = ns
        self.port = free_port()
        monkeypatch.setenv("ROBO_NS", ns)
        monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
        monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{self.port}")
        self.pub = bus.Bus()
        monkeypatch.delenv("ROBO_ZENOH_LISTEN")
        monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{self.port}")
        self.logbus = bus.Bus()
        self.env = {**os.environ, "ROBO_NS": ns, "ROBO_ZENOH_SCOUTING": "0",
                    "ROBO_ZENOH_CONNECT": f"tcp/127.0.0.1:{self.port}", "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
        self.env.pop("ROBO_ZENOH_LISTEN", None)
        self.published: list[tuple[str, bytes]] = []
        self.states: list[pb.SessionState] = []
        self.pub.subscribe(f"{ns}/session/state", lambda k, m: self.states.append(m))

    def key(self, rid: str, topic: str) -> str:
        return f"{self.ns}/robot/{rid}/{topic}"

    def send(self, key: str, msg) -> None:
        self.pub.publish(key, msg)
        self.published.append((key, msg.SerializeToString()))

    def warm_up(self, rec_ready) -> None:
        for _ in range(100):
            self.pub.publish(f"{self.ns}/warmup", pb.Note())
            if rec_ready():
                return
            time.sleep(0.1)
        raise AssertionError("logger never connected")

    def close(self):
        self.logbus.close(); self.pub.close()


@pytest.fixture
def net(monkeypatch):
    n = Net(monkeypatch, f"t_log_{os.getpid()}_{time.monotonic_ns() % 10**6}")
    yield n
    n.close()


def make_recorder(net, tmp_path, idle_s=2.0, preroll_s=1.0, **kw) -> Recorder:
    rec = Recorder(net.logbus, tmp_path, idle_s=idle_s, preroll_s=preroll_s, **kw)
    rec.start()
    ready = threading.Event()
    net.logbus.subscribe(f"{net.ns}/warmup", lambda k, m: ready.set())
    net.warm_up(ready.is_set)
    return rec


def session_dirs(path: Path) -> list[Path]:
    return sorted(p for p in path.iterdir() if p.is_dir())


def recorded(path: Path, drop_own=True):
    out = []
    for r in reader.iter_messages(path):
        if r.key.endswith("/warmup") or (drop_own and r.key.endswith("/session/state")) \
                or bus.host_of_clock_topic(bus.topic_of(r.key)[1]):     # each publishing host's clock report
            continue
        out.append(r)
    return out


def idle_state(seq_hint=0):
    return pb.State(mode="IDLE", pack_v=11.1)


def test_idle_writes_nothing(net, tmp_path):
    rec = make_recorder(net, tmp_path)
    for _ in range(15):
        net.send(net.key("r1", "state"), idle_state())
        net.send(net.key("r1", "info"), pb.Info(robot_id="r1"))
        net.send(net.key("r1", "cmd/intent"), pb.Intent(controller_id="c", channels={"linear": 0.0}))
        time.sleep(0.1)
    rec.stop()
    assert session_dirs(tmp_path) == []
    assert net.states and not any(s.recording for s in net.states)


def rover_at_rest(mode: str, pan: float) -> pb.State:
    """What roverd publishes for a linked rover nobody drives: the pan servo is `active` whenever the link is up."""
    return pb.State(mode=mode, pack_v=10.2, actuators=[
        pb.Actuator(name="left_wheel"), pb.Actuator(name="right_wheel"),
        pb.Actuator(name="pan", commanded=pan, applied=pan, active=True)])


@pytest.mark.parametrize("mode", ["IDLE", "LOW_PACK", "NO_LINK"])
def test_a_robot_at_rest_is_not_activity_until_an_actuator_moves(net, tmp_path, mode):
    rec = make_recorder(net, tmp_path)
    for _ in range(15):
        net.send(net.key("rover", "state"), rover_at_rest(mode, 30.0))
        time.sleep(0.05)
    time.sleep(0.3)
    assert session_dirs(tmp_path) == []  # an always-on logger must not record a parked robot all day
    for pan in (31.0, 33.0, 35.0):
        net.send(net.key("rover", "state"), rover_at_rest(mode, pan))
        time.sleep(0.05)
    time.sleep(0.5)
    rec.stop()
    (d,) = session_dirs(tmp_path)
    assert [r.message.actuators[2].applied for r in recorded(d) if r.key.endswith("/state")][-3:] == [31.0, 33.0, 35.0]


def test_a_rover_creeping_at_the_range_cap_is_activity(net, tmp_path):
    """MOVING with SLOWED and wheels holding steady at the cap: the rover is driving, not at rest."""
    rec = make_recorder(net, tmp_path)
    for _ in range(15):
        net.send(net.key("rover", "state"), pb.State(
            mode="MOVING", pack_v=10.2, flags=["MOVING", "SLOWED"], actuators=[
                pb.Actuator(name="left_wheel", commanded=150, applied=60),
                pb.Actuator(name="right_wheel", commanded=150, applied=60)]))
        time.sleep(0.05)
    time.sleep(0.3)
    rec.stop()
    assert len(session_dirs(tmp_path)) == 1, "a rover creeping along must be recorded"


def test_activity_starts_recording_with_preroll(net, tmp_path):
    rec = make_recorder(net, tmp_path, preroll_s=1.0)
    for i in range(10):
        net.send(net.key("r1", "state"), pb.State(mode="IDLE", pack_v=float(i)))
        time.sleep(0.2)
    # states older than preroll_s must not be in the file; the last ~1 s must
    net.send(net.key("r1", "cmd/intent"), pb.Intent(controller_id="c", channels={"linear": 0.5}))
    time.sleep(0.5)
    rec.stop()
    (d,) = session_dirs(tmp_path)
    msgs = [r for r in recorded(d) if r.key.endswith("/state")]
    packs = [m.message.pack_v for m in msgs]
    assert 9.0 in packs and 6.0 in packs
    assert 0.0 not in packs and 4.0 not in packs
    assert [r.key.rsplit("/", 1)[-1] for r in recorded(d)][-1] == "intent"
    seg = json.loads((d / "manifest.json").read_text())["segments"]
    assert len(seg) == 1 and seg[0]["start_ns"] <= msgs[0].log_time


def test_pause_after_idle_and_resume_makes_second_segment(net, tmp_path):
    rec = make_recorder(net, tmp_path, idle_s=1.5, preroll_s=0.5)
    net.send(net.key("r1", "cmd/stop"), pb.Stop(sender_id="c"))
    time.sleep(0.3)
    net.send(net.key("r1", "state"), pb.State(mode="IDLE", pack_v=1.0))   # recorded: still within idle window
    time.sleep(2.6)
    assert net.states[-1].recording is False
    for i in range(5):  # paused: not written (preroll keeps only the last 0.5 s)
        net.send(net.key("r1", "state"), pb.State(mode="IDLE", pack_v=100.0 + i))
        time.sleep(0.25)
    net.send(net.key("r1", "event"), pb.Event(code="CMD_TIMEOUT", severity=pb.SEVERITY_INFO, text="x"))
    time.sleep(0.6)
    time.sleep(0.8)
    assert net.states[-1].recording is True
    rec.stop()
    (d,) = session_dirs(tmp_path)
    m = json.loads((d / "manifest.json").read_text())
    assert len(m["segments"]) == 2 and m["segments"][0]["end_ns"] < m["segments"][1]["start_ns"]
    packs = [r.message.pack_v for r in recorded(d) if r.key.endswith("/state")]
    assert 1.0 in packs and 104.0 in packs and 100.0 not in packs


def test_every_message_once_in_order_with_timestamps(net, tmp_path):
    rec = make_recorder(net, tmp_path, idle_s=30, preroll_s=1.0)
    t0 = time.time_ns()
    rid = "r1"
    net.send(net.key(rid, "info"), pb.Info(robot_id=rid, kind="diff_drive", firmware_version="1.2",
                                            description_commit="abc", simulated=True, cameras={"front": "http://x"}))
    net.send(net.key(rid, "control/request"), pb.ControlRequest(controller_id="c", role=pb.ROLE_HUMAN,
                                                                action=pb.ControlRequest.ACTION_TAKE, label="t"))
    net.send(net.key(rid, "control/state"), pb.ControlState(holder_id="c", holder_role=pb.ROLE_HUMAN))
    for i in range(30):
        net.send(net.key(rid, "cmd/intent"), pb.Intent(controller_id="c", channels={"linear": 0.1 * (i % 3 + 1)}))
        net.send(net.key(rid, "state"), pb.State(mode="MOVING", pack_v=11.0 + i / 100,
                                                  actuators=[pb.Actuator(name="left_wheel", commanded=1, applied=1, active=True)],
                                                  sensors=[pb.Sensor(name="range", value=90, valid=True)]))
        if i == 10:
            net.send(net.key(rid, "event"), pb.Event(severity=pb.SEVERITY_ERROR, code="E", text="boom"))
            net.send(f"{net.ns}/session/note", pb.Note(author="tw", text="hello"))
            net.send(net.key(rid, "cmd/stop"), pb.Stop(sender_id="c", reason="test"))
        time.sleep(0.01)
    net.send(f"{net.ns}/lab/tag7", pb.Note(text="x"))  # unknown key: raw bytes
    time.sleep(0.5)
    t1 = time.time_ns()
    rec.stop()
    (d,) = session_dirs(tmp_path)
    got = recorded(d)
    types = {type(r.message).__name__ for r in got}
    assert types >= {"Info", "ControlRequest", "ControlState", "Intent", "State", "Event", "Stop", "Note", "bytes"}
    want = [(k, b) for k, b in net.published]
    have = [(r.key, r.message if isinstance(r.message, bytes) else r.message.SerializeToString()) for r in got
            if not r.key.endswith("/session/state")]
    assert have == want
    logt = [r.log_time for r in got]
    assert logt == sorted(logt) and t0 <= logt[0] and logt[-1] <= t1
    for r in got:
        if not isinstance(r.message, bytes):
            assert r.publish_time == r.message.header.source_time_ns
            assert abs(r.publish_time - r.log_time) < 1e9
        else:
            assert r.publish_time == r.log_time


def test_mcap_is_self_describing_protobuf(net, tmp_path):
    rec = make_recorder(net, tmp_path)
    net.send(net.key("r1", "event"), pb.Event(code="X"))
    net.pub.publish(f"{net.ns}/lab/raw", pb.Note(text="r"))
    time.sleep(0.4)
    rec.stop()
    (d,) = session_dirs(tmp_path)
    with open(d / "bus.mcap", "rb") as f:
        summary = make_reader(f).get_summary()
    names = {s.name: s.encoding for s in summary.schemas.values()}
    assert names["robo.v1.Event"] == "protobuf"
    chans = {c.topic: c for c in summary.channels.values()}
    assert chans[net.key("r1", "event")].message_encoding == "protobuf"
    assert chans[f"{net.ns}/lab/raw"].schema_id == 0
    assert summary.statistics.message_count >= 2


def test_flight_records_are_recorded_whole_and_are_not_activity(net, tmp_path):
    """A robot's flight records (docs/interfaces.md §13) are recorded as FlightRecord, every byte of each datagram and
    the adapter's receive time as they were published; alone they never start a session (a benched robot's recorder
    sends idle samples for hours)."""
    rec = make_recorder(net, tmp_path, preroll_s=5.0)
    key = net.key("biped", "flight")
    datagrams = [bytes([i]) * (i + 1) + bytes(range(256))[: 3 * i] for i in range(12)]
    for i, d in enumerate(datagrams[:6]):
        net.send(key, pb.FlightRecord(header=pb.Header(source_time_ns=1_765_000_000_000_000_000 + i * 20_000_000,
                                                       seq=i + 1), data=d, sender="127.0.0.1:4242"))
        time.sleep(0.05)
    time.sleep(0.4)
    assert not any(s.recording for s in net.states)
    net.send(f"{net.ns}/session/note", pb.Note(author="tw", text="go"))     # activity: the pre-roll is written
    for i, d in enumerate(datagrams[6:], start=6):
        net.send(key, pb.FlightRecord(header=pb.Header(source_time_ns=1_765_000_000_000_000_000 + i * 20_000_000,
                                                       seq=i + 1), data=d, sender="127.0.0.1:4242"))
        time.sleep(0.05)
    time.sleep(0.5)
    rec.stop()
    (d,) = session_dirs(tmp_path)
    got = [r for r in recorded(d) if r.key == key]
    assert [r.schema for r in got] == ["robo.v1.FlightRecord"] * 12
    assert [r.message.data for r in got] == datagrams
    assert [r.publish_time for r in got] == [1_765_000_000_000_000_000 + i * 20_000_000 for i in range(12)]
    assert {r.message.sender for r in got} == {"127.0.0.1:4242"}


def test_manifest(net, tmp_path):
    rec = make_recorder(net, tmp_path, label="unit")
    net.send(net.key("r1", "info"), pb.Info(robot_id="r1", kind="diff_drive", firmware_version="9.9",
                                             description_commit="deadbeef", simulated=True, cameras={"front": "u"}))
    time.sleep(0.2)
    net.send(f"{net.ns}/session/note", pb.Note(author="tw", text="first note"))
    net.send(net.key("r1", "cmd/stop"), pb.Stop(sender_id="c"))
    time.sleep(0.5)
    rec.stop()
    (d,) = session_dirs(tmp_path)
    m = json.loads((d / "manifest.json").read_text())
    assert m["session_id"] == d.name and d.name.endswith("Z-r1") and m["label"] == "unit"
    assert m["finalized"] is True and m["video"] == [] and m["error"] is None
    assert m["notes"][0]["text"] == "first note" and m["notes"][0]["author"] == "tw"
    r = m["robots"]["r1"]
    assert r["firmware_version"] == "9.9" and r["description_commit"] == "deadbeef"
    assert r["simulated"] is True and r["cameras"] == {"front": "u"}
    assert len(m["schema"]["git_commit"]) == 40 and len(m["schema"]["proto_sha256"]) == 64
    assert set(m["clock"]) >= {"logger_host_synced_at_start", "robots_synced"}
    assert m["messages"] == sum(m["topics"].values()) >= 3
    assert m["segments"][0]["start_utc"].endswith("Z") and m["end_ns"] >= m["start_ns"]
    infos = reader.list_sessions(tmp_path)
    assert [s.session_id for s in infos] == [d.name] and infos[0].robots == ["r1"]
    assert reader.list_sessions(tmp_path, robot="zz") == []


def test_manifest_records_each_hosts_clock(net, tmp_path):
    early = pb.HostClock(host="bench-pi", synced=True, method="kernel", server="mira")
    rec = make_recorder(net, tmp_path)
    net.send(bus.host_clock_key("bench-pi"), early)               # before the session: still listed
    time.sleep(0.2)
    net.send(net.key("r1", "cmd/stop"), pb.Stop(sender_id="c"))   # opens the session
    time.sleep(0.2)
    net.send(bus.host_clock_key("toms-mac"), pb.HostClock(host="toms-mac", synced=False, method="sntp",
                                                          server="mira", offset_known=True, offset_ms=-125.0,
                                                          error_ms=2.0, detail="offset over 10 ms"))
    time.sleep(0.5)
    rec.stop()
    (d,) = session_dirs(tmp_path)
    c = json.loads((d / "manifest.json").read_text())["clock"]
    assert c["hosts"]["bench-pi"]["synced"] is True and c["hosts"]["bench-pi"]["offset_ms"] is None
    mac = c["hosts"]["toms-mac"]
    assert (mac["synced"], mac["method"], mac["server"], mac["offset_ms"]) == (False, "sntp", "mira", -125.0)
    lh = c["logger_host"]
    assert lh["host"] == clock.hostname() and set(lh["at_start"]) >= {"synced", "method", "offset_ms"}
    assert lh["at_start"]["synced"] == c["logger_host_synced_at_start"]


def test_session_state_at_1hz(net, tmp_path):
    rec = make_recorder(net, tmp_path, idle_s=30)
    n0 = len(net.states)

    def wait_for(cond, what, limit=60.0):       # conditions, not sleeps: a starved machine delays the 1 Hz states
        end = time.time() + limit
        while not cond():
            assert time.time() < end, what
            time.sleep(0.05)

    wait_for(lambda: len(net.states) > n0, "no SessionState before the stop")
    net.send(net.key("r1", "cmd/stop"), pb.Stop(sender_id="c"))
    wait_for(lambda: len(net.states) >= n0 + 3 and net.states[-1].recording, "no recording SessionState after the stop")
    rec.stop()
    got = net.states[n0:]
    times = [s.header.source_time_ns / 1e9 for s in got]
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert 3 <= len(got) <= 6 and all(0.7 < g < 1.4 for g in gaps)
    assert not got[0].recording and got[-1].recording and got[-1].session_id and got[-1].path
    assert got[-1].messages >= 1 and got[-1].idle_s < 4


@pytest.fixture
def spawn_logger(net, tmp_path):
    """Starts a logger process on `net`; whatever happens in the test, it is gone afterwards."""
    started: list[subprocess.Popen] = []

    def spawn(*extra):
        p = procs.popen([sys.executable, "-m", "robo.logger", "--dir", str(tmp_path), "--idle-s", "30",
                         "--preroll-s", "1", *extra], env=net.env, cwd=REPO, stderr=subprocess.PIPE)
        started.append(p)
        deadline = time.time() + 20
        while time.time() < deadline:
            n = len(net.states)
            time.sleep(1.2)
            if len(net.states) > n:
                return p
        raise AssertionError("logger process never published SessionState")

    yield spawn
    for p in started:
        procs.stop(p, signal.SIGKILL, 0)


def feed(net, n=40):
    for i in range(n):
        net.send(net.key("r1", "state"), pb.State(mode="MOVING", pack_v=float(i)))
        time.sleep(0.05)


def test_sigterm_finalises(net, tmp_path, spawn_logger):
    p = spawn_logger()
    feed(net)
    p.send_signal(signal.SIGTERM)
    assert p.wait(20) == 0
    (d,) = session_dirs(tmp_path)
    m = json.loads((d / "manifest.json").read_text())
    assert m["finalized"] is True
    with open(d / "bus.mcap", "rb") as f:
        assert make_reader(f).get_summary() is not None
    assert len([r for r in recorded(d) if r.key.endswith("/state")]) == 40


def test_sigkill_leaves_readable_prefix(net, tmp_path, spawn_logger):
    p = spawn_logger()
    feed(net)
    time.sleep(1.6)  # a periodic flush happens within 1 s
    p.send_signal(signal.SIGKILL)
    p.wait(10)
    (d,) = session_dirs(tmp_path)
    got = [r for r in recorded(d) if r.key.endswith("/state")]
    assert len(got) == 40
    assert [r.message.pack_v for r in got] == [float(i) for i in range(40)]
    mt = json.loads((d / "manifest.json").read_text())
    assert mt["finalized"] is False


def test_write_failure_stops_recording_without_crashing(net, tmp_path):
    blocker = tmp_path / "file"
    blocker.write_text("x")
    rec = make_recorder(net, tmp_path / "ok")
    rec.sessions_dir = blocker / "sub"  # mkdir under a regular file fails
    net.send(net.key("r1", "cmd/stop"), pb.Stop(sender_id="c"))
    time.sleep(1.5)
    assert rec.error and "recording failed" in rec.error
    assert rec._thread.is_alive() and net.states[-1].recording is False
    rec.stop()


def test_queue_overflow_is_counted(net, tmp_path, monkeypatch):
    import robo.logger.recorder as r
    monkeypatch.setattr(r, "QUEUE_SIZE", 2)
    rec = Recorder(net.logbus, tmp_path)
    for _ in range(5):
        rec._on_sample("x/y", b"")
    assert rec.dropped == 3
