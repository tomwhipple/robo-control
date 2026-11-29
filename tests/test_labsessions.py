"""The lab session service and its client (robo/labsessions): the index, a fetch into the cache, a fetch that grows,
resumes or meets corrupt pieces, paths outside a session, and no service, all over a private bus.

The service runs on a bus of its own (a test namespace, a loopback port, scouting off) and the client links to it
by that endpoint, as a Mac links to the lab server where multicast does not reach. Asserted: the replies, the
READs the service answered, and the bytes that land in the cache.
"""
import json
import os
import socket
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus, labsessions
from robo.labsessions import service as svcmod
from robo.logger import reader
from robo.logger.synth import write_demo_session
from robo.testing.wire import free_port

REPO = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.timeout(120)
MiB = 1 << 20


def add_video(session: Path, robot: str, camera: str, n: int, size: int) -> list[Path]:
    """A camera file and its frames file in the session, listed in its manifest as the recorder lists them."""
    vd = session / "video"
    vd.mkdir(exist_ok=True)
    mjpg, frames = vd / f"{robot}-{camera}-{n}.mjpg", vd / f"{robot}-{camera}-{n}.frames.csv"
    mjpg.write_bytes(os.urandom(size))
    frames.write_text("index,capture_ns,rx_ns,offset,length\n0,1,1,0,10\n")
    m = json.loads((session / "manifest.json").read_text())
    m.setdefault("video", []).append({"robot": robot, "camera": camera, "path": f"video/{mjpg.name}",
                                      "frames_path": f"video/{frames.name}", "start_ns": 1, "end_ns": 2,
                                      "frames": 1, "format": "mjpeg-concat", "timestamp_source": "receipt",
                                      "drops": 0, "active": False})
    (session / "manifest.json").write_text(json.dumps(m))
    return [mjpg, frames]


def disk_bytes(d: Path) -> int:
    return sum(p.stat().st_size for p in d.rglob("*") if p.is_file())


class TappedService(svcmod.Service):
    """The service, recording the READs it answers; `tamper(req, reply)` may change a reply or return None (no
    answer)."""

    def __init__(self, *a, **k) -> None:
        self.reads: list[tuple[str, int, int]] = []
        self.tamper = None
        super().__init__(*a, **k)

    def handle(self, req):
        rep = super().handle(req)
        if req.action == pb.LabSessionsRequest.READ:
            self.reads.append((req.path, req.offset, req.length))
        if self.tamper is not None:
            rep = self.tamper(req, rep)
            if rep is None:
                raise RuntimeError("the test's service does not answer")
        return rep


class Lab:
    """The service on a private bus with a client linked to it."""

    def __init__(self, monkeypatch, tmp_path: Path) -> None:
        self.ns = f"t_{uuid.uuid4().hex[:10]}"
        monkeypatch.setenv("ROBO_NS", self.ns)
        monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
        monkeypatch.delenv("ROBO_ZENOH_CONNECT", raising=False)
        monkeypatch.delenv("ROBO_ZENOH_LISTEN", raising=False)
        self.dir = tmp_path / "lab-sessions" / self.ns
        self.dir.mkdir(parents=True)
        self.cache = tmp_path / "cache"
        self.endpoint = f"tcp/127.0.0.1:{free_port()}"
        self.service_bus = bus.Bus(connect=[], scouting=False, listen=[self.endpoint])
        self.service = TappedService(self.service_bus, self.dir)
        self.client_bus = bus.Bus(connect=[self.endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
        self.client = labsessions.Client(self.client_bus, cache_dir=self.cache, requester="pytest")

    @property
    def reads(self) -> list[tuple[str, int, int]]:
        return self.service.reads

    @property
    def tamper(self):
        return self.service.tamper

    @tamper.setter
    def tamper(self, fn) -> None:
        self.service.tamper = fn

    def close(self) -> None:
        self.client.close()
        self.client_bus.close()
        self.service_bus.close()


@pytest.fixture
def lab(monkeypatch, tmp_path):
    lab = Lab(monkeypatch, tmp_path)
    yield lab
    lab.close()


@pytest.fixture
def two_sessions(lab):
    rover = write_demo_session(lab.dir, robot="rover", seconds=4)
    other = write_demo_session(lab.dir, robot="other", seconds=2, t0_ns=1_795_100_000_000_000_000)
    video = add_video(rover, "lab", "emeet", 1, 3 * MiB + 12345)
    return rover, other, video


def test_the_index_lists_every_session_newest_first_with_its_sizes_and_cameras(lab, two_sessions):
    rover, other, _video = two_sessions
    (lab.dir / "not-a-session").mkdir()          # no bus.mcap: not listed
    sessions = lab.client.list()
    assert [s.id for s in sessions] == [other.name, rover.name]
    assert lab.client.host == socket.gethostname() and lab.client.sessions_dir == str(lab.dir)
    s = sessions[1]
    m = reader.read_manifest(rover)
    assert (s.start_ns, s.end_ns, s.messages, s.robots) == (m["start_ns"], m["end_ns"], m["messages"], ["rover"])
    assert s.finalized and not s.recording and s.namespace == m["namespace"]
    assert s.bytes == disk_bytes(rover) and s.video_bytes == disk_bytes(rover / "video") > 3 * MiB
    assert s.has_video and s.cameras == ["lab/emeet"] and s.path is None
    assert not sessions[0].has_video and sessions[0].cameras == []
    assert [x.id for x in lab.client.list(robot="rover")] == [rover.name]
    assert lab.client.list(robot="nobody") == []


def test_the_index_marks_the_session_the_service_logger_is_recording(lab, two_sessions):
    rover, other, _ = two_sessions
    pub = bus.Bus(connect=[lab.endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
    try:
        def state(sessions_dir: str) -> pb.SessionState:
            return pb.SessionState(recording=True, session_id=rover.name, path=str(rover), service=True,
                                   host=socket.gethostname(), pid=4242, sessions_dir=sessions_dir)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            pub.publish(bus.session_key("state"), state(str(lab.dir)))
            if {s.id: s.recording for s in lab.client.list()}.get(rover.name):
                break
            time.sleep(0.2)
        assert {s.id: s.recording for s in lab.client.list()} == {rover.name: True, other.name: False}
    finally:
        pub.close()


def test_fetch_copies_manifest_and_mcap_and_the_video_only_when_asked(lab, two_sessions):
    rover, _other, video = two_sessions
    seen: list[labsessions.Progress] = []
    path = lab.client.fetch(rover.name, progress=lambda p: seen.append(
        labsessions.Progress(p.session_id, p.done, p.total, p.file, p.finished)))
    assert path == lab.cache / lab.ns / rover.name
    for name in ("bus.mcap", "manifest.json"):
        assert (path / name).read_bytes() == (rover / name).read_bytes()
    assert not (path / "video").exists() or not any((path / "video").iterdir()), "video waits until asked for"
    assert {r[0] for r in lab.reads} == {"bus.mcap", "manifest.json"}
    total = (rover / "bus.mcap").stat().st_size + (rover / "manifest.json").stat().st_size
    assert seen[0].done == 0 and seen[-1].finished and seen[-1].done == seen[-1].total == total
    assert all(a.done <= b.done for a, b in zip(seen, seen[1:]))
    # It is a session: it reads, lists, and opens without its video.
    assert len(list(reader.iter_messages(path))) == len(list(reader.iter_messages(rover)))
    assert [s.session_id for s in reader.list_sessions(lab.cache / lab.ns)] == [rover.name]
    assert [v.frames() for v in reader.list_videos(path)] == [[]]
    assert lab.client.cached(rover.name) == path
    assert {s.id: s.path for s in lab.client.list()}[rover.name] == path

    lab.reads.clear()
    lab.client.fetch(rover.name, video=["lab/emeet"])
    for p in video:
        assert (path / "video" / p.name).read_bytes() == p.read_bytes()
    assert {r[0] for r in lab.reads} == {f"video/{p.name}" for p in video}, "what the cache had is not read again"
    chunks = [r for r in lab.reads if r[0].endswith(".mjpg")]
    assert len(chunks) == 4 and all(r[2] <= labsessions.CHUNK for r in chunks)
    assert not list(path.rglob("*" + labsessions.PARTIAL))
    meta = json.loads((path / labsessions.FETCHED).read_text())
    assert meta["host"] == socket.gethostname() and meta["session"]["id"] == rover.name


def test_fetch_of_a_session_that_grew_copies_only_the_new_bytes(lab, two_sessions):
    rover, _other, video = two_sessions
    path = lab.client.fetch(rover.name, video=True)
    mjpg = video[0]
    with open(mjpg, "ab") as f:              # a recording camera appends
        f.write(os.urandom(200_000))
    m = json.loads((rover / "manifest.json").read_text())
    m["label"] = "rewritten"                 # the logger rewrites its manifest
    (rover / "manifest.json").write_text(json.dumps(m))
    lab.reads.clear()
    lab.client.fetch(rover.name, video=True)
    assert (path / "video" / mjpg.name).read_bytes() == mjpg.read_bytes()
    assert json.loads((path / "manifest.json").read_text())["label"] == "rewritten"
    assert sorted(r[:2] for r in lab.reads) == [("manifest.json", 0), (f"video/{mjpg.name}", 3 * MiB + 12345)]


def test_a_corrupt_piece_is_asked_again_and_one_that_stays_corrupt_fails_the_fetch(lab, two_sessions):
    rover, _other, video = two_sessions
    spoiled: set[tuple[str, int]] = set()

    def once(req, rep):
        if req.action == pb.LabSessionsRequest.READ and (req.path, req.offset) not in spoiled and rep.data:
            spoiled.add((req.path, req.offset))
            rep.data = bytes([rep.data[0] ^ 0xFF]) + rep.data[1:]     # the CRC is the original's
        return rep
    lab.tamper = once
    path = lab.client.fetch(rover.name, video=True)
    for p in video + [rover / "bus.mcap"]:
        assert (path / p.relative_to(rover)).read_bytes() == p.read_bytes()
    assert len(lab.reads) == 2 * len(spoiled)

    def always(req, rep):
        if req.action == pb.LabSessionsRequest.READ and req.path.endswith(".mjpg") and req.offset >= 2 * MiB:
            rep.data = bytes([rep.data[0] ^ 0xFF]) + rep.data[1:]
        return rep
    other = add_video(rover, "lab", "brio", 1, 3 * MiB)[0]
    lab.tamper = always
    with pytest.raises(labsessions.LabSessionsError, match="corrupt"):
        lab.client.fetch(rover.name, video=True)
    assert not (path / "video" / other.name).exists(), "no file is put in place unchecked"
    part = path / "video" / (other.name + labsessions.PARTIAL)
    assert part.read_bytes() == other.read_bytes()[:2 * MiB], "the checked prefix is kept for the next fetch"


def test_an_interrupted_fetch_resumes_where_it_stopped(lab, two_sessions):
    rover, _other, video = two_sessions
    mjpg = video[0]
    cancel = threading.Event()

    def stop_after_first_mib(p):
        if p.file.endswith(".mjpg") and p.done >= (rover / "bus.mcap").stat().st_size + MiB:
            cancel.set()
    with pytest.raises(labsessions.FetchCancelled):
        lab.client.fetch(rover.name, video=["lab/emeet"], progress=stop_after_first_mib, cancel=cancel)
    part = lab.cache / lab.ns / rover.name / "video" / (mjpg.name + labsessions.PARTIAL)
    have = part.stat().st_size
    assert 0 < have < mjpg.stat().st_size and part.read_bytes() == mjpg.read_bytes()[:have]

    # the service goes away in the middle of the next attempt
    lab.tamper = lambda req, rep: None if req.action == pb.LabSessionsRequest.READ and req.offset >= 2 * MiB else rep
    with pytest.raises(labsessions.LabSessionsError, match="no answer"):
        lab.client.fetch(rover.name, video=True)
    have2 = part.stat().st_size
    assert have2 == 2 * MiB and part.read_bytes() == mjpg.read_bytes()[:have2]

    lab.tamper = None
    lab.reads.clear()
    path = lab.client.fetch(rover.name, video=True)
    assert (path / "video" / mjpg.name).read_bytes() == mjpg.read_bytes()
    assert min(o for p, o, _n in lab.reads if p.endswith(".mjpg")) == have2


def test_nothing_outside_a_session_is_served(lab, two_sessions, tmp_path):
    rover, other, _ = two_sessions
    secret = tmp_path / "secret.txt"
    secret.write_text("not for the bus")
    (rover / "link.txt").symlink_to(secret)
    (rover / "video" / "half.mjpg.tmp").write_bytes(b"x")
    (lab.dir / "linked-session").symlink_to(other)
    reply = lab.client._ask(pb.LabSessionsRequest(action=pb.LabSessionsRequest.FILES, session_id=rover.name), 4)
    listed = {f.path for f in reply.files}
    assert listed == {"bus.mcap", "manifest.json", "video/lab-emeet-1.mjpg", "video/lab-emeet-1.frames.csv"}
    assert {f.path for f in reply.files if f.video} == {"video/lab-emeet-1.mjpg", "video/lab-emeet-1.frames.csv"}
    assert "linked-session" not in {s.id for s in lab.client.list()}
    for sid, path in [(rover.name, "link.txt"), (rover.name, "../" + other.name + "/bus.mcap"),
                      (rover.name, str(secret)), (rover.name, "video/half.mjpg.tmp"), (rover.name, "video"),
                      ("..", "secret.txt"), ("linked-session", "bus.mcap"), ("nope", "bus.mcap")]:
        rep = lab.client_bus.request(bus.lab_key(labsessions.REQUEST), pb.LabSessionsRequest(
            action=pb.LabSessionsRequest.READ, session_id=sid, path=path, length=100), pb.LabSessionsReply, 5)
        assert rep is not None and not rep.ok and not rep.data, (sid, path)
    with pytest.raises(labsessions.LabSessionsError, match="no session"):
        lab.client.fetch("nope")
    rep = lab.service.handle(pb.LabSessionsRequest(action=pb.LabSessionsRequest.READ, session_id=rover.name,
                                                   path="bus.mcap", offset=10**9))
    assert not rep.ok and "past its end" in rep.error


def test_no_service_is_said_within_the_wait(monkeypatch, tmp_path):
    monkeypatch.setenv("ROBO_NS", f"t_{uuid.uuid4().hex[:10]}")
    b = bus.Bus(connect=[], scouting=False, listen=["tcp/127.0.0.1:0"])
    try:
        client = labsessions.Client(b, cache_dir=tmp_path)
        t0 = time.monotonic()
        with pytest.raises(labsessions.NoService):
            client.list(wait_s=0.5)
        with pytest.raises(labsessions.NoService):
            client.fetch("20261129-193624Z-rover", wait_s=0.5)
        assert time.monotonic() - t0 < 5
        assert not (tmp_path / os.environ["ROBO_NS"]).exists()
    finally:
        b.close()


def test_the_service_and_the_cli_as_processes(monkeypatch, tmp_path):
    ns = f"t_{uuid.uuid4().hex[:10]}"
    sessions = tmp_path / "lab"
    rover = write_demo_session(sessions, robot="rover", seconds=3)
    port = free_port()
    env = {**os.environ, "ROBO_NS": ns, "ROBO_ZENOH_SCOUTING": "0", "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
    env.pop("ROBO_ZENOH_CONNECT", None)
    svc = subprocess.Popen([sys.executable, "-m", "robo.labsessions.service", "--dir", str(sessions)],
                           env={**env, "ROBO_ZENOH_LISTEN": f"tcp/127.0.0.1:{port}"}, cwd=REPO,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    cli = [sys.executable, "-m", "robo.labsessions", "--connect", f"tcp/127.0.0.1:{port}", "--cache",
           str(tmp_path / "cache"), "--wait", "15"]
    cenv = {**env, "ROBO_ZENOH_LISTEN": "tcp/127.0.0.1:0"}
    try:
        r = subprocess.run(cli + ["--json", "list"], env=cenv, cwd=REPO, capture_output=True, text=True, timeout=60)
        assert r.returncode == 0, r.stderr
        assert [s["id"] for s in json.loads(r.stdout)["sessions"]] == [rover.name]
        r = subprocess.run(cli + ["fetch", rover.name], env=cenv, cwd=REPO, capture_output=True, text=True, timeout=60)
        assert r.returncode == 0, r.stderr
        assert Path(r.stdout.strip()) == tmp_path / "cache" / ns / rover.name
        assert (tmp_path / "cache" / ns / rover.name / "bus.mcap").read_bytes() == (rover / "bus.mcap").read_bytes()
        r = subprocess.run(cli + ["fetch", "nope"], env=cenv, cwd=REPO, capture_output=True, text=True, timeout=60)
        assert r.returncode == 1 and "no session" in r.stderr
    finally:
        svc.terminate()
        out = svc.communicate(timeout=20)[0]
    assert svc.returncode == 0, out
    assert f"fetches {rover.name}" in out
    r = subprocess.run(cli[:-1] + ["1", "list"], env=cenv, cwd=REPO, capture_output=True, text=True, timeout=60)
    assert r.returncode == 3 and "no lab session service" in r.stderr
