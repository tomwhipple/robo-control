"""A real robot's camera that numbers its frames, recorded with `?from=` (docs/recording.md, "The camera's video with a
gap"; docs/interfaces.md §6): every frame in order from the pre-roll, a reconnect from the last frame held + 1, a jump
in X-Frame-Seq as a hole, a restarted camera in a new file. Against robo/testing/ring_camera.py, directly and through a
proxy that takes the link away for 10 s."""
import json
import os
import time
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus, record
from robo.logger import reader
from robo.logger.recorder import Recorder
from robo.logger.video import VideoRecorder
from robo.testing.gap_proxy import GapProxy
from robo.testing.ring_camera import RingCamera, frame_bytes
from robo.testing.wire import free_port

pytestmark = pytest.mark.timeout(120)


class Net:
    def __init__(self, monkeypatch):
        self.ns = f"t_vf_{os.getpid()}_{time.monotonic_ns() % 10**6}"
        port = free_port()
        monkeypatch.setenv("ROBO_NS", self.ns)
        monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
        monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
        self.pub = bus.Bus()
        monkeypatch.delenv("ROBO_ZENOH_LISTEN")
        monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
        self.logbus = bus.Bus()
        self.holes: list[pb.RecordHole] = []
        self.pub.subscribe(bus.session_hole_key(), lambda k, m: self.holes.append(m), pb.RecordHole)

    def close(self):
        self.logbus.close()
        self.pub.close()


@pytest.fixture
def net(monkeypatch):
    n = Net(monkeypatch)
    yield n
    n.close()


def wait_for(cond, timeout=15.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


def record_camera(net, tmp_path, url, during, simulated=False, preroll_s=2.0):
    """The logger and the video recorder (`--real-only` unless simulated) record the camera at url while during()
    runs; returns the session directory."""
    rec = Recorder(net.logbus, tmp_path, idle_s=120.0, preroll_s=1.0)
    rec.start()
    vid = VideoRecorder(net.pub, include_real=True, real_only=not simulated, preroll_s=preroll_s)
    vid.start()
    states: list[pb.SessionState] = []
    net.pub.subscribe(bus.session_key("state"), lambda k, m: states.append(m))
    info = pb.Info(robot_id="rover", kind="diff_drive", simulated=simulated)
    info.cameras["mast"] = url
    try:
        assert wait_for(lambda: (net.pub.publish(bus.robot_key("rover", "info"), info),
                                 net.pub.publish(bus.robot_key("rover", "cmd/stop"), pb.Stop(sender_id="test")),
                                 any(s.recording for s in states))[-1])
        during()
    finally:
        vid.stop()
        time.sleep(0.3)
        rec.stop()
    (d,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    return d


def frames_of(d: Path) -> tuple[list[dict], list[list[reader.Frame]], list[reader.Video]]:
    m = json.loads((d / "manifest.json").read_text())
    vids = reader.list_videos(d)
    return m["video"], [v.frames() for v in vids], vids


def check_in_order(v: reader.Video, frames: list[reader.Frame], stream: int, holes: list[tuple[int, int]]) -> None:
    """Every frame once, in seq order, with its own bytes; the seqs and the holes together leave nothing out."""
    seqs = [f.seq for f in frames]
    assert seqs == sorted(set(seqs)) and seqs[0] > 0
    lost = {s for a, b in holes for s in range(a, b + 1)}
    assert sorted(set(seqs) | lost) == list(range(seqs[0], seqs[-1] + 1)) and not lost & set(seqs)
    for f in frames[:: max(1, len(frames) // 20)]:
        assert v.jpeg(f) == frame_bytes(f.seq, stream)
    assert all(f.sensor_boot_ns > 0 for f in frames)
    caps = [f.capture_ns for f in frames]
    assert caps == sorted(set(caps))


def test_every_frame_from_the_preroll_with_its_seq(net, tmp_path):
    cam = RingCamera(fps=15).start()
    try:
        time.sleep(3.0)                                            # the camera's ring holds what came before
        d = record_camera(net, tmp_path, cam.url, lambda: time.sleep(3.0))
    finally:
        cam.close()
    (e,), (frames,), (v,) = frames_of(d)
    assert e["camera_stream"] == cam.stream and e["holes"] == [] and e["frames"] == len(frames)
    check_in_order(v, frames, cam.stream, [])
    # Every frame, not 5 a second, and from about the pre-roll (2 s here) before the recording began.
    assert len(frames) >= 15 * 4
    assert 1.5e9 < frames[0].rx_ns - frames[0].capture_ns < 4e9 and frames[0].seq > 1
    assert any("from=" in r and f"stream={cam.stream}" in r for r in cam.requests)
    assert net.holes == []


def test_a_simulated_robots_camera_is_read_as_before(net, tmp_path):
    cam = RingCamera(fps=15).start()
    try:
        d = record_camera(net, tmp_path, cam.url, lambda: time.sleep(2.5), simulated=True)
    finally:
        cam.close()
    (e,), (frames,), _ = frames_of(d)
    assert not any("from=" in r for r in cam.requests)
    assert e["camera_stream"] == 0 and all(f.seq == 0 for f in frames)
    times = [f.capture_ns for f in frames]
    assert all(b - a >= 0.19e9 for a, b in zip(times, times[1:])), "capped at 5 fps"


@pytest.mark.parametrize("ring_s,whole", [(180.0, True), (4.0, False)], ids=["ring-covers", "ring-short"])
def test_a_10_s_gap_is_caught_up_from_the_cameras_ring(net, tmp_path, ring_s, whole):
    cam = RingCamera(fps=15, ring_s=ring_s).start()
    proxy = GapProxy(cam.port)
    url = f"http://127.0.0.1:{proxy.port}/mast.mjpg"

    def gap():
        time.sleep(1.5)
        proxy.hold(10.0)
        time.sleep(10.0 + 8.0)                                     # the gap, the reconnect's backoff, the catch-up

    try:
        d = record_camera(net, tmp_path, url, gap)
        newest = cam.newest
    finally:
        proxy.close()
        cam.close()
    (e,), (frames,), (v,) = frames_of(d)
    holes = [(h["from_seq"], h["to_seq"]) for h in e["holes"]]
    check_in_order(v, frames, cam.stream, holes)
    assert e["drops"] >= 1 and frames[-1].seq >= newest - 15 * 2
    if whole:
        assert holes == [] and net.holes == []
    else:
        assert holes and sum(b - a + 1 for a, b in holes) >= 15 * 4
        assert [(h.key, h.stream, h.from_seq, h.to_seq, h.reason) for h in net.holes] == \
            [(bus.robot_key("rover", "camera/mast"), cam.stream, a, b, record.OUT_OF_THE_RING) for a, b in holes]


def test_a_restarted_camera_goes_on_in_a_new_file(net, tmp_path):
    cam = RingCamera(fps=15).start()
    first = cam.stream

    def restart():
        time.sleep(2.0)
        cam.restart()
        time.sleep(3.0)

    try:
        d = record_camera(net, tmp_path, cam.url, restart)
    finally:
        cam.close()
    entries, files, vids = frames_of(d)
    assert [e["camera_stream"] for e in entries] == [first, cam.stream] and first != cam.stream
    assert [e["path"] for e in entries] == ["video/rover-mast-1.mjpg", "video/rover-mast-2.mjpg"]
    check_in_order(vids[0], files[0], first, [])
    check_in_order(vids[1], files[1], cam.stream, [])
    assert files[1][0].seq == 1 and entries[1]["holes"] == []
