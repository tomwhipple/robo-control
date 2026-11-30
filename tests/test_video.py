"""Camera recording into a session: the camera side writes the files, the logger lists them (docs/recording.md)."""
import json
import os
import threading
import time
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus
from robo.logger import reader
from robo.logger.recorder import Recorder
from robo.logger.video import VideoRecorder
from robo.testing import mjpeg_source
from robo.testing.wire import free_port

pytestmark = pytest.mark.timeout(90)


class Net:
    def __init__(self, monkeypatch):
        self.ns = f"t_vid_{os.getpid()}_{time.monotonic_ns() % 10**6}"
        port = free_port()
        monkeypatch.setenv("ROBO_NS", self.ns)
        monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
        monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
        self.pub = bus.Bus()
        monkeypatch.delenv("ROBO_ZENOH_LISTEN")
        monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
        self.logbus = bus.Bus()
        self.cambus = self.pub   # the camera side shares the robot's peer, as roverd's recorder would

    def info(self, rid: str, cameras: dict[str, str], simulated: bool = True) -> None:
        msg = pb.Info(robot_id=rid, kind="diff_drive", simulated=simulated)
        msg.cameras.update(cameras)
        self.pub.publish(bus.robot_key(rid, "info"), msg)

    def close(self):
        for b in (self.logbus, self.pub):
            b.close()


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


def start_stack(net, tmp_path, idle_s=60.0, include_real=False, real_only=False):
    rec = Recorder(net.logbus, tmp_path, idle_s=idle_s, preroll_s=1.0)
    rec.start()
    vid = VideoRecorder(net.cambus, include_real=include_real, real_only=real_only)
    vid.start()
    states: list[pb.SessionState] = []
    net.pub.subscribe(bus.session_key("state"), lambda k, m: states.append(m))
    assert wait_for(lambda: states), "the logger never linked"
    return rec, vid, states


def activity(net, rid="sim"):
    net.pub.publish(bus.robot_key(rid, "cmd/stop"), pb.Stop(sender_id="test"))


def test_session_records_camera_with_frame_times(net, tmp_path):
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("mast"), fps=20).start()
    rec, vid, states = start_stack(net, tmp_path)
    try:
        # Info keeps arriving, as from a real adapter; activity opens the session
        assert wait_for(lambda: (net.info("sim", {"mast": src.url}), activity(net),
                                 any(s.recording for s in states))[-1])
        time.sleep(2.5)
    finally:
        src.close()         # frames stop first, so none lands after the logger has finalised the manifest
        time.sleep(0.5)
        rec.stop()          # then the logger, before the recorder: its closing report is lost (the fallback)
        vid.stop()
    (d,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    m = json.loads((d / "manifest.json").read_text())
    assert len(m["video"]) == 1
    e = m["video"][0]
    assert (e["robot"], e["camera"]) == ("sim", "mast")
    assert e["path"].startswith("video/") and e["frames_path"].endswith(".frames.csv")
    assert (d / e["path"]).is_file() and (d / e["frames_path"]).is_file()
    assert e["frames"] >= 6 and not e["active"] and e["timestamp_source"] == "camera"

    (v,) = reader.list_videos(d)
    frames = v.frames()
    assert len(frames) == e["frames"]
    times = [f.capture_ns for f in frames]
    assert times == sorted(set(times)), "capture times strictly increase"
    assert all(b - a >= 0.19e9 for a, b in zip(times, times[1:])), "capped at 5 fps"
    assert m["start_ns"] <= times[0] and times[-1] <= m["end_ns"]
    assert (e["start_ns"], e["end_ns"]) == (times[0], times[-1])
    assert (d / e["path"]).stat().st_size == sum(f.length for f in frames)

    mid = frames[len(frames) // 2]
    got = reader.nearest_frame(d, mid.capture_ns + 1000, robot="sim", camera="mast")
    assert got is not None and got[1].index == mid.index
    jpeg = got[0].jpeg(got[1])
    assert jpeg[:2] == b"\xff\xd8" and jpeg[-2:] == b"\xff\xd9"
    assert reader.nearest_frame(d, 0)[1].index == 0
    assert reader.nearest_frame(d, times[-1] + 10**12)[1].index == frames[-1].index
    assert reader.nearest_frame(d, 0, camera="nope") is None


def test_pause_closes_the_file_and_resume_starts_another(net, tmp_path):
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("mast"), fps=20).start()
    rec, vid, states = start_stack(net, tmp_path, idle_s=1.5)
    try:
        assert wait_for(lambda: (net.info("sim", {"mast": src.url}), activity(net),
                                 any(s.recording for s in states))[-1])
        time.sleep(0.8)
        assert wait_for(lambda: states[-1].recording is False, 20)   # idle: the segment ends
        n_paused = len(list((tmp_path.glob("*/video/*.mjpg"))))
        time.sleep(1.0)
        assert len(list((tmp_path.glob("*/video/*.mjpg")))) == n_paused   # nothing records while paused
        states.clear()
        assert wait_for(lambda: (activity(net), any(s.recording for s in states))[-1])
        time.sleep(1.0)
    finally:
        rec.stop()
        vid.stop()
        src.close()
    (d,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    videos = reader.list_videos(d, "sim", "mast")
    assert len(videos) == 2 and videos[0].end_ns < videos[1].start_ns
    assert all(v.frames() for v in videos)
    assert reader.nearest_frame(d, videos[1].start_ns)[0].path == videos[1].path


def test_real_robots_are_not_recorded_by_default(net, tmp_path):
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("bench"), fps=20).start()
    rec, vid, states = start_stack(net, tmp_path)
    try:
        assert wait_for(lambda: (net.info("real", {"bench": src.url}, simulated=False), activity(net, "real"),
                                 any(s.recording for s in states))[-1])
        time.sleep(1.5)
    finally:
        rec.stop()
        vid.stop()
        src.close()
    (d,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    assert json.loads((d / "manifest.json").read_text())["video"] == []
    assert not (d / "video").exists()


def test_real_only_records_a_real_robots_camera_at_its_capture_times(net, tmp_path):
    """The rover's mast camera as the lab records it (`--real-only`): rovercam's stream, whose X-Timestamp-Ns is the
    exposure on the rover's clock and X-Timestamp a later arrival; the frames file holds the capture times as sent. A
    simulated robot's camera on the same bus is left out."""
    lag = 0.25
    real = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("mast"), fps=20, capture_lag_s=lag).start()
    sim = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("sim"), fps=20).start()
    rec, vid, states = start_stack(net, tmp_path, real_only=True)
    try:
        assert wait_for(lambda: (net.info("rover", {"mast": real.url}, simulated=False),
                                 net.info("sim", {"mast": sim.url}), activity(net, "rover"),
                                 any(s.recording for s in states))[-1])
        time.sleep(2.5)
    finally:
        real.close()
        sim.close()
        time.sleep(0.5)
        rec.stop()
        vid.stop()
    (d,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    m = json.loads((d / "manifest.json").read_text())
    assert [(e["robot"], e["camera"]) for e in m["video"]] == [("rover", "mast")]
    assert m["video"][0]["timestamp_source"] == "camera"
    (v,) = reader.list_videos(d)
    frames = v.frames()
    assert len(frames) >= 6
    # Capture times as the camera sent them, not receipt: each is the lag (and the local hop) before its receipt.
    assert all(lag * 1e9 <= f.rx_ns - f.capture_ns < (lag + 1.0) * 1e9 for f in frames), \
        [(f.capture_ns, f.rx_ns) for f in frames]
    assert (m["video"][0]["start_ns"], m["video"][0]["end_ns"]) == (frames[0].capture_ns, frames[-1].capture_ns)


def test_real_only_options():
    from robo.logger import video
    args = video.parser().parse_args(["--real-only"])
    assert args.real_only and not args.include_real
    with pytest.raises(SystemExit):
        video.main(["--real-only", "--no-robots", "--camera", "bench=http://127.0.0.1:1/x"])


def test_camera_that_never_sends_a_frame_leaves_nothing(net, tmp_path):
    rec, vid, states = start_stack(net, tmp_path)
    try:
        assert wait_for(lambda: (net.info("sim", {"mast": f"http://127.0.0.1:{free_port()}/none"}), activity(net),
                                 any(s.recording for s in states))[-1])
        time.sleep(1.5)
    finally:
        rec.stop()
        vid.stop()
    (d,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    assert json.loads((d / "manifest.json").read_text())["video"] == []
    assert not list(d.glob("video/*"))


def test_low_disk_stops_recording(net, tmp_path):
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("mast"), fps=20).start()
    rec = Recorder(net.logbus, tmp_path, idle_s=60.0, preroll_s=1.0)
    rec.start()
    vid = VideoRecorder(net.cambus, min_free_gb=10**6)   # more than any disk has
    vid.start()
    states: list[pb.SessionState] = []
    net.pub.subscribe(bus.session_key("state"), lambda k, m: states.append(m))
    try:
        assert wait_for(lambda: (net.info("sim", {"mast": src.url}), activity(net),
                                 any(s.recording for s in states))[-1])
        time.sleep(1.5)
    finally:
        rec.stop()
        vid.stop()
        src.close()
    (d,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    assert json.loads((d / "manifest.json").read_text())["video"] == [] and not list(d.glob("video/*"))


def note(net, text="start"):
    """What the console's note box sends: activity, so it opens a session with no robot on the bus."""
    net.pub.publish(bus.session_key("note"), pb.Note(author="console", text=text))


def test_lab_cameras_record_under_lab_and_robots_are_left_out(net, tmp_path):
    # The bench recorder (robo-bench-video@.service): lab cameras only, from a source that stamps nothing,
    # as the bench camera relay does; a simulated robot's camera on the same bus is not its business.
    bench = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("bench"), fps=10, stamps=False).start()
    mast = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("mast"), fps=10).start()
    rec = Recorder(net.logbus, tmp_path, idle_s=60.0, preroll_s=1.0)
    rec.start()
    vid = VideoRecorder(net.cambus, robots=False, lab_cameras={"bench": bench.url}, max_fps=15)
    vid.start()
    states: list[pb.SessionState] = []
    net.pub.subscribe(bus.session_key("state"), lambda k, m: states.append(m))
    try:
        assert wait_for(lambda: (net.info("sim", {"mast": mast.url}), note(net),
                                 any(s.recording for s in states))[-1])
        time.sleep(2.0)
        vid.stop()          # the recorder first, as a launch does: its closing report reaches the logger
        time.sleep(0.5)
        rec.stop()
    finally:
        bench.close()
        mast.close()
    (d,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    m = json.loads((d / "manifest.json").read_text())
    assert [(e["robot"], e["camera"]) for e in m["video"]] == [("lab", "bench")]
    e = m["video"][0]
    assert e["path"] == "video/lab-bench-1.mjpg" and e["timestamp_source"] == "receipt" and not e["active"]
    (v,) = reader.list_videos(d, robot="lab")
    frames = v.frames()
    assert len(frames) == e["frames"] >= 10, "a 10 fps camera under a 15 fps cap keeps (nearly) every frame"
    assert all(f.capture_ns == f.rx_ns for f in frames), "stamped on receipt"
    assert [f.index for f in frames] == list(range(len(frames)))
    assert m["robots"].get("lab") == {}, "the lab has no Info: listed, with nothing about it"


def test_lab_camera_list_is_read_again_at_each_session(net, tmp_path):
    a = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("a"), fps=10, stamps=False).start()
    b = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("b"), fps=10, stamps=False).start()
    listed = {"a": a.url}
    rec = Recorder(net.logbus, tmp_path, idle_s=1.5, preroll_s=1.0, session_gap_s=1.0)
    rec.start()
    vid = VideoRecorder(net.cambus, robots=False, lab_cameras=lambda: dict(listed))
    vid.start()
    states: list[pb.SessionState] = []
    net.pub.subscribe(bus.session_key("state"), lambda k, m: states.append(m))
    try:
        assert wait_for(lambda: (note(net), any(s.recording for s in states))[-1])
        first = next(s.session_id for s in states if s.recording)
        time.sleep(0.5)       # the recorder has taken the list for this session
        listed["b"] = b.url   # edited while the first session runs: taken at the next one
        assert wait_for(lambda: states[-1].session_id != first, 20)   # idle, then the session ends
        assert wait_for(lambda: (note(net), any(s.recording and s.session_id != first for s in states))[-1], 20)
        time.sleep(1.0)
    finally:
        vid.stop()
        rec.stop()
        a.close()
        b.close()
    cams = {}
    for d in sorted(p for p in tmp_path.iterdir() if p.is_dir()):
        cams[d.name] = sorted(v.camera for v in reader.list_videos(d))
    assert list(cams.values()) == [["a"], ["a", "b"]]


def bench_stack(net, tmp_path, src):
    """The lab server's bench recording: a service logger and the lab-cameras-only recorder, sharing one bus."""
    rec = Recorder(net.logbus, tmp_path, idle_s=60.0, preroll_s=1.0, service=True)
    rec.start()
    vid = VideoRecorder(net.cambus, robots=False, lab_cameras={"bench": src.url}, max_fps=15)
    vid.start()
    states: list[pb.SessionState] = []
    net.pub.subscribe(bus.session_key("state"), lambda k, m: states.append(m))
    assert wait_for(lambda: (note(net), any(s.recording for s in states))[-1])
    return rec, vid


def bench_files(tmp_path):
    return sorted(p.name for p in tmp_path.glob("*/video/*"))


def test_another_loggers_state_does_not_restart_the_files(net, tmp_path):
    # The 2026-11-29 lab bus: beside the lab's service logger, a console on a Mac runs a logger of an older build
    # (no host or pid) that records its own session into a directory on the Mac, and publishes its state at 1 Hz
    # too. The bench recorder took whichever state came last: a new file every second (issue #64).
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("bench"), fps=10, stamps=False).start()
    stop = threading.Event()

    def mac_logger():
        while not stop.wait(0.4):
            net.pub.publish(bus.session_key("state"), pb.SessionState(
                recording=True, session_id="20261128-172101Z-rover",
                path="/Users/tw/robo-sessions/20261128-172101Z-rover"))

    threading.Thread(target=mac_logger, daemon=True).start()
    rec, vid = bench_stack(net, tmp_path, src)
    try:
        time.sleep(4.0)
        vid.stop()
        time.sleep(0.5)
        rec.stop()
    finally:
        stop.set()
        src.close()
    (d,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    assert bench_files(tmp_path) == ["lab-bench-1.frames.csv", "lab-bench-1.mjpg"]
    (e,) = json.loads((d / "manifest.json").read_text())["video"]
    assert e["frames"] >= 25 and e["drops"] == 0, "one file for the whole segment, every frame in it"


def test_a_second_logger_on_this_machine_does_not_take_the_recording_over(net, tmp_path):
    # Another logger on the same machine (a console's own, writing a directory that exists here) starts while the
    # bench recorder follows the service logger: the recorder stays with the session it is recording.
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("bench"), fps=10, stamps=False).start()
    lab, own = tmp_path / "lab", tmp_path / "own"
    rec, vid = bench_stack(net, lab, src)
    other_bus = bus.Bus()
    other = Recorder(other_bus, own, idle_s=60.0, preroll_s=1.0)
    try:
        assert wait_for(lambda: bench_files(lab))
        time.sleep(1.2)   # session ids are to the second: the other logger's must differ from the lab's
        other.start()
        others: list[pb.SessionState] = []
        net.pub.subscribe(bus.session_key("state"), lambda k, m: m.path.startswith(str(own)) and others.append(m))
        assert wait_for(lambda: (note(net), any(s.recording for s in others))[-1])
        assert others[-1].session_id != json.loads(next(lab.glob("*/manifest.json")).read_text())["session_id"]
        time.sleep(3.0)
        vid.stop()
        time.sleep(0.5)
    finally:
        rec.stop()
        other.stop()
        other_bus.close()
        src.close()
    assert bench_files(lab) == ["lab-bench-1.frames.csv", "lab-bench-1.mjpg"]
    assert not bench_files(own)


def test_a_stream_drop_keeps_the_file_and_is_reported(net, tmp_path, capsys):
    # The relay restarts (or another one takes its port): the stream ends and comes back. The recorder reconnects
    # into the same file, says so on stderr, and counts the drop in VideoRecording, so the manifest has it.
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("bench"), fps=10, stamps=False).start()
    reports: list[pb.VideoRecording] = []
    net.logbus.subscribe(bus.camera_video_key("lab", "bench"), lambda k, m: reports.append(m))
    rec, vid = bench_stack(net, tmp_path, src)
    try:
        assert wait_for(lambda: reports)
        time.sleep(1.0)
        src.cut()
        assert wait_for(lambda: src.connections == 2)
        assert wait_for(lambda: any(r.drops == 1 and r.active for r in reports))
        time.sleep(1.5)
        vid.stop()
        time.sleep(0.5)
        rec.stop()
    finally:
        src.close()
    (d,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    assert bench_files(tmp_path) == ["lab-bench-1.frames.csv", "lab-bench-1.mjpg"]
    (e,) = json.loads((d / "manifest.json").read_text())["video"]
    assert e["drops"] == 1 and not e["active"]
    (v,) = reader.list_videos(d)
    times = [f.capture_ns for f in v.frames()]
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert max(gaps) >= 0.5e9 and len(times) >= 20, "frames on both sides of the drop, in the one file"
    assert reports[-1].drops == 1 and not reports[-1].active
    err = capsys.readouterr().err
    assert "lab/bench: stream dropped" in err and "lab/bench: stream back" in err


def test_lab_camera_options():
    from robo.logger import video
    with pytest.raises(SystemExit):
        video.main(["--no-robots"])           # would record nothing
    with pytest.raises(SystemExit):
        video.main(["--camera", "bench"])     # not NAME=URL


def test_bare_x_timestamp_is_receipt_time():
    from robo.logger.video import capture_ns
    assert capture_ns({"x-timestamp-ns": "123"}) == 123
    assert capture_ns({"x-timestamp": "1.5"}) is None


def test_reader_rejects_paths_outside_the_session_and_missing_keys(tmp_path):
    for entry, text in (({"robot": "r", "camera": "c", "path": "../x.mjpg", "frames_path": "v/f.csv"}, "outside"),
                        ({"robot": "r", "camera": "c", "path": "/etc/passwd", "frames_path": "v/f.csv"}, "outside"),
                        ({"robot": "r", "camera": "c", "path": "v/a.mjpg"}, "frames_path")):
        (tmp_path / "manifest.json").write_text(json.dumps({"video": [entry]}))
        with pytest.raises(ValueError, match=text):
            reader.list_videos(tmp_path)


def test_reader_drops_frames_past_the_end_of_the_file(tmp_path):
    (tmp_path / "v").mkdir()
    (tmp_path / "v" / "a.mjpg").write_bytes(b"AABB")
    (tmp_path / "v" / "a.csv").write_text("index,capture_ns,rx_ns,offset,length\n0,1,1,0,2\n1,2,2,2,2\n2,3,3,4,2\n")
    (tmp_path / "manifest.json").write_text(json.dumps({"video": [
        {"robot": "r", "camera": "c", "path": "v/a.mjpg", "frames_path": "v/a.csv"}]}))
    (v,) = reader.list_videos(tmp_path)
    assert [f.index for f in v.frames()] == [0, 1]


def test_reader_without_video_and_with_a_cut_off_frames_file(tmp_path):
    (tmp_path / "manifest.json").write_text(json.dumps({"video": []}))
    assert reader.list_videos(tmp_path) == [] and reader.nearest_frame(tmp_path, 5) is None
    (tmp_path / "video").mkdir()
    (tmp_path / "video" / "a.mjpg").write_bytes(b"AABBCC")
    (tmp_path / "video" / "a.csv").write_text(
        "index,capture_ns,rx_ns,offset,length\n0,100,101,0,2\n1,200,201,2,2\n2,300,3")
    (tmp_path / "manifest.json").write_text(json.dumps({"video": [
        {"robot": "r", "camera": "c", "path": "video/a.mjpg", "frames_path": "video/a.csv", "start_ns": 100}]}))
    (v,) = reader.list_videos(tmp_path)
    assert [f.index for f in v.frames()] == [0, 1]
    assert v.nearest(149).index == 0 and v.nearest(151).index == 1
    assert v.jpeg(v.nearest(200)) == b"BB"
