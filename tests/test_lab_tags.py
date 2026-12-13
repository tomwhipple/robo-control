"""Tag-relative poses of the robots from the lab cameras (robo/lab, docs/lab-tags.md).

Frames are rendered with tags at known poses (robo.lab.synth) under the vision interpreter, served as an MJPEG
stream, and the poses the tag service publishes on the bus are checked against the truth for the frame each
message's source time names. The rendering and detection need OpenCV, which robo-control's own venv lacks; the
tests use `robo.lab.vision_python()` and are skipped where there is none."""
from __future__ import annotations

import json
import math
import os
import subprocess
import time
import uuid
from pathlib import Path

import numpy as np
import pytest

import robo_v1_pb2 as pb
from robo import bus, lab
from robo.lab import geometry as g
from robo.logger import reader
from robo.logger.recorder import Recorder
from robo.testing.mjpeg_source import JpegListSource
from robo.testing.wire import free_port

pytestmark = pytest.mark.timeout(120)

VISION = lab.vision_python()
needs_cv = pytest.mark.skipif(VISION is None, reason="no Python with OpenCV here (ROBO_VISION_PYTHON)")

W, H, F = 1280, 720, 700.0
K = [[F, 0, (W - 1) / 2], [0, F, (H - 1) / 2], [0, 0, 1]]
# The bench camera as mounted now: above and behind the near end of the board, looking along and down it.
T_LAB_CAM = g.look_at([0.3, -1.0, 1.4], [0.3, 0.5, 0.0])
# A pipeline fixture, not the printed tag: large enough for the 720p view to resolve along the whole arc.
ROVER_TAG = {"size": 100.0, "center": [20.0, -10.0, 150.0], "normal": [0, 0, 1], "up": [1, 0, 0]}


def layout(**over) -> dict:
    cfg = json.loads(lab.TAGS_JSON.read_text())
    cfg["robots"]["rover"]["tags"] = {"30": ROVER_TAG}
    cfg.update(over)
    return cfg


def calibration() -> dict:
    return {"camera": "bench", "image_size": [W, H], "K": K, "dist": [0, 0, 0, 0, 0], "method": "synthetic"}


def tag_plane(tag_id: int, size_mm: float, T_lab_tag: np.ndarray) -> dict:
    return {"kind": "tag", "id": tag_id, "size_m": size_mm * g.MM,
            "T_cam": (g.inv(T_LAB_CAM) @ T_lab_tag).tolist()}


def rover_pose(x: float, y: float, yaw: float) -> np.ndarray:
    return g.from_rt(g.rot_z(yaw), [x, y, 0.0])


def camera_k(w: int, h: int, f: float) -> list[list[float]]:
    return [[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1]]


def scene(planes: list[dict], seed: int, w: int = W, h: int = H, f: float = F) -> dict:
    return {"size": [w, h], "K": camera_k(w, h, f), "blur": 0.8, "noise": 3, "seed": seed, "planes": planes}


def rover_scenes(path: list[tuple[float, float, float]], reference: bool | list[bool] = True, size: float = 100.0,
                 wh: tuple[int, int] = (W, H), f: float = F) -> list[dict]:
    ref = tag_plane(20, 150.0, g.tag_pose([0, 0, 0], [0, 0, 1], [0, 1, 0]))
    out = []
    for n, (x, y, yaw) in enumerate(path):
        show_ref = reference[n] if isinstance(reference, list) else reference
        rover = tag_plane(30, size, rover_pose(x, y, yaw) @ g.tag_entry_pose(ROVER_TAG))
        out.append(scene(([ref] if show_ref else []) + [rover], n, *wh, f))
    return out


def render(scenes: list[dict], tmp_path: Path) -> list[bytes]:
    d = tmp_path / "frames"
    (tmp_path / "scenes.json").write_text(json.dumps(scenes))
    subprocess.run([VISION, "-m", "robo.lab.synth", str(tmp_path / "scenes.json"), str(d)], check=True,
                   env=lab.vision_env(), cwd=lab.REPO, capture_output=True)
    return [(d / f"{n}.jpg").read_bytes() for n in range(len(scenes))]


def arc(n: int = 12) -> list[tuple[float, float, float]]:
    """A drive along an arc across the board, heading along it."""
    out = []
    for k in range(n):
        a = math.radians(-60 + 120 * k / (n - 1))
        x, y = 0.3 + 0.45 * math.sin(a), 0.55 - 0.45 * math.cos(a) + 0.3
        out.append((x, y, math.degrees(a)))
    return out


def check_pose(p: dict, truth: tuple[float, float, float], pos_mm: float = 25.0, yaw_deg: float = 2.0) -> None:
    x, y, yaw = truth
    err = math.hypot(p["xyz_m"][0] - x, p["xyz_m"][1] - y) * 1000
    assert err < pos_mm, f"position {p['xyz_m'][:2]} vs {(x, y)}: {err:.1f} mm"
    assert g.angle_deg(p["yaw_deg"], yaw) < yaw_deg, f"heading {p['yaw_deg']:.2f} vs {yaw:.2f}"
    assert abs(p["xyz_m"][2]) < 0.03 and p["tilt_deg"] < 5, "the rover's origin is on the floor, upright"


# --- geometry (numpy only) ----------------------------------------------------------------------------------------


def test_tag_frames_and_headings():
    T = g.tag_pose([0, 0, 150], [0, 0, 1], [1, 0, 0])   # flat on top, arrow forward
    R = T[:3, :3]
    assert np.allclose(R @ R.T, np.eye(3)) and np.isclose(np.linalg.det(R), 1)
    assert np.allclose(R[:, 0], [0, -1, 0]), "the tag's x (right of its arrow) is the robot's right"
    assert np.allclose(T[:3, 3], [0, 0, 0.15])
    for yaw in (-170, -45, 0, 30, 90, 179):
        Rz = g.rot_z(yaw) @ g.rot_x(3)
        assert g.angle_deg(g.yaw_deg(Rz), yaw) < 1e-6
        w, x, y, z = g.quaternion(Rz)
        assert w >= 0 and np.isclose(w * w + x * x + y * y + z * z, 1)
        assert np.isclose(2 * math.degrees(math.atan2(math.hypot(x, y, z), w)),
                          math.degrees(math.acos((np.trace(Rz) - 1) / 2)))
    assert np.isclose(g.tilt_deg(g.rot_x(10)), 10)
    cam = g.look_at([0, -1, 1], [0, 0, 0])
    assert np.allclose(cam[:3, 2], g.unit([0, 1, -1])), "an OpenCV camera looks along its z"


def test_lab_keys_have_their_message_types(monkeypatch):
    monkeypatch.setenv("ROBO_NS", "robo")
    assert bus.lab_pose_key("rover") == "robo/lab/pose/rover"
    assert bus.lab_tags_key("emeet") == "robo/lab/camera/emeet/tags"
    assert bus.message_type("robo/lab/pose/rover") is pb.LabPose
    assert bus.message_type("robo/lab/camera/emeet/tags") is pb.LabTags
    assert bus.topic_of("robo/lab/pose/rover") == (None, "lab/pose/rover"), "not a robot's own topic"


def test_the_layout_names_each_tag_once_and_measurements_replace_entries(tmp_path):
    cfg = lab.load_layout(override=tmp_path / "none.json")
    assert cfg["family"] == "tag36h11"
    ids = [int(i) for i in cfg["reference"]["tags"]] + cfg["reference"]["spare_ids"]
    for r in cfg["robots"].values():
        ids += [int(i) for i in r["tags"]] + r.get("spare_ids", [])
    b = cfg["calibration_board"]
    board = list(range(b["first_id"], b["first_id"] + b["squares"][0] * b["squares"][1] // 2))
    assert len(ids) == len(set(ids)) and not set(ids) & set(board), "an id has one meaning"
    assert "20" in cfg["reference"]["tags"] and "30" in cfg["robots"]["rover"]["tags"]
    over = tmp_path / "lab-tags.json"
    over.write_text(json.dumps({"robots": {"rover": {"tags": {"30": {"size": 98.5, "center": [5, 0, 172],
                                                                    "normal": [0, 0, 1], "up": [1, 0, 0]}}}}}))
    m = lab.load_layout(override=over)
    assert m["robots"]["rover"]["tags"]["30"]["center"] == [5, 0, 172]
    assert "biped" in m["robots"] and "20" in m["reference"]["tags"], "the rest is kept"


# --- the vision worker ------------------------------------------------------------------------------------------


def worker_config(**kw) -> dict:
    return {"camera": "bench", "layout": layout(), "nominal": {"diagonal_fov_deg": 90.0},
            "calibration": calibration(), **kw}


@needs_cv
def test_worker_finds_the_rover_along_its_path(tmp_path):
    from robo.lab.tags import VisionWorker
    path = arc()
    jpegs = render(rover_scenes(path), tmp_path)
    w = VisionWorker(VISION, worker_config())
    try:
        results = [w.process(j, 1_000_000_000 * (n + 1)) for n, j in enumerate(jpegs)]
    finally:
        w.close()
    for r, truth in zip(results, path):
        assert r["located"] and r["calibrated"] and r["reference_ids"] == [20]
        assert {t["id"]: t["role"] for t in r["tags"]} == {20: "reference", 30: "robot:rover"}
        assert np.linalg.norm(np.array(r["camera_xyz_m"]) - T_LAB_CAM[:3, 3]) < 0.05, "the camera, located"
        check_pose(r["robots"]["rover"], truth)
        assert not r["robots"]["rover"]["ambiguous"]


def rover_tag_run(tmp_path: Path, size: float, wh: tuple[int, int], f: float) -> dict:
    """The rover's printed tag along the arc: how many poses were found, its edge in px, the errors."""
    from robo.lab.tags import VisionWorker
    path = arc(24)
    entry = {**ROVER_TAG, "size": size}
    cal = {"camera": "bench", "image_size": list(wh), "K": camera_k(*wh, f), "dist": [0] * 5, "method": "synthetic"}
    cfg = layout()
    cfg["robots"]["rover"]["tags"] = {"30": entry}
    w = VisionWorker(VISION, {"camera": "bench", "layout": cfg, "nominal": {"diagonal_fov_deg": 90.0},
                              "calibration": cal})
    try:
        frames = render(rover_scenes(path, size=size, wh=wh, f=f), tmp_path)
        res = [w.process(j, 1_000_000_000 * (n + 1)) for n, j in enumerate(frames)]
    finally:
        w.close()
    pos, yaw, px = [], [], []
    for r, (x, y, a) in zip(res, path):
        if "rover" in r["robots"]:
            p = r["robots"]["rover"]
            pos.append(math.hypot(p["xyz_m"][0] - x, p["xyz_m"][1] - y) * 1000)
            yaw.append(g.angle_deg(p["yaw_deg"], a))
            px.append(next(t["size_px"] for t in r["tags"] if t["id"] == 30))
    return {"poses": len(path), "found": len(pos), "px": px, "pos": pos, "yaw": yaw}


@needs_cv
def test_the_printed_rover_tag_is_accurate_at_1080p_and_not_seen_at_720p(tmp_path, capsys):
    size = json.loads(lab.TAGS_JSON.read_text())["robots"]["rover"]["tags"]["30"]["size"]
    assert size * 10 / 8 <= 50.8, "the tag and its one-module white border fit a 2 in square"
    for sub in ("720", "1080"):
        (tmp_path / sub).mkdir()
    low = rover_tag_run(tmp_path / "720", size, (W, H), F)
    high = rover_tag_run(tmp_path / "1080", size, (1920, 1080), F * 1.5)
    with capsys.disabled():
        for name, r in (("1280x720", low), ("1920x1080", high)):
            if r["found"]:
                print(f"\nrover tag {size:g} mm at {name}: found {r['found']}/{r['poses']}, edge "
                      f"{min(r['px']):.1f}-{max(r['px']):.1f} px; position median {np.median(r['pos']):.1f} mm, "
                      f"worst {max(r['pos']):.1f} mm; heading median {np.median(r['yaw']):.2f} deg, "
                      f"worst {max(r['yaw']):.2f} deg")
            else:
                print(f"\nrover tag {size:g} mm at {name}: found 0/{r['poses']}")
    assert low["found"] <= low["poses"] // 4, "below the detector's 12 px floor along the arc at 720p"
    assert high["found"] >= high["poses"] * 0.9
    assert np.median(high["pos"]) < 30 and max(high["pos"]) < 200 and max(high["yaw"]) < 5.0


@needs_cv
def test_hidden_reference_keeps_the_camera_fix_and_a_moved_camera_is_noticed(tmp_path):
    from robo.lab.tags import VisionWorker
    path = arc(6)
    jpegs = render(rover_scenes(path, reference=[True, True, False, False, False, False]), tmp_path)
    w = VisionWorker(VISION, worker_config())
    try:
        rs = [w.process(j, 1_000_000_000 * (n + 1)) for n, j in enumerate(jpegs)]
        assert all(r["located"] for r in rs), "a fixed camera keeps its fix while a robot hides the reference"
        assert rs[-1]["reference_age_s"] == pytest.approx(4.0) and rs[1]["reference_age_s"] == 0
        for r, truth in zip(rs, path):
            check_pose(r["robots"]["rover"], truth)
        late = w.process(jpegs[-1], 1_000_000_000 * 70)
        assert not late["located"] and "rover" not in late["robots"], "after reference_hold_s it is not trusted"
    finally:
        w.close()


@needs_cv
def test_without_a_calibration_the_intrinsics_are_nominal_and_say_so(tmp_path):
    from robo.lab.tags import VisionWorker
    jpegs = render(rover_scenes(arc(3)), tmp_path)
    w = VisionWorker(VISION, worker_config(calibration=None))
    try:
        r = w.process(jpegs[1], 1)
    finally:
        w.close()
    assert r["located"] and not r["calibrated"] and "nominal" in r["camera_note"]
    assert "rover" in r["robots"], "still a pose, flagged as from nominal intrinsics"


# --- on the wire -------------------------------------------------------------------------------------------------


class Net:
    def __init__(self, monkeypatch):
        self.ns = f"t_labtags_{os.getpid()}_{time.monotonic_ns() % 10**6}"
        port = free_port()
        monkeypatch.setenv("ROBO_NS", self.ns)
        monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
        monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
        self.pub = bus.Bus()
        monkeypatch.delenv("ROBO_ZENOH_LISTEN")
        monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
        # Each peer listens on a loopback port of its own, so gossip can link the logger and the tag service
        # directly (they talk through no one; docs/interfaces.md §1).
        self.logbus = bus.Bus(listen=["tcp/127.0.0.1:0"])
        self.tagbus = bus.Bus(listen=["tcp/127.0.0.1:0"])

    def close(self):
        for b in (self.tagbus, self.logbus, self.pub):
            b.close()


@pytest.fixture
def net(monkeypatch):
    n = Net(monkeypatch)
    yield n
    n.close()


def wait_for(cond, timeout=20.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


@needs_cv
def test_service_publishes_each_pose_at_its_frame_time_and_the_logger_records_it(net, tmp_path, monkeypatch):
    from robo.lab.tags import TagService
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "settings"))
    (tmp_path / "settings" / "lab-cameras").mkdir(parents=True)
    (tmp_path / "settings" / "lab-cameras" / "bench.json").write_text(json.dumps(calibration()))
    path = arc(10)
    src = JpegListSource(render(rover_scenes(path), tmp_path), fps=8, path=f"/lab-{uuid.uuid4().hex}")
    poses: list[pb.LabPose] = []
    tags: list[pb.LabTags] = []
    states: list[pb.SessionState] = []
    net.pub.subscribe(f"{net.ns}/lab/pose/*", lambda k, m: poses.append(m))
    net.pub.subscribe(f"{net.ns}/lab/camera/*/tags", lambda k, m: tags.append(m))
    net.pub.subscribe(bus.session_key("state"), lambda k, m: states.append(m))
    rec = Recorder(net.logbus, tmp_path / "sessions", idle_s=60.0, preroll_s=1.0)
    rec.start()
    svc = TagService(net.tagbus, {"bench": src.url}, VISION, max_fps=10, layout=lambda: layout())
    svc.start()
    try:
        assert wait_for(lambda: states), "the logger never linked"
        time.sleep(1.5)
        assert not poses and src.connections == 0, \
            f"nothing is read while the logger is not recording (other requests to its port: {src.strays})"
        # A note is activity: the logger starts recording (sent until it says so, as a first message on a new key
        # may go before the link has learnt of its subscriber).
        assert wait_for(lambda: (net.pub.publish(bus.session_key("note"), pb.Note(author="test", text="go")),
                                 any(s.recording for s in states))[-1]), "the logger never started recording"
        assert wait_for(lambda: len(poses) >= 12, timeout=45), f"poses: {len(poses)}, frames tagged: {len(tags)}"
    finally:
        svc.stop()
        rec.stop()
        src.close()
    for m in poses:
        n = src.sent[m.header.source_time_ns]   # the frame this pose's time names
        assert m.robot_id == "rover" and m.camera == "bench" and m.timestamp_source == "camera"
        assert m.calibrated and list(m.tag_ids) == [30] and list(m.reference_ids) == [20] and not m.ambiguous
        q = np.array([m.qw, m.qx, m.qy, m.qz])
        assert np.isclose(np.linalg.norm(q), 1)
        check_pose({"xyz_m": [m.x_m, m.y_m, m.z_m], "yaw_deg": m.yaw_deg, "tilt_deg": 0.0}, path[n])
        assert m.rms_px < 2.0
    assert tags and all(t.located and t.width == W and t.height == H for t in tags)
    assert all(t.header.source_time_ns in src.sent for t in tags)
    assert {tuple((x.id, x.role) for x in t.tags) for t in tags} == {((20, "reference"), (30, "robot:rover"))}
    assert max(t.process_ms for t in tags) < 2000
    # The logger recorded them, typed, at their source times.
    (session,) = [p for p in (tmp_path / "sessions").iterdir() if p.is_dir()]
    recorded = [r for r in reader.iter_messages(session) if "/lab/" in r.key]
    assert {r.key for r in recorded} == {f"{net.ns}/lab/pose/rover", f"{net.ns}/lab/camera/bench/tags"}
    rp = [r for r in recorded if r.key.endswith("/pose/rover")]
    assert rp and all(isinstance(r.message, pb.LabPose) and r.schema == "robo.v1.LabPose"
                      and r.publish_time == r.message.header.source_time_ns for r in rp)


@needs_cv
def test_service_lets_go_of_the_camera_when_recording_stops(net, tmp_path, monkeypatch):
    from robo.lab.tags import TagService
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "settings"))
    src = JpegListSource(render(rover_scenes(arc(4)), tmp_path), fps=8, stamps=False)
    poses: list[pb.LabPose] = []
    net.pub.subscribe(f"{net.ns}/lab/pose/*", lambda k, m: poses.append(m))
    svc = TagService(net.tagbus, {"bench": src.url}, VISION, layout=lambda: layout())
    svc.start()
    try:
        def recording(on: bool) -> None:
            net.pub.publish(bus.session_key("state"), pb.SessionState(recording=on, session_id="s1",
                                                                      path=str(tmp_path)))
        assert wait_for(lambda: (recording(True), bool(poses))[-1])
        assert all(not p.calibrated and p.timestamp_source == "receipt" for p in poses), "nominal; relay frames"
        assert src.clients == 1
        assert wait_for(lambda: (recording(False), src.clients == 0)[-1]), "the stream is let go when recording pauses"
        n = len(poses)
        time.sleep(1.0)
        assert len(poses) <= n + 1, "no more poses once the camera is let go"
    finally:
        svc.stop()
        src.close()


# --- calibration -------------------------------------------------------------------------------------------------


@needs_cv
def test_charuco_calibration_recovers_the_focal_length(tmp_path):
    f, cx, cy = 650.0, 640.3, 355.2
    rng = np.random.default_rng(3)
    b = json.loads(lab.TAGS_JSON.read_text())["calibration_board"]
    scenes = []
    for i in range(24):
        z = rng.uniform(0.45, 0.9)
        R = g.rot_x(180 + rng.uniform(-35, 35)) @ g.rot_y(rng.uniform(-35, 35)) @ g.rot_z(rng.uniform(-20, 20))
        T = g.from_rt(R, [rng.uniform(-0.25, 0.25) * z / 0.6, rng.uniform(-0.12, 0.12) * z / 0.6, z])
        scenes.append({"size": [W, H], "K": [[f, 0, cx], [0, f, cy], [0, 0, 1]], "blur": 0.6, "noise": 2, "seed": i,
                       "planes": [{"kind": "charuco", "squares": b["squares"], "square_m": b["square"] * g.MM,
                                   "marker_m": b["marker"] * g.MM, "first_id": b["first_id"], "T_cam": T.tolist()}]})
    frames = render(scenes, tmp_path)
    paths = []
    for n, j in enumerate(frames):
        paths.append(tmp_path / f"{n}.jpg")
        paths[-1].write_bytes(j)
    out = tmp_path / "cal.json"
    subprocess.run([VISION, "-m", "robo.lab.calibrate", "--camera", "bench", "--frames", *map(str, paths),
                    "--out", str(out)], check=True, env=lab.vision_env(), cwd=lab.REPO, capture_output=True)
    cal = json.loads(out.read_text())
    assert cal["method"] == "charuco" and cal["image_size"] == [W, H] and cal["views"] >= 10
    assert cal["K"][0][0] == pytest.approx(f, rel=0.02) and cal["K"][1][1] == pytest.approx(f, rel=0.02)
    assert cal["K"][0][2] == pytest.approx(cx, abs=5) and cal["K"][1][2] == pytest.approx(cy, abs=5)
    assert cal["rms_px"] < 0.5


@needs_cv
def test_focal_length_from_two_measured_reference_tags(tmp_path):
    ref = {"20": {"size": 150.0, "center": [0, 0, 0], "normal": [0, 0, 1], "up": [0, 1, 0]},
           "21": {"size": 150.0, "center": [600, 0, 0], "normal": [0, 0, 1], "up": [0, 1, 0]}}
    planes = [tag_plane(int(i), 150.0, g.tag_entry_pose(e)) for i, e in ref.items()]
    frames = render([scene(planes, n) for n in range(4)], tmp_path)
    for n, j in enumerate(frames):
        (tmp_path / f"r{n}.jpg").write_bytes(j)
    lay = layout()
    lay["reference"]["tags"] = ref
    (tmp_path / "layout.json").write_text(json.dumps(lay))
    out = tmp_path / "cal.json"
    subprocess.run([VISION, "-m", "robo.lab.calibrate", "--camera", "bench", "--from-reference",
                    "--layout", str(tmp_path / "layout.json"), "--frames",
                    *[str(tmp_path / f"r{n}.jpg") for n in range(4)], "--out", str(out)],
                   check=True, env=lab.vision_env(), cwd=lab.REPO, capture_output=True)
    cal = json.loads(out.read_text())
    assert cal["method"] == "reference-plane" and cal["reference_ids"] == [20, 21]
    assert cal["K"][0][0] == pytest.approx(F, rel=0.03)
