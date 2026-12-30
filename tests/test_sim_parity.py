"""A simulated rover from the lab server is driven, watched and mapped like the real one (robo-control#153).

A client asks the lab simulator service for a new rover simulator (what New Connection does), takes control with the
console's own `Controller` (the gamepad's path: the same Intents), drives a square and sees: the twin's true pose move as
commanded, camera frames arrive and change, `MapStatus`, map tiles and the pose stream arrive and the map grows; then it
starts Explore and ends it with Stop. The service runs with its defaults (it renders). Judged on what happened, not on
exact timing: every wait is generous (a loaded machine runs the twin slower than real time).

A second test does the off-limits step with the console's own window (robo-control#98): a rectangle marked in the Map tab,
Explore keeps out of it by the twin's true path, and Save and Load keep it.

Needs the rover repo's recipe to start its mapper (rover-bot `robo/robot.json`, `launch.sim` with a `mapper`), and the stack
built for this checkout (`make rover-built`); it skips, saying so, without them.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.request import urlopen

import pytest
from PyQt6.QtCore import QPoint, QPointF, Qt
from PyQt6.QtGui import QWheelEvent
from PyQt6.QtWidgets import QApplication

import robo_v1_pb2 as pb
from robo import bus, labsim, launch, mapcontrol, robot_lock
from robo.console.mapmodel import MapModel
from robo.console.settings import Settings
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.controller import Controller, RobotDescription
from robo.endpoints import reachable_url
from robo.testing import procs
from robo.testing.fake_pad import FakePadBackend
from robo.testing.wire import free_port

REPO = Path(__file__).resolve().parents[1]
ROVER = launch.robot_repo("rover")
DESCRIPTION = ROVER / "robo" / "robot.json"
# The path assertion turns strict by itself once the rover checkout's mapper publishes MapTrail (rover-bot's
# feat/163-home-trail, "roverslam publishes map/trail"): its sources then have pi/slam/trail_wire.hpp (commit 35b7b92 there). Until then a trail is checked
# only if one arrives, and the pose stream is what draws the path.
MAPPER_PUBLISHES_TRAIL = (ROVER / "pi" / "slam" / "trail_wire.hpp").is_file()


def _recipe_has_mapper() -> bool:
    try:
        sim = json.loads(DESCRIPTION.read_text())["launch"]["sim"]
    except (OSError, ValueError, KeyError):
        return False
    return any(p.get("name") == "mapper" for p in sim)


def _recipe_keeps_keyframes() -> bool:
    """The recipe's mapper keeps keyframes (no `--no-keyframes`): then the simulator's labeller has pictures to name."""
    try:
        sim = json.loads(DESCRIPTION.read_text())["launch"]["sim"]
    except (OSError, ValueError, KeyError):
        return False
    return any(p.get("name") == "mapper" and "--no-keyframes" not in p.get("cmd", []) for p in sim)


# Keyframes and labels turn strict by themselves once the rover's recipe keeps keyframes (robo-control#153, Next 3).
RECIPE_KEYFRAMES = _recipe_keeps_keyframes()


class FakeOllama:
    """A stand-in for the lab server's Ollama, for the simulator's labeller: the model is served here (`/api/show`, so the
    picture may be sent, robo.egress) and every picture shows one chair standing on the floor in front of the rover. No GPU,
    no model: what is tested is the path keyframe -> labeller -> objects on the simulator's bus."""

    REPLY = json.dumps({"objects": [{"label": "chair", "box": [420, 560, 580, 900]}]})

    def __init__(self) -> None:
        self.chats = 0
        fake = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, body: dict) -> None:
                data = json.dumps(body).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                self._send({"models": []})

            def do_POST(self):
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
                if self.path == "/api/show":
                    return self._send({"details": {}})
                if self.path == "/api/generate":
                    return self._send({"done": True})
                fake.chats += 1
                self._send({"model": body.get("model", ""), "done_reason": "stop",
                            "message": {"role": "assistant", "content": FakeOllama.REPLY},
                            "total_duration": 10**8, "load_duration": 0, "prompt_eval_count": 1000, "eval_count": 30})

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()


def _skip_reason() -> str:
    if not DESCRIPTION.exists():
        return f"no rover repo at {ROVER}"
    if not _recipe_has_mapper():
        return f"the rover's simulator recipe ({DESCRIPTION}) starts no mapper yet"
    slam = robot_lock.build_dir("rover") / "roverslam" / "roverslam"
    if not slam.exists():
        return f"roverslam is not built for this checkout ({slam}): make rover-built"
    return ""


pytestmark = [pytest.mark.sim_parity, pytest.mark.timeout(900),
              pytest.mark.skipif(bool(_skip_reason()), reason=_skip_reason() or "ok")]

# Generous: a loaded machine runs the twin slower than real time, and rendering and the mapper take their share.
SLOW = 240.0


def wait_until(cond, timeout: float, what: str, poll: float = 0.1):
    began = time.monotonic()
    deadline = began + timeout
    while time.monotonic() < deadline:
        value = cond()
        if value:
            if time.monotonic() - began >= 10.0:       # (a gate's log says which wait made the test slow)
                print(f"waited {time.monotonic() - began:.0f} s for {what}")
            return value
        time.sleep(poll)
    raise AssertionError(f"timed out after {timeout:g} s waiting for {what}")


class Twin:
    """The twin's true pose (its --dump-pose-file), the ground truth of what the wheels did."""

    def __init__(self, path: Path) -> None:
        self.path = path

    def read(self) -> dict:
        for _ in range(50):
            try:
                return json.loads(self.path.read_text())
            except (OSError, ValueError):
                time.sleep(0.02)
        raise AssertionError(f"the twin's pose file {self.path} is unreadable")

    def xy(self) -> tuple[float, float]:
        p = self.read()
        return p["x"], p["y"]

    def yaw(self) -> float:
        return float(self.read()["yaw_deg"])


def angle_delta(a: float, b: float) -> float:
    """b - a in degrees, in (-180, 180]."""
    return (b - a + 180.0) % 360.0 - 180.0


class Camera:
    """Reads one MJPEG stream the way the console's pane does and keeps a digest of every frame."""

    def __init__(self, url: str) -> None:
        self.url = url
        self.digests: list[str] = []
        self.errors: list[str] = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                with urlopen(self.url, timeout=15) as resp:
                    while not self._stop.is_set():
                        length = 0
                        while True:
                            line = resp.readline()
                            if not line:
                                raise ConnectionError("stream ended")
                            if line.strip() == b"" and length:
                                break
                            if line.lower().startswith(b"content-length:"):
                                length = int(line.split(b":")[1])
                        data = resp.read(length)
                        if data[:2] == b"\xff\xd8":
                            self.digests.append(hashlib.md5(data).hexdigest())
            except Exception as err:  # noqa: BLE001 - the test judges what arrived
                self.errors.append(repr(err))
                self._stop.wait(1.0)

    def close(self) -> None:
        self._stop.set()


class Watcher:
    """Everything a console subscribes to, from the simulator's own bus."""

    def __init__(self, b: bus.Bus, robot_id: str, ns: str) -> None:
        self.lock = threading.Lock()
        self.bus, self.robot_id = b, robot_id
        self.info: pb.Info | None = None
        self.poses: list[tuple[float, float]] = []
        self.pose_flags: set[str] = set()
        self.trail: pb.MapTrail | None = None
        self.keyframes: list[pb.Keyframe] = []
        self.objects: pb.MapObjects | None = None
        self.model = MapModel()
        self.control = mapcontrol.MapControl(lambda c: b.publish(bus.map_command_key(robot_id), c), requester="sim_parity")
        self.holder = ""
        self.stopped = False
        b.subscribe(bus.robot_key(robot_id, "info"), self._info, pb.Info)
        b.subscribe(bus.pose_key(robot_id), self._pose, pb.PoseEstimate)
        b.subscribe(bus.map_tiles_key(robot_id), self._tiles, pb.MapTiles)
        b.subscribe(bus.map_trail_key(robot_id), self._trail, pb.MapTrail)
        b.subscribe(bus.map_status_key(robot_id), self._status, pb.MapStatus)
        b.subscribe(bus.robot_key(robot_id, "control/state"), self._control, pb.ControlState)
        b.subscribe(bus.map_keyframe_key(robot_id), self._keyframe, pb.Keyframe)
        b.subscribe(bus.map_objects_key(robot_id), self._objects, pb.MapObjects)

    def _info(self, _k, m) -> None:
        self.info = m

    def _pose(self, _k, m) -> None:
        with self.lock:
            self.poses.append((m.map_pose.x_m, m.map_pose.y_m))
            self.pose_flags.update(m.flags)

    def _tiles(self, _k, m) -> None:
        with self.lock:
            self.model.apply_tiles(m)

    def _trail(self, _k, m) -> None:
        self.trail = m

    def _keyframe(self, _k, m) -> None:
        with self.lock:
            self.keyframes.append(m)

    def _objects(self, _k, m) -> None:
        self.objects = m

    def fetch_trail(self) -> bool:
        """The whole path as the console asks for it (a query on map/trail, bridge.fetch_trail); True once it has points."""
        for m in self.bus.request_all(bus.map_trail_key(self.robot_id), pb.MapRequest(), pb.MapTrail, 3.0):
            self.trail = m
        return self.trail is not None and len(self.trail.x_mm) >= 4

    def _status(self, _k, m) -> None:
        with self.lock:
            self.control.apply_status(m)

    def _control(self, _k, m) -> None:
        self.holder, self.stopped = m.holder_id, m.stopped

    def tiles(self) -> int:
        with self.lock:
            return len(self.model.tile_keys())

    def pose_extent(self) -> tuple[float, float]:
        with self.lock:
            xs = [p[0] for p in self.poses]
            ys = [p[1] for p in self.poses]
        return (max(xs) - min(xs), max(ys) - min(ys)) if xs else (0.0, 0.0)

    def status(self) -> pb.MapStatus | None:
        with self.lock:
            return self.control.status


class Gamepad:
    """The console's input path without a window: `Controller` takes control and sends one Intent every 50 ms while
    motion is engaged, as the window's 20 Hz tick does for a stick or a key held."""

    def __init__(self, b: bus.Bus) -> None:
        self.ctl = Controller(b, RobotDescription.load(DESCRIPTION), label="sim parity test")
        self._run = threading.Event()
        self._run.set()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while self._run.is_set():
            self.ctl.tick()
            time.sleep(0.05)

    def take(self) -> None:
        self.ctl.take()
        wait_until(lambda: self.ctl.holds_control, 30, "control to be granted")
        self.push(0.0, 0.0)       # a stick must be seen neutral once after a take
        time.sleep(0.4)

    def push(self, linear: float, angular: float) -> None:
        self.ctl.set_motion("linear", linear)
        self.ctl.set_motion("angular", angular)
        self.ctl.set_motion_engaged(bool(linear or angular))

    def release(self) -> None:
        self.push(0.0, 0.0)
        self.ctl.release()

    def close(self) -> None:
        self._run.clear()
        self._thread.join(2)


def settle(twin: Twin) -> None:
    """Until the twin's pose has not changed for 1.5 s."""
    last, since = twin.xy(), time.monotonic()

    def still() -> bool:
        nonlocal last, since
        now = twin.xy()
        if math.hypot(now[0] - last[0], now[1] - last[1]) > 0.003:
            last, since = now, time.monotonic()
        return time.monotonic() - since > 1.5

    wait_until(still, 60, "the twin to stand still")


def drive_forward(pad: Gamepad, twin: Twin, metres: float) -> float:
    """The stick forward until the twin's true position is `metres` from where it was; returns how far it went."""
    x0, y0 = twin.xy()
    pad.push(0.6, 0.0)
    try:
        wait_until(lambda: math.hypot(twin.xy()[0] - x0, twin.xy()[1] - y0) >= metres, SLOW, f"a drive of {metres} m")
    finally:
        pad.push(0.0, 0.0)
    settle(twin)
    return math.hypot(twin.xy()[0] - x0, twin.xy()[1] - y0)


def turn_left(pad: Gamepad, twin: Twin, degrees: float) -> float:
    """The stick left until the twin's true heading has turned `degrees`; returns how far it turned."""
    yaw0, turned, last = twin.yaw(), 0.0, twin.yaw()

    def done() -> bool:
        nonlocal turned, last
        now = twin.yaw()
        turned += angle_delta(last, now)
        last = now
        return turned >= degrees

    pad.push(0.0, 0.6)
    try:
        wait_until(done, SLOW, f"a turn of {degrees} degrees", poll=0.05)
    finally:
        pad.push(0.0, 0.0)
    settle(twin)
    return abs(angle_delta(yaw0, twin.yaw()))


class TrueTrack(threading.Thread):
    """The twin's true path in the frame of the map that began where the twin stood when this was made, sampled every 50 ms."""

    def __init__(self, twin: Twin) -> None:
        super().__init__(daemon=True)
        self.twin, (self.x0, self.y0), self.yaw0 = twin, twin.xy(), math.radians(twin.yaw())
        self.points: list[tuple[float, float]] = [(0.0, 0.0)]
        self._halt = threading.Event()

    def run(self) -> None:
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        while not self._halt.wait(0.05):
            x, y = self.twin.xy()
            dx, dy = x - self.x0, y - self.y0
            self.points.append((c * dx + s * dy, c * dy - s * dx))

    def length(self) -> float:
        """How far it drove, in steps of 2 cm, so that a pose that trembles at rest adds nothing."""
        total, last = 0.0, self.points[0]
        for p in list(self.points):
            d = math.dist(last, p)
            if d >= 0.02:
                total, last = total + d, p
        return total

    def nearest(self, r: tuple[float, float, float, float]) -> float:
        """The least distance from the path to the rectangle (0: the path went into it)."""
        return min(distance(r, x, y) for x, y in list(self.points))

    def close(self) -> None:
        self._halt.set()
        self.join(5)


@pytest.fixture
def ollama():
    fake = FakeOllama()
    yield fake
    fake.close()


@pytest.fixture
def lab(monkeypatch, tmp_path, ollama):
    """The lab simulator service as a process on a private bus, started as the unit starts it (its defaults: renders; a
    labeller with each simulator, here asking a fake Ollama)."""
    port = free_port()
    ns = f"t_parity_{uuid.uuid4().hex[:8]}"
    monkeypatch.setenv("ROBO_NS", ns)
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.delenv("ROBO_ZENOH_LISTEN", raising=False)
    monkeypatch.delenv("ROBO_ZENOH_CONNECT", raising=False)
    env = {**os.environ, "ROBO_ZENOH_LISTEN": f"tcp/127.0.0.1:{port}", "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py",
           "ROBO_ROBOT_PATH_ROVER": str(ROVER), "MUJOCO_GL": os.environ.get("MUJOCO_GL", "egl"),
           "PYOPENGL_PLATFORM": os.environ.get("PYOPENGL_PLATFORM", "egl"), "OLLAMA_HOST": ollama.url,
           "ROBO_LABELLER_MODEL": "fake-vision:1"}
    runs = tmp_path / "runs"
    runs.mkdir()
    log = open(tmp_path / "service.log", "wb")
    proc = procs.popen(
        [sys.executable, "-m", "robo.labsim.service", "--robot", f"rover={ROVER}", "--loopback", "--no-build",
         "--no-logger", "--labeller", "--run-root", str(runs), "--start-timeout", "200"],
        env=env, cwd=REPO, stdout=log, stderr=subprocess.STDOUT)
    lab_bus = bus.Bus(connect=[f"tcp/127.0.0.1:{port}"], listen=["tcp/127.0.0.1:0"])
    client = labsim.Client(lab_bus, requester="pytest sim parity")
    try:
        assert client.service(60) is not None, (tmp_path / "service.log").read_text()
        yield client
    finally:
        client.close()
        lab_bus.close()
        procs.stop(proc, signal.SIGTERM, 60)
        log.close()


def test_a_new_rover_simulator_is_driven_seen_and_mapped_like_the_real_one(lab, monkeypatch, ollama):
    lab_ns = os.environ["ROBO_NS"]
    sim = lab.start("rover", timeout_s=300)
    namespace = sim.namespace
    monkeypatch.setenv("ROBO_NS", namespace)      # the keys of the simulator's robot are in its namespace, as in a console window
    try:
        assert not sim.no_render, "the lab service must render by default"
        twin = Twin(Path(sim.run_dir) / "pose.json")
        env = sim.bus_env()
        connect = env["ROBO_ZENOH_CONNECT"].split(",")
        b = bus.Bus(connect=connect, scouting=False, listen=["tcp/127.0.0.1:0"])
        watch = Watcher(b, "rover", namespace)
        pad = Gamepad(b)
        camera = None
        try:
            info = wait_until(lambda: watch.info, 60, "the robot's Info")
            assert info.simulated and {"mast", "overview"} <= set(info.cameras)
            camera = Camera(reachable_url(info.cameras["mast"], connect))

            # what a console has before anything is driven: the mapper's status, a pose, a first picture
            wait_until(lambda: watch.status() is not None and watch.control.present(), SLOW, "a MapStatus (the mapper is up)")
            assert watch.status().map_id
            wait_until(lambda: watch.poses, SLOW, "a pose from the mapper")
            wait_until(lambda: len(camera.digests) >= 3, SLOW, "camera frames from the rendering twin")
            assert not camera.errors or len(camera.digests) >= 3, camera.errors
            frames_before = len(camera.digests)
            tiles_before = watch.tiles()
            start = twin.xy()

            # a square, as the gamepad would drive it: forward, turn left a quarter, four times
            pad.take()
            legs = []
            for _ in range(4):
                legs.append(drive_forward(pad, twin, 0.5))
                assert turn_left(pad, twin, 80.0) > 60.0, "the turn did not turn"
            assert all(0.45 <= leg < 1.0 for leg in legs), f"the legs the twin's wheels drove: {legs}"
            end = twin.xy()
            # four sides and four quarter turns come back near where they began (loose: the turns overshoot a little)
            assert math.hypot(end[0] - start[0], end[1] - start[1]) < 1.2, (start, end)
            path = sum(legs)
            assert path >= 1.8

            # the picture changed as it drove
            digests = set(camera.digests[frames_before - 3:])
            assert len(camera.digests) > frames_before + 20, "the camera stopped sending frames while the rover drove"
            assert len(digests) >= 8, f"{len(digests)} different frames while the rover drove a square"

            # the map and the path
            wait_until(lambda: watch.pose_extent()[0] >= 0.3 and watch.pose_extent()[1] >= 0.3, SLOW,
                       "the pose stream to draw the square")
            assert watch.pose_flags.isdisjoint({"LOST"}), watch.pose_flags
            wait_until(lambda: watch.tiles() > tiles_before, SLOW, f"the map to grow past {tiles_before} tiles")
            # The mapper's path history (MapTrail) is the Map tab's drawn path where the mapper publishes it (rover-bot's
            # roverslam does not yet: this checks it when it does); the pose stream above is what draws the path otherwise.
            have_trail = watch.trail is not None or watch.fetch_trail()
            if MAPPER_PUBLISHES_TRAIL:
                assert have_trail, "roverslam publishes map/trail in this checkout, but no MapTrail with points arrived"
            if have_trail:
                xs, ys = list(watch.trail.x_mm), list(watch.trail.y_mm)
                assert max(xs) - min(xs) >= 300 and max(ys) - min(ys) >= 300, "the trail does not draw a square"

            # keyframes, whose pictures a console on another machine can fetch, and the objects the labeller names in them
            if RECIPE_KEYFRAMES:
                wait_until(lambda: watch.keyframes, SLOW, "a keyframe from the mapper")
                kf = watch.keyframes[0]
                with urlopen(reachable_url(kf.image_url, connect), timeout=10) as r:
                    assert r.read(2) == b"\xff\xd8", f"the keyframe at {kf.image_url} is not a JPEG"
                wait_until(lambda: watch.objects is not None and len(watch.objects.objects) > 0, SLOW,
                           f"the simulator's labeller to put an object on the map ({ollama.chats} pictures asked about)")
                assert watch.objects.objects[0].label == "chair"

            # Explore starts, the rover moves by itself, and Stop ends it
            pad.release()
            wait_until(lambda: not watch.holder, 30, "control to be free")
            before, faced = twin.xy(), twin.yaw()
            cmd = watch.control.explore(pb.ExploreLimits(time_limit_s=300))
            wait_until(lambda: watch.control.last_reply is not None and watch.status().reply_to == cmd.request_id, 60,
                       "the mapper's answer to Explore")
            assert watch.control.last_reply[0], f"Explore was refused: {watch.control.last_reply}"
            wait_until(lambda: watch.control.exploring, 60, "the status to say EXPLORING")
            mapper_log = Path(sim.run_dir) / "mapper.log"
            asked, said = time.monotonic(), len(mapper_log.read_text(errors="replace"))
            # A turn counts as well as a drive: after this square the explorer sometimes turns for a minute and a half, stopping at
            # every VISION_LOST, before a leg gets away. That Explore drives legs is the next test's.
            try:
                wait_until(lambda: math.hypot(twin.xy()[0] - before[0], twin.xy()[1] - before[1]) > 0.15
                           or abs(angle_delta(faced, twin.yaw())) > 30.0, SLOW, "the rover to move by itself")
            finally:
                if time.monotonic() - asked > 30:       # (the service removes the log with the simulator)
                    print("the mapper meanwhile:\n" + mapper_log.read_text(errors="replace")[said:][-20000:])
            stop = watch.control.stop_exploring()
            wait_until(lambda: watch.status().reply_to == stop.request_id, 60, "the mapper's answer to Stop")
            wait_until(lambda: not watch.control.exploring, 60, "the exploring run to end")
            wait_until(lambda: not watch.holder, 60, "the explorer to let control go")
            settle(twin)
        finally:
            if camera is not None:
                camera.close()
            pad.close()
            b.close()
    finally:
        monkeypatch.setenv("ROBO_NS", lab_ns)
        lab.stop(sim.id)
    # nothing of the simulator outlives its stop
    assert wait_until(lambda: not [p for p, _ in procs.marked(namespace, "ROBO_NS")], 60, "the stack's processes to be gone")


# The off-limits step (robo-control#98). The explorer does not take the same way every time, so the rectangle is marked when
# the rover has set out on a leg (its legs in this room are 0.4 m and longer): a square across its way, AHEAD_M in front of it.
AHEAD_M = 0.25
SIDE_M = 0.2                        # small, so that there is a way round it
ABANDONED = "the off-limits rectangles changed and the leg meets one: abandoned"      # roverslam's log (rover-bot pi/slam)
DRIVEN_M = 0.2                      # what it drives after that, unless the explorer finds no way on
# What the mapper promises (rover-bot docs/slam.md, pi/slam/grid_planner.hpp): a leg that would bring the body (0.10 m round
# the rover's centre) to a new rectangle is abandoned at once, and the next ones are planned 0.18 m clear of it, in its own map.
# The twin's true path is held to the body's radius less one map cell, for what the pose is off and the way it takes to stop.
KEPT_CLEAR_M = 0.05


def distance(r: tuple[float, float, float, float], x: float, y: float) -> float:
    """From a point to a rectangle (min x, min y, max x, max y); 0 inside."""
    return math.hypot(max(r[0] - x, 0.0, x - r[2]), max(r[1] - y, 0.0, y - r[3]))


def square_ahead(p: pb.Pose2D) -> tuple[float, float, float, float]:
    """The square on the robot's heading whose nearest point is AHEAD_M from it."""
    ahead, h = AHEAD_M, SIDE_M / 2
    while True:
        x, y = p.x_m + ahead * math.cos(p.yaw_rad), p.y_m + ahead * math.sin(p.yaw_rad)
        r = (x - h, y - h, x + h, y + h)
        if distance(r, p.x_m, p.y_m) >= AHEAD_M:
            return r
        ahead += 0.01


def test_a_rectangle_marked_in_the_map_tab_is_kept_out_of_and_kept_by_save_and_load(qtbot, lab, monkeypatch, tmp_path):
    """The console's window, offscreen, on a new simulator: Explore from the Map tab, a rectangle dragged there across the
    way the rover is driving, and the twin's true path stays out of it; Save, New map (which has no rectangle), and Load
    brings the rectangle back with the map."""
    lab_ns = os.environ["ROBO_NS"]
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    sim = lab.start("rover", timeout_s=300)
    namespace = sim.namespace
    monkeypatch.setenv("ROBO_NS", namespace)
    try:
        b = bus.Bus(connect=sim.bus_env()["ROBO_ZENOH_CONNECT"].split(","), scouting=False, listen=["tcp/127.0.0.1:0"])
        track = TrueTrack(Twin(Path(sim.run_dir) / "pose.json"))
        win = ConsoleWindow(RobotDescription.load(DESCRIPTION), b, label="sim parity console", pad_backend=FakePadBackend(),
                            settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
        t = win.map_tab
        slow = int(SLOW * 1000)

        def status() -> pb.MapStatus:
            return t.control.status or pb.MapStatus()

        try:
            win.resize(1600, 1200)
            win.show()
            qtbot.waitUntil(lambda: win.tabs.indexOf(t) >= 0, timeout=slow)
            win.tabs.setCurrentWidget(t)
            t.camera_box.setChecked(False)                      # nothing over the map where the mouse goes
            t.follow_box.setChecked(False)
            qtbot.waitUntil(lambda: t.model.pose is not None and t.model.has_data and t.mark_button.isEnabled()
                            and t.explore_button.isEnabled(), timeout=slow)
            track.start()
            map_id = status().map_id
            assert map_id and not status().off_limits

            # zoom out with the wheel until the floor a metre round the robot is in the picture
            middle = QPointF(t.canvas.rect().center())
            for _ in range(20):
                QApplication.sendEvent(t.canvas, QWheelEvent(
                    middle, QPointF(t.canvas.mapToGlobal(middle.toPoint())), QPoint(), QPoint(0, -120), Qt.MouseButton.NoButton,
                    Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.NoScrollPhase, False))
                if all(t.canvas.rect().contains(t.canvas.to_screen(x, y).toPoint()) for x in (-1, 1) for y in (-1, 1)):
                    break

            # Explore; asked again only while the robot says its state is not fresh enough yet (a loaded machine)
            t.explore_button.click()

            def exploring() -> bool:
                if not t.control.exploring and t.explore_button.isEnabled():
                    assert status().reply_refusal in (pb.REFUSAL_NONE, pb.REFUSAL_ROBOT_UNFIT), \
                        f"Explore was refused: {t.control.last_reply}"
                    t.explore_button.click()
                return t.control.exploring

            qtbot.waitUntil(exploring, timeout=slow)

            # the rover sets out: mark a square across its way as a person does, Mark and a drag on the map
            qtbot.waitUntil(lambda: status().activity == pb.ACTIVITY_DRIVING and track.length() >= 0.04, timeout=slow)
            square = square_ahead(t.model.pose.map_pose)
            a, z = (t.canvas.to_screen(*square[i:i + 2]).toPoint() for i in (0, 2))
            assert t.canvas.rect().contains(a) and t.canvas.rect().contains(z), "the place to mark is not in the picture"
            t.mark_button.click()
            qtbot.mousePress(t.canvas, Qt.MouseButton.LeftButton, pos=a)
            qtbot.mouseMove(t.canvas, z)
            qtbot.mouseRelease(t.canvas, Qt.MouseButton.LeftButton, pos=z)
            t.mark_button.click()
            qtbot.waitUntil(lambda: len(t.canvas.off_limits) == 1 and t.canvas.off_limits_pending is None, timeout=slow)
            marked = t.canvas.off_limits[0]
            assert marked == pytest.approx(square, abs=0.08)    # (grown to whole cells of 0.05 m, from whole pixels)

            # the mapper says that the leg would have met it and gives the leg up; then the rover drives on, and not into it, or
            # the run ends because the explorer has no other way to look
            mapper_log = Path(sim.run_dir) / "mapper.log"
            qtbot.waitUntil(lambda: ABANDONED in mapper_log.read_text(errors="replace"), timeout=slow)
            before = track.length()
            qtbot.waitUntil(lambda: not t.control.exploring or track.length() - before >= DRIVEN_M, timeout=slow)
            if t.control.exploring:
                t.stop_button.click()
                qtbot.waitUntil(lambda: status().explore_state == pb.EXPLORE_ENDED, timeout=slow)
            said = (f"marked {marked}, left the leg after {before:.2f} m, drove {track.length() - before:.2f} m more, no nearer than "
                    f"{track.nearest(marked):.3f} m; ended after {status().explore_time_s:.0f} s: {status().end_reason} {status().end_text}")
            print(said)
            assert status().end_reason in (pb.END_STOPPED_BY_REQUEST, pb.END_DONE) or status().end_text.startswith("open floor"), said
            assert track.nearest(marked) >= KEPT_CLEAR_M, said
            assert t.canvas.off_limits == [marked]

            # Save keeps it with the map; a new map has none; Load brings both back (the mapper restarts for each)
            t.map_name.setText("fenced")
            qtbot.waitUntil(t.save_button.isEnabled, timeout=slow)
            t.save_button.click()
            qtbot.waitUntil(lambda: "fenced" in status().saved_maps, timeout=slow)
            qtbot.waitUntil(t.new_map_button.isEnabled, timeout=slow)
            t.new_map_button.click()
            qtbot.waitUntil(lambda: status().map_id not in ("", map_id) and t.canvas.off_limits == [], timeout=slow)
            qtbot.waitUntil(t.load_button.isEnabled, timeout=slow)
            t.load_button.click()
            qtbot.waitUntil(lambda: status().map_id == map_id and t.canvas.off_limits == [marked], timeout=slow)
            assert status().map_name == "fenced"
        finally:
            track.close()
            win.shutdown()
            win.deleteLater()
            b.close()
    finally:
        monkeypatch.setenv("ROBO_NS", lab_ns)
        lab.stop(sim.id)
