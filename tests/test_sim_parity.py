"""A simulated rover from the lab server is driven, watched and mapped like the real one (robo-control#153).

A client asks the lab simulator service for a new rover simulator (what New Connection does), takes control with the
console's own `Controller` (the gamepad's path: the same Intents), drives a square and sees: the twin's true pose move as
commanded, camera frames arrive and change, `MapStatus`, map tiles and the pose stream arrive and the map grows; then it
starts Explore and ends it with Stop. The service runs with its defaults (it renders). Judged on what happened, not on
exact timing: every wait is generous (a loaded machine runs the twin slower than real time).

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

import robo_v1_pb2 as pb
from robo import bus, labsim, launch, mapcontrol, robot_lock
from robo.console.mapmodel import MapModel
from robo.controller import Controller, RobotDescription
from robo.endpoints import reachable_url
from robo.testing import procs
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
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = cond()
        if value:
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
            before = twin.xy()
            cmd = watch.control.explore(pb.ExploreLimits(time_limit_s=300))
            wait_until(lambda: watch.control.last_reply is not None and watch.status().reply_to == cmd.request_id, 60,
                       "the mapper's answer to Explore")
            assert watch.control.last_reply[0], f"Explore was refused: {watch.control.last_reply}"
            wait_until(lambda: watch.control.exploring, 60, "the status to say EXPLORING")
            wait_until(lambda: math.hypot(twin.xy()[0] - before[0], twin.xy()[1] - before[1]) > 0.15, SLOW,
                       "the rover to drive by itself")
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
