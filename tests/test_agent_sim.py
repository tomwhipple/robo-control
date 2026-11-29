"""The agent interface end to end: a scripted MCP client drives the rover's simulated stack (the MuJoCo twin
with the firmware core, roverd, the logger) to a described target, and a test controller with the human
role pre-empts it. The server is `python -m robo.agent --sim`, found through the simulator registry as an
MCP client would start it; the client speaks MCP to it over stdio."""
import json
import os
import signal
import subprocess
import sys
import time
import uuid
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus, launch, registry
from robo.agent.client import Client, result_text
from robo.controller import INTENT_HZ
from robo.testing.wire import free_port

ROVER = launch.robot_repo("rover")
PERIOD = 1.0 / INTENT_HZ
WALL_X = 2.5            # the inner face of the twin's east wall (sim/rover.xml), straight ahead of the start pose
TARGET_CM = (100, 130)  # "stop facing the east wall, 100 to 130 cm from it"
pytestmark = [
    pytest.mark.timeout(240),
    pytest.mark.skipif(not (ROVER / "robo" / "robot.json").exists(), reason=f"no rover repo at {ROVER}"),
]
# The twin renders its cameras on the CPU (Mesa's software EGL), never on a GPU.
SOFTWARE_GL = {"MUJOCO_GL": "egl", "__EGL_VENDOR_LIBRARY_FILENAMES": "/usr/share/glvnd/egl_vendor.d/50_mesa.json",
               "EGL_PLATFORM": "surfaceless", "LIBGL_ALWAYS_SOFTWARE": "1", "CUDA_VISIBLE_DEVICES": ""}
RENDER = sys.platform == "darwin" or Path(SOFTWARE_GL["__EGL_VENDOR_LIBRARY_FILENAMES"]).exists()


def wait_until(cond, timeout: float, what: str):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = cond()
        if value:
            return value
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


def pose(run_dir: Path) -> dict:
    for _ in range(20):
        try:
            return json.loads((run_dir / "pose.json").read_text())
        except (OSError, ValueError):
            time.sleep(0.02)
    raise AssertionError("pose file unreadable")


@pytest.fixture
def stack(tmp_path):
    assert (ROVER / "build" / "roverd" / "roverd").exists(), "the rover is not built: make rover-built"
    port = free_port()
    ns = "t_agent_" + uuid.uuid4().hex[:8]
    cfg, sessions = tmp_path / "cfg", tmp_path / "sessions"
    clean = {k: v for k, v in os.environ.items() if not k.startswith("ROBO_ZENOH_")}
    env = launch.stack_env(dict(clean, ROBO_NS=ns, ROBO_CONFIG_DIR=str(cfg), QT_QPA_PLATFORM="offscreen"))
    if RENDER and sys.platform != "darwin":
        env.update(SOFTWARE_GL)
    twin = "--start 0 0 0" + ("" if RENDER else " --no-render")
    proc = subprocess.Popen(
        [sys.executable, "-m", "robo.launch", "--robot", "rover", "--sim", "--no-console", "--no-build",
         "--bus-port", str(port), "--run-dir", str(tmp_path), "--extra", f"twin={twin}",
         "--extra", f"logger=--dir {sessions}"],
        env=env, cwd=launch.CHECKOUT, stdout=open(tmp_path / "launch.out", "w"), stderr=subprocess.STDOUT)
    try:
        wait_until(lambda: (tmp_path / "pose.json").exists() or proc.poll() is not None, 120, "the twin")
        assert proc.poll() is None, (tmp_path / "launch.out").read_text()
        [sim] = wait_until(lambda: registry.running_sims(cfg), 60, "the simulator record")
        b = bus.Bus(connect=[sim.endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
        server_env = launch.stack_env(dict(clean, ROBO_NS=ns, ROBO_CONFIG_DIR=str(cfg)))
        yield b, ns, tmp_path, server_env
        b.close()
    finally:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(20)
        except subprocess.TimeoutExpired:
            proc.kill()


class Human:
    """A test controller with the human role: takes control and streams Intents at 20 Hz."""

    def __init__(self, b: bus.Bus, ns: str):
        self.bus, self.id = b, "console-" + uuid.uuid4().hex[:6]
        self.key = lambda t: f"{ns}/robot/rover/{t}"  # noqa: E731

    def take(self):
        self.bus.publish(self.key("control/request"), pb.ControlRequest(
            controller_id=self.id, role=pb.ROLE_HUMAN, action=pb.ControlRequest.ACTION_TAKE, label="test console"))

    def intent(self, **channels):
        self.bus.publish(self.key("cmd/intent"), pb.Intent(controller_id=self.id, channels=channels))

    def release(self):
        self.bus.publish(self.key("control/request"), pb.ControlRequest(
            controller_id=self.id, role=pb.ROLE_HUMAN, action=pb.ControlRequest.ACTION_RELEASE, label="test console"))


def test_an_agent_drives_the_twin_to_a_described_target_and_a_console_pre_empts_it(stack):
    b, ns, run_dir, server_env = stack
    seen: dict = {"intents": [], "requests": [], "control": []}
    b.subscribe(f"{ns}/robot/rover/cmd/intent", lambda k, m: seen["intents"].append((time.monotonic(), m)))
    b.subscribe(f"{ns}/robot/rover/control/request", lambda k, m: seen["requests"].append((time.monotonic(), m)))
    b.subscribe(f"{ns}/robot/rover/control/state", lambda k, m: seen["control"].append((time.monotonic(), m)))
    b.subscribe(f"{ns}/robot/rover/state", lambda k, m: seen.__setitem__("state", m))
    wait_until(lambda: seen.get("state") is not None and seen["state"].mode == "IDLE", 30, "an IDLE State")
    wait_until(lambda: seen["control"] and seen["control"][-1][1].holder_id == "" and
               not seen["control"][-1][1].stopped, 5, "free control")

    c = Client([sys.executable, "-m", "robo.agent", "--sim"], env=server_env, cwd=launch.CHECKOUT,
               stderr=open(run_dir / "agent.err", "w"), name="scripted-agent")
    try:
        robots = c.call("list_robots")["structuredContent"]["robots"]
        assert [(r["id"], r["simulated"], r["drivable"]) for r in robots] == [("rover", True, True)], robots
        assert robots[0]["cameras"] == ["mast", "overview"]
        if RENDER:
            frame = c.call("get_camera_frame", {"robot": "rover", "camera": "mast"}, timeout=30)
            assert not frame["isError"], result_text(frame)
            img = next(x for x in frame["content"] if x["type"] == "image")
            assert img["mimeType"] == "image/jpeg" and len(img["data"]) > 1000

        # The described target: "stop facing the east wall, 100 to 130 cm from it". The scripted agent drives
        # in short bounded steps, reading the range sensor between them, as a model would.
        start = pose(run_dir)
        steps = 0
        while True:
            st = c.call("read_state", {"robot": "rover"})["structuredContent"]["state"]
            rng = st["sensors"]["range"]
            assert rng is not None, st
            if rng <= TARGET_CM[1]:
                break
            steps += 1
            assert steps < 20, "the agent did not get there"
            # About 0.15 m/s at linear 0.5 (the tool's description); aim short and look again.
            seconds = max(0.3, min(4.0, (rng - sum(TARGET_CM) / 2) / 100 / 0.15 * 0.8))
            d = c.call("drive", {"robot": "rover", "linear": 0.5, "seconds": seconds}, timeout=30)
            assert d["structuredContent"]["outcome"] == "done", result_text(d)
        time.sleep(0.5)
        final = pose(run_dir)
        assert TARGET_CM[0] <= rng <= TARGET_CM[1], rng
        assert TARGET_CM[0] / 100 <= WALL_X - final["x"] <= TARGET_CM[1] / 100 + 0.2, final
        assert abs(final["y"] - start["y"]) < 0.15 and abs(final["yaw_deg"]) < 10, final
        assert final["left_pwm"] == 0 and final["right_pwm"] == 0
        assert seen["control"][-1][1].holder_id == "", "control is released between drives"

        # Pre-emption: the agent backs away for 6 s; a console takes control after 1 s.
        rid = c.start_call("drive", {"robot": "rover", "linear": -0.3, "seconds": 6})
        held = wait_until(lambda: next((m for _, m in reversed(seen["control"][-3:])
                                        if m.holder_id.startswith("agent-")), None), 5, "the agent's control")
        agent_id = held.holder_id
        assert held.holder_label == "scripted-agent (MCP)" and held.holder_role == pb.ROLE_AGENT
        time.sleep(1.0)
        h = Human(b, ns)
        h.take()
        t_grant = wait_until(lambda: next((t for t, m in seen["control"] if m.holder_id == h.id), None), 2,
                             "the console's control")
        for _ in range(30):
            h.intent(linear=0.0, angular=0.5)
            time.sleep(PERIOD)
        d = c.wait(rid, 10)
        assert d["structuredContent"]["outcome"] == "preempted", result_text(d)
        assert "test console (human)" in result_text(d)
        late = [t - t_grant for t, m in seen["intents"] if m.controller_id == agent_id and t >= t_grant]
        assert len(late) <= 1 and all(x < PERIOD + 0.05 for x in late), f"agent Intents after the grant: {late}"
        assert [m.action for _, m in seen["requests"] if m.controller_id == agent_id][-1] == \
            pb.ControlRequest.ACTION_TAKE, "a pre-empted agent neither re-takes nor releases"
        yaw0 = pose(run_dir)["yaw_deg"]
        for _ in range(20):
            h.intent(linear=0.0, angular=0.5)
            time.sleep(PERIOD)
        assert abs(pose(run_dir)["yaw_deg"] - yaw0) > 10, "the console drives the twin after the take"

        # While the console holds control, the agent does not ask for it.
        n_req = len(seen["requests"])
        r = c.call("drive", {"robot": "rover", "linear": 0.3, "seconds": 1})
        assert r["isError"] and "held by test console (human)" in result_text(r)
        time.sleep(0.3)
        assert not [m for _, m in seen["requests"][n_req:] if m.role == pb.ROLE_AGENT]
        h.release()

        # The session shows each tool call beside the telemetry.
        def session():     # the manifest is rewritten every 2 s
            time.sleep(0.5)
            q = c.call("query_session", {"session": "current", "limit": 200})
            assert not q["isError"], result_text(q)
            s = q["structuredContent"]
            texts = [n["text"] for n in s["notes"] if n["author"] == "agent:scripted-agent (MCP)"]
            return s if any(t.startswith("drive rover -> PRE-EMPTED") for t in texts) else None
        s = wait_until(session, 10, "the agent's tool calls in the session's notes")
        assert s["robots"]["rover"]["simulated"] and s["messages"] > 100
        assert s["event_counts"].get("CONTROL_TAKEN", 0) >= steps + 1
    finally:
        assert c.close() == 0
