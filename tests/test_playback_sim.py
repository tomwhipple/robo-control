"""Evidence that playback works: a session driven in the rover's simulated stack, recorded by the logger, is
replayed into a fresh twin and reproduces the path.

Slow: marked playback_sim, run by `make playback-test` (and so by `make prepush`).

1. Stack A (the MuJoCo twin, roverd, and the logger) is driven by a scripted agent-role controller:
   forward, a turn on the spot, forward with the head turned. The twin's pose file is sampled at 10 Hz.
2. Stack B starts afresh from the same pose, without a logger. `python -m robo.playback` finds it through the
   simulator registry, as `make playback` does, and replays the session; it samples B's pose file the same way.
3. The two paths agree within the tolerances below, and the report's state comparison is sane.

Set PLAYBACK_REPORTS=<dir> to keep the report and both paths there.
"""
import json
import math
import os
import signal
import subprocess
import sys
import time
import uuid
from contextlib import contextmanager
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import launch, registry
from robo.controller import Controller, RobotDescription
from robo.logger.reader import list_sessions
from robo.playback import compare
from robo.testing import procs
from robo.testing.wire import free_port

ROVER = launch.robot_repo("rover")
pytestmark = [
    pytest.mark.playback_sim,
    pytest.mark.timeout(300),
    pytest.mark.skipif(not (ROVER / "robo" / "robot.json").exists(), reason=f"no rover repo at {ROVER}"),
]

START = (0.0, 0.0, 0.0)
# (seconds, linear, angular, pan): the scripted drive, about 0.5 m forward, a quarter turn, 0.4 m on.
SCRIPT = [(1.0, 0.0, 0.0, 0.0), (5.0, 0.35, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), (3.0, 0.0, 0.45, 0.0),
          (1.0, 0.0, 0.0, 0.0), (4.0, 0.35, 0.0, 25.0), (1.5, 0.0, 0.0, 25.0)]
# Tolerances of the replayed path against the recorded one (both from the twin's pose file). The twin
# is deterministic given its commands; what differs is the timing of 20 Hz ticks between two real-time runs.
MAX_POSITION_ERROR_M = 0.08
FINAL_POSITION_ERROR_M = 0.06
FINAL_HEADING_ERROR_DEG = 6.0
MIN_PATH_M = 0.6            # a drive that did not move would "match" anything
MAX_LAG_S = 0.25
MAX_HEADING_ERROR_DEG = 10.0   # at any sample; the negative controls use it too


def within(p: dict) -> bool:
    """The path comparison is inside every tolerance."""
    return (p["max_position_error_m"] <= MAX_POSITION_ERROR_M and p["final_position_error_m"] <= FINAL_POSITION_ERROR_M
            and p["final_heading_error_deg"] <= FINAL_HEADING_ERROR_DEG
            and p["max_heading_error_deg"] <= MAX_HEADING_ERROR_DEG)


def wait(cond, timeout, what, proc=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = cond()
        if value:
            return value
        if proc is not None and proc.poll() is not None:
            raise AssertionError(f"the launcher exited ({proc.returncode}) while waiting for {what}")
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


def read_pose(run_dir: Path):
    for _ in range(10):
        try:
            p = json.loads((run_dir / "pose.json").read_text())
            return p["x"], p["y"], p["yaw_deg"]
        except (OSError, ValueError):
            time.sleep(0.01)
    return None


@contextmanager
def stack(run_dir: Path, sessions: Path | None):
    """The rover's simulated stack on a private namespace and registry; yields (namespace, endpoint, env)."""
    run_dir.mkdir(parents=True)
    cfg = run_dir / "cfg"
    ns = "t_play_" + uuid.uuid4().hex[:8]
    port = free_port()
    clean = {k: v for k, v in os.environ.items() if not k.startswith("ROBO_ZENOH_")}
    clean.update(ROBO_NS=ns, ROBO_CONFIG_DIR=str(cfg), QT_QPA_PLATFORM="offscreen")
    if sessions is not None:
        clean["ROBO_SESSIONS_DIR"] = str(sessions)
    env = launch.stack_env(clean)
    twin = ["--no-render", "--start", *(f"{v:g}" for v in START)]
    cmd = [sys.executable, "-m", "robo.launch", "--robot", "rover", "--sim", "--core", "--no-console",
           "--bus-port", str(port), "--run-dir", str(run_dir), "--extra", "twin=" + " ".join(twin), "--no-build"]
    if sessions is None:
        cmd.append("--no-logger")
    launcher = procs.popen(cmd, env=env, cwd=launch.CHECKOUT, stdout=open(run_dir / "launch.out", "w"),
                           stderr=subprocess.STDOUT)
    try:
        wait(lambda: (run_dir / "pose.json").exists(), 120, "the twin", launcher)
        [sim] = wait(lambda: registry.running_sims(cfg), 60, "the simulator record", launcher)
        yield ns, sim.endpoint, clean
    finally:
        procs.stop(launcher, signal.SIGTERM, 30)   # not SIGINT: see robo/testing/procs.py


def wait_link(ns: str, endpoint: str) -> None:
    """Returns once the robot's State says IDLE: the adapter has the firmware's link. The twin's pose file and the
    simulator's registry record come first; on a busy machine the link comes seconds later, and a replay started
    in between found NO_LINK for its whole 5 s patience and gave up (robo-control#155)."""
    prior = os.environ.get("ROBO_NS")
    os.environ["ROBO_NS"] = ns
    b = busmod.Bus(connect=[endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
    try:
        c = Controller(b, RobotDescription.load(ROVER / "robo" / "robot.json"), role=pb.ROLE_AGENT, label="link-check")
        wait(lambda: c.state is not None and c.state.mode == "IDLE", 90, "the robot's link (an IDLE State)")
    finally:
        b.close()
        if prior is None:
            os.environ.pop("ROBO_NS", None)
        else:
            os.environ["ROBO_NS"] = prior


def drive(ns: str, endpoint: str, run_dir: Path) -> list[list[float]]:
    """The scripted drive as an agent-role controller; returns the pose samples [t, x, y, yaw_deg],
    t from the first Intent."""
    prior = os.environ.get("ROBO_NS")
    os.environ["ROBO_NS"] = ns
    b = busmod.Bus(connect=[endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
    try:
        c = Controller(b, RobotDescription.load(ROVER / "robo" / "robot.json"), role=pb.ROLE_AGENT, label="scripted")
        wait(lambda: c.info is not None and c.control_state is not None and c.state is not None, 20, "the robot")
        assert c.state is not None and c.state.mode == "IDLE"
        c.take()
        wait(lambda: c.holds_control, 5, "control")
        path: list[list[float]] = []
        t0 = time.monotonic()
        next_tick = t0
        for seconds, lin, ang, pan in SCRIPT:
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                now = time.monotonic()
                c.set_motion("linear", lin)
                c.set_motion("angular", ang)
                c.set_position("pan", pan)
                c.set_motion_engaged(bool(lin or ang) and c.armed)
                c.tick(now)
                p = read_pose(run_dir)
                if p is not None and (not path or now - t0 - path[-1][0] >= 0.1):
                    path.append([now - t0, *p])
                next_tick += 0.05
                time.sleep(max(0.0, next_tick - time.monotonic()))
        c.release()
        time.sleep(0.5)
        return path
    finally:
        b.close()
        if prior is None:
            os.environ.pop("ROBO_NS", None)
        else:
            os.environ["ROBO_NS"] = prior


def test_a_driven_session_replayed_into_a_fresh_twin_reproduces_the_path(tmp_path):
    sessions = tmp_path / "sessions"
    with stack(tmp_path / "a", sessions) as (ns, endpoint, _env):
        recorded = drive(ns, endpoint, tmp_path / "a")
        time.sleep(1.5)                            # the logger's last flush
    [session] = list_sessions(sessions)
    assert session.finalized and session.robots == ["rover"]
    recorded_path = [s for s in recorded]
    (tmp_path / "recorded_path.json").write_text(json.dumps(recorded_path))
    length = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(recorded_path, recorded_path[1:]))
    assert length > MIN_PATH_M, f"the scripted drive only moved {length:.2f} m"

    report_dir = Path(os.environ["PLAYBACK_REPORTS"]) if os.environ.get("PLAYBACK_REPORTS") else tmp_path / "report"
    with stack(tmp_path / "b", None) as (ns, endpoint, env):
        wait_link(ns, endpoint)
        env = {k: v for k, v in env.items() if k != "ROBO_NS"}
        out = procs.run(
            [sys.executable, "-m", "robo.playback", str(session.path), "--pose-file", str(tmp_path / "b" / "pose.json"),
             "--wait-limit", "30",          # patience for a stall of the link, which a starved twin can cause; a failure path
             "--recorded-path", str(tmp_path / "recorded_path.json"), "--report-dir", str(report_dir)],
            env=env, cwd=launch.CHECKOUT, capture_output=True, text=True, timeout=120)
    print("\n" + out.stdout + out.stderr)
    assert out.returncode == 0, out.stdout + out.stderr
    assert "homed, control released" in out.stdout
    report = json.loads((report_dir / "report.json").read_text())
    p = report["path"]
    print(json.dumps({k: v for k, v in p.items()}))
    assert p["n"] > 100
    assert p["max_position_error_m"] <= MAX_POSITION_ERROR_M, p
    assert p["final_position_error_m"] <= FINAL_POSITION_ERROR_M, p
    assert p["final_heading_error_deg"] <= FINAL_HEADING_ERROR_DEG, p
    assert abs(p["replayed_path_m"] - p["recorded_path_m"]) <= 0.1 * p["recorded_path_m"], p
    s = report["states"]
    assert s["recorded_states"] > 100 and s["replayed_states"] > 100
    assert abs(s["time_alignment"]["best_lag_s"]) <= MAX_LAG_S, s["time_alignment"]
    assert report["coverage"]["complete"], report["coverage"]
    assert p["max_heading_error_deg"] <= MAX_HEADING_ERROR_DEG, p
    assert within(p)

    # Negative controls: the same comparison must fail against a replay that is wrong.
    replayed = [tuple(x) for x in json.loads((report_dir / "replayed_path.json").read_text())]
    shifted = compare.compare_paths(recorded_path, [(t + 0.5, x, y, yaw) for t, x, y, yaw in replayed])
    mirrored = compare.compare_paths(recorded_path, [(t, x, -y, -yaw) for t, x, y, yaw in replayed])   # the other turn
    print("shifted 0.5 s:", json.dumps(shifted), "\nmirrored:", json.dumps(mirrored))
    assert not within(shifted), shifted
    assert not within(mirrored), mirrored
    assert "left_wheel.applied" in s["channels"] and s["channels"]["left_wheel.applied"]["n"] > 100
