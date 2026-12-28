"""Each robo-control checkout's own build of a robot's side, and the lock on it (robo/robot_lock.py)."""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

from robo import robot_lock

REPO = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.timeout(60)


def fake_robot(tmp_path: Path, fail: bool = False) -> Path:
    """A robot repo whose `make robo-control` takes a moment and notes the checkout and the build dir."""
    repo = tmp_path / "robot"
    (repo / "robo").mkdir(parents=True)
    (repo / "robo" / "robot.json").write_text("{}")
    (repo / "Makefile").write_text(
        "robo-control:\n\techo $(ROBO_CONTROL_DIR) $(ROBO_CONTROL_BUILD) >> built.txt\n\tsleep 0.3\n"
        + ("\tfalse\n" if fail else ""))
    return repo


def cli(repo: Path, checkout: Path, *args: str, log: Path, env: dict | None = None) -> subprocess.Popen:
    return subprocess.Popen([sys.executable, "-m", "robo.robot_lock", "--repo", str(repo), "--robot", "bot",
                             "--checkout", str(checkout), *args], cwd=REPO,
                            env=dict(os.environ, **(env or {}), ROBO_ROBOT_LOCK_LOG=str(log)),
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def events(log: Path) -> list[dict]:
    return [json.loads(line) for line in log.read_text().splitlines()]


def built(repo: Path) -> list[list[str]]:
    return [line.split() for line in (repo / "built.txt").read_text().splitlines()] \
        if (repo / "built.txt").exists() else []


def sleeper(label: str) -> list[str]:
    return ["--label", label, "--", sys.executable, "-c",
            "import os, time; time.sleep(1.5); print(os.environ['ROBO_ROBOT_LOCK'])"]


def test_the_build_dir_is_the_checkouts_own(tmp_path):
    assert robot_lock.build_dir("rover", tmp_path / "x" / ".." / "rc") == (tmp_path / "rc").resolve() / "build" / \
        "robots" / "rover"
    assert robot_lock.build_dir("rover") == REPO / "build" / "robots" / "rover"


def test_a_checkout_builds_into_its_own_dir_then_its_steps_share_it(tmp_path):
    repo, a, log = fake_robot(tmp_path), tmp_path / "a", tmp_path / "lock.log"
    p = cli(repo, a, "--build", log=log)
    assert p.wait() == 0, p.stdout.read()
    a_build = str(robot_lock.build_dir("bot", a))
    assert built(repo) == [[str(a), a_build]]
    steps = [cli(repo, a, *sleeper(f"s{i}"), log=log) for i in range(3)]
    outs = [(s.wait(), s.stdout.read()) for s in steps]
    assert all(rc == 0 and out.strip() == a_build for rc, out in outs), outs
    assert len(built(repo)) == 1, "a step without --build does not build"
    held = sorted((e["t"], e["event"]) for e in events(log) if e["label"].startswith("s"))
    assert [ev for _, ev in held[:3]] == ["acquired"] * 3, "the steps of one checkout run at the same time"


def test_two_checkouts_build_and_run_at_the_same_time_each_from_its_own_build(tmp_path):
    repo, log = fake_robot(tmp_path), tmp_path / "lock.log"
    a, b = tmp_path / "a", tmp_path / "b"
    for c in (a, b):
        assert cli(repo, c, "--build", log=log).wait() == 0
    steps = [cli(repo, c, *sleeper(f"{c.name}-step"), log=log) for c in (a, b)]
    outs = [(s.wait(), s.stdout.read()) for s in steps]
    assert outs == [(0, str(robot_lock.build_dir("bot", a)) + "\n"), (0, str(robot_lock.build_dir("bot", b)) + "\n")]
    ev = events(log)
    assert not [e for e in ev if e["event"] == "wait"], "neither checkout waits for the other"
    acquired = {e["label"]: e["t"] for e in ev if e["event"] == "acquired" and e["label"].endswith("-step")}
    released = {e["label"]: e["t"] for e in ev if e["event"] == "released" and e["label"].endswith("-step")}
    assert acquired["b-step"] < released["a-step"] and acquired["a-step"] < released["b-step"], ev
    # And a build of one while the other's step runs does not wait either.
    running = cli(repo, a, *sleeper("a-again"), log=log)
    deadline = time.monotonic() + 10
    while not any(e["label"] == "a-again" and e["event"] == "acquired" for e in events(log)):
        assert time.monotonic() < deadline
        time.sleep(0.05)
    other = cli(repo, b, "--build", "--label", "b-build", log=log)
    assert other.wait() == 0 and "waits for" not in other.stdout.read()
    assert running.wait() == 0
    assert [line[1] for line in built(repo)] == [str(robot_lock.build_dir("bot", c)) for c in (a, b, b)]


def test_a_build_waits_for_the_steps_of_its_checkout_that_run_from_it(tmp_path):
    repo, a, log = fake_robot(tmp_path), tmp_path / "a", tmp_path / "lock.log"
    assert cli(repo, a, "--build", log=log).wait() == 0
    running = cli(repo, a, *sleeper("a-step"), log=log)
    deadline = time.monotonic() + 10
    while not any(e["label"] == "a-step" and e["event"] == "acquired" for e in events(log)):
        assert time.monotonic() < deadline
        time.sleep(0.05)
    rebuild = cli(repo, a, "--build", "--label", "a-build", log=log)
    assert rebuild.wait() == 0
    out = rebuild.stdout.read()
    assert running.wait() == 0
    assert "a-build waits for" in out and "steps running from it" in out, out
    ev = events(log)
    step_released = next(e["t"] for e in ev if e["label"] == "a-step" and e["event"] == "released")
    build_start = next(e["t"] for e in ev if e["label"] == "a-build" and e["event"] == "build-start")
    assert build_start >= step_released, "no build while a step of the same checkout runs from it"


def test_a_failed_build_runs_nothing(tmp_path):
    repo, a, log = fake_robot(tmp_path, fail=True), tmp_path / "a", tmp_path / "lock.log"
    p = cli(repo, a, "--build", "--", sys.executable, "-c", "print('ran')", log=log)
    assert p.wait() == 2
    assert "ran" not in p.stdout.read()


@pytest.mark.parametrize("own_venv", [False, True])
def test_a_robot_with_a_venv_of_its_own_generates_with_it(tmp_path, own_venv):
    repo = tmp_path / "robot"
    (repo / "robo").mkdir(parents=True)
    (repo / "robo" / "robot.json").write_text("{}")
    (repo / "Makefile").write_text("robo-control:\n\t@echo '$(PY) $(ROBO_PY)' > pythons.txt\n")
    own = repo / ".venv" / "bin" / "python"
    if own_venv:
        own.parent.mkdir(parents=True)
        own.touch()
    assert robot_lock.RobotLock(repo, "biped", tmp_path / "rc").build(python="/robo/python")
    assert (repo / "pythons.txt").read_text().split() == [str(own) if own_venv else "/robo/python", "/robo/python"]


def test_a_directory_that_is_not_a_robot_checkout_runs_the_command_without_a_lock(tmp_path):
    a = tmp_path / "a"
    p = cli(tmp_path / "nothing", a, "--build", "--", sys.executable, "-c", "raise SystemExit(7)",
            log=tmp_path / "lock.log")
    assert p.wait() == 7
    assert not (a / "build").exists()


def test_held_names_the_build_a_parent_holds(tmp_path, monkeypatch):
    build = robot_lock.build_dir("bot", tmp_path / "a")
    monkeypatch.setenv(robot_lock.LOCK_ENV, str(build))
    assert robot_lock.held(build) and robot_lock.held(tmp_path / "a" / "x" / ".." / "build" / "robots" / "bot")
    assert not robot_lock.held(robot_lock.build_dir("bot", tmp_path / "b"))


def test_the_launcher_names_the_checkouts_build_to_the_stack(tmp_path):
    """`{build}` in a launch command, and ROBO_CONTROL_BUILD in its environment, are this checkout's build of
    the robot's side (docs/interfaces.md §3)."""
    from robo.testing import procs
    repo, run_dir = fake_robot(tmp_path), tmp_path / "run"
    seen = run_dir / "seen"
    (repo / "robo" / "robot.json").write_text(json.dumps({"id": "bot", "launch": {"sim": [{
        "name": "adapter", "ready_file": str(seen),
        "cmd": ["sh", "-c", f'echo "$0 $ROBO_CONTROL_BUILD" > {seen}.tmp && mv {seen}.tmp {seen} && exec sleep 60',
                "{build}"]}]}}))
    build = robot_lock.build_dir("bot")
    env = dict(os.environ, ROBO_ROBOT_PATH_BOT=str(repo), ROBO_CONFIG_DIR=str(tmp_path / "cfg"),
               ROBO_NS="t_lock_build", **{robot_lock.LOCK_ENV: str(build)})   # held: no build, no lock file
    launcher = procs.popen([sys.executable, "-m", "robo.launch", "--robot", "bot", "--sim", "--no-console",
                            "--no-logger", "--run-dir", str(run_dir)], cwd=REPO, env=env,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic() + 30
        while not seen.exists():
            assert launcher.poll() is None, launcher.stdout.read()
            assert time.monotonic() < deadline, "the launcher did not start the stack"
            time.sleep(0.05)
        assert seen.read_text().split() == [str(build), str(build)]
        assert not built(repo)
    finally:
        procs.stop(launcher)


def test_a_failed_build_names_the_prefix_and_where_it_is_set(tmp_path):
    msg = robot_lock.build_failed(tmp_path, {})
    assert f"`make robo-control` failed in {tmp_path}" in msg
    assert "CMAKE_PREFIX_PATH is not set" in msg
    assert "~/.config/robo-control/lab.env" in msg and ".local/opt/robo-native" in msg
    msg = robot_lock.build_failed(tmp_path, {"CMAKE_PREFIX_PATH": "/opt/nowhere"})
    assert "CMAKE_PREFIX_PATH is /opt/nowhere" in msg and "lab.env" in msg


def test_the_cli_says_it_when_the_build_fails(tmp_path):
    repo = fake_robot(tmp_path, fail=True)
    p = cli(repo, tmp_path / "c", "--build", log=tmp_path / "log", env={"CMAKE_PREFIX_PATH": "/opt/nowhere"})
    out, _ = p.communicate()
    assert p.returncode == 2 and "CMAKE_PREFIX_PATH is /opt/nowhere" in out and "lab.env" in out
