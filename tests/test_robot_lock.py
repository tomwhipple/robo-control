"""The lock on a robot checkout shared by several robo-control checkouts (robo/robot_lock.py)."""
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
    """A robot repo whose `make robo-control` takes a moment and notes the checkout it built for."""
    repo = tmp_path / "robot"
    (repo / "robo").mkdir(parents=True)
    (repo / "robo" / "robot.json").write_text("{}")
    (repo / "Makefile").write_text(
        "robo-control:\n\techo $(ROBO_CONTROL_DIR) >> built.txt\n\tsleep 0.3\n" + ("\tfalse\n" if fail else ""))
    return repo


def cli(repo: Path, checkout: Path, *args: str, log: Path, env: dict | None = None) -> subprocess.Popen:
    return subprocess.Popen([sys.executable, "-m", "robo.robot_lock", "--repo", str(repo), "--checkout", str(checkout),
                             *args], cwd=REPO, env=dict(os.environ, **(env or {}), ROBO_ROBOT_LOCK_LOG=str(log)),
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def events(log: Path) -> list[dict]:
    return [json.loads(line) for line in log.read_text().splitlines()]


def built(repo: Path) -> list[str]:
    return (repo / "built.txt").read_text().split() if (repo / "built.txt").exists() else []


def test_a_checkout_builds_once_then_its_steps_share_the_build(tmp_path):
    repo, a, log = fake_robot(tmp_path), tmp_path / "a", tmp_path / "lock.log"
    p = cli(repo, a, "--build", log=log)
    assert p.wait() == 0, p.stdout.read()
    assert built(repo) == [str(a)]
    assert (repo / "build" / "robo-control.owner").read_text().strip() == str(a)
    steps = [cli(repo, a, "--label", f"s{i}", "--", sys.executable, "-c",
                 "import os, time; time.sleep(1.5); print(os.environ['ROBO_ROBOT_LOCK'])", log=log) for i in range(3)]
    outs = [(s.wait(), s.stdout.read()) for s in steps]
    assert all(rc == 0 and out.strip() == str(repo) for rc, out in outs), outs
    assert built(repo) == [str(a)], "a step of the checkout it is built for does not build again"
    held = sorted((e["t"], e["event"]) for e in events(log) if e["label"].startswith("s"))
    assert [ev for _, ev in held[:3]] == ["acquired"] * 3, "the steps of one checkout run at the same time"


def test_another_checkout_waits_for_the_steps_running_then_builds_for_itself(tmp_path):
    repo, a, b, log = fake_robot(tmp_path), tmp_path / "a", tmp_path / "b", tmp_path / "lock.log"
    assert cli(repo, a, "--build", log=log).wait() == 0
    running = cli(repo, a, "--label", "a-step", "--", sys.executable, "-c", "import time; time.sleep(1.5)", log=log)
    deadline = time.monotonic() + 10
    while not any(e["label"] == "a-step" and e["event"] == "acquired" for e in events(log)):
        assert time.monotonic() < deadline
        time.sleep(0.05)
    other = cli(repo, b, "--label", "b-step", "--", sys.executable, "-c", "pass", log=log)
    assert other.wait() == 0
    out = other.stdout.read()
    assert running.wait() == 0
    assert "b-step waits for" in out and f"it is built for {a}" in out, out
    ev = events(log)
    a_released = next(e["t"] for e in ev if e["label"] == "a-step" and e["event"] == "released")
    b_build = next(e["t"] for e in ev if e["label"] == "b-step" and e["event"] == "build-start")
    assert b_build >= a_released, "no build while another checkout's step runs from the robot checkout"
    assert built(repo) == [str(a), str(b)]
    assert (repo / "build" / "robo-control.owner").read_text().strip() == str(b)


def test_a_failed_build_runs_nothing_and_leaves_no_owner(tmp_path):
    repo, a, log = fake_robot(tmp_path, fail=True), tmp_path / "a", tmp_path / "lock.log"
    p = cli(repo, a, "--build", "--", sys.executable, "-c", "print('ran')", log=log)
    assert p.wait() == 2
    assert "ran" not in p.stdout.read()
    assert not (repo / "build" / "robo-control.owner").exists()


def test_a_directory_that_is_not_a_robot_checkout_runs_the_command_without_a_lock(tmp_path):
    p = cli(tmp_path / "nothing", tmp_path / "a", "--build", "--", sys.executable, "-c", "raise SystemExit(7)",
            log=tmp_path / "lock.log")
    assert p.wait() == 7
    assert not (tmp_path / "nothing" / "build").exists()


def test_held_names_the_robot_checkout_a_parent_holds(tmp_path, monkeypatch):
    repo = fake_robot(tmp_path)
    monkeypatch.setenv(robot_lock.LOCK_ENV, str(repo.resolve()))
    assert robot_lock.held(repo) and robot_lock.held(tmp_path / "x" / ".." / "robot")
    assert not robot_lock.held(tmp_path)
