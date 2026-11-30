"""The lab logger service and the launcher's rule: use the service when it is on the bus, else start a logger.

Asserted on the wire: which loggers publish `session/state`, and what the service's session holds.
"""
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus, launch
from robo.testing import procs
from robo.testing.fake_adapter import FakeAdapter
from robo.testing.wire import Wire

REPO = Path(__file__).resolve().parents[1]
ROVER = launch.robot_repo("rover")
pytestmark = pytest.mark.timeout(120)
needs_rover = pytest.mark.skipif(not (ROVER / "robo" / "robot.json").exists(), reason=f"no rover repo at {ROVER}")


def wait_until(cond, timeout: float, what: str):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = cond()
        if value:
            return value
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


class Lab:
    """A private bus with two fake robots (rover, rover2) and a record of every logger heard on it."""

    def __init__(self, monkeypatch, tmp_path: Path) -> None:
        self.tmp = tmp_path
        self.wire = Wire(monkeypatch).start()
        self.rover2 = FakeAdapter(self.wire.description, self.wire.bus(), robot_id="rover2").start()
        self.env = {**os.environ, **self.wire.env(), "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
        self.observer = self.wire.bus()
        self._lock = threading.Lock()
        self.loggers: dict[tuple[str, int], pb.SessionState] = {}
        self.observer.subscribe(bus.session_key("state"), self._on_state, pb.SessionState)
        self.procs: list[subprocess.Popen] = []

    def _on_state(self, _key: str, s: pb.SessionState) -> None:
        with self._lock:
            self.loggers[(s.host, s.pid)] = s

    def heard(self) -> dict[tuple[str, int], pb.SessionState]:
        with self._lock:
            return dict(self.loggers)

    def logger(self, sessions: Path, *extra: str) -> subprocess.Popen:
        p = procs.popen([sys.executable, "-m", "robo.logger", "--dir", str(sessions), "--idle-s", "30", *extra],
                        env=self.env, cwd=REPO, stderr=subprocess.PIPE, text=True)
        self.procs.append(p)
        wait_until(lambda: (socket.gethostname(), p.pid) in self.heard() or p.poll() is not None, 30, "the logger")
        assert p.poll() is None, p.stderr.read()
        return p

    def launcher(self, run_dir: Path, *extra: str) -> tuple[subprocess.Popen, list[str]]:
        """The launcher for a robot on the network (no --sim, no window); returns it and its output lines."""
        p = procs.popen([sys.executable, "-m", "robo.launch", "--robot", "rover", "--no-console", "--no-build",
                         "--run-dir", str(run_dir), *extra],
                        env=self.env, cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.procs.append(p)
        lines: list[str] = []
        threading.Thread(target=lambda: lines.extend(p.stdout), daemon=True).start()
        wait_until(lambda: any("running without a console" in ln for ln in lines) or p.poll() is not None, 60,
                   "the launcher")
        assert p.poll() is None, "".join(lines)
        return p, lines

    def close(self) -> None:
        # SIGTERM, not SIGINT: a gate run as a background job inherits SIGINT ignored (robo/testing/procs.py).
        for p in reversed(self.procs):
            procs.stop(p, signal.SIGTERM)
        self.rover2.close()
        self.wire.close()


@pytest.fixture
def lab(monkeypatch, tmp_path):
    lab = Lab(monkeypatch, tmp_path)
    yield lab
    lab.close()


def probe(env: dict[str, str], timeout: float) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, "-m", "robo.logger.service", "--timeout", str(timeout)], env=env, cwd=REPO,
                          capture_output=True, text=True, timeout=60)


def test_the_service_announces_itself_and_a_console_logger_does_not(lab):
    console_logger = lab.logger(lab.tmp / "console-sessions")
    assert probe(lab.env, 2.5).returncode == 3  # a console's logger is not the service
    service = lab.logger(lab.tmp / "lab-sessions", "--service")
    found = probe(lab.env, 10)
    assert found.returncode == 0, found.stderr
    assert json.loads(found.stdout) == {
        "host": socket.gethostname(), "pid": service.pid, "sessions_dir": str(lab.tmp / "lab-sessions"),
        "recording": False, "session_id": "", "path": ""}
    states = lab.heard()
    assert states[(socket.gethostname(), service.pid)].service
    assert not states[(socket.gethostname(), console_logger.pid)].service


@needs_rover
def test_the_launcher_uses_the_service_and_one_session_holds_both_robots(lab):
    service = lab.logger(lab.tmp / "lab-sessions", "--service")
    run_dir = lab.tmp / "run"
    _, lines = lab.launcher(run_dir)
    assert any("the logger service on" in ln for ln in lines), lines
    assert not (run_dir / "logger.log").exists()
    assert not (run_dir / "video.log").exists(), "the lab's own recorder records the cameras into the service's session"
    time.sleep(2.5)  # a logger the launcher started would have announced itself by now
    assert set(lab.heard()) == {(socket.gethostname(), service.pid)}

    # Activity on both robots: the service records one session holding both.
    for rid in ("rover", "rover2"):
        lab.observer.publish(bus.robot_key(rid, "cmd/stop"), pb.Stop(sender_id="test", reason="logger service test"))

    def manifest():
        dirs = [d for d in (lab.tmp / "lab-sessions").iterdir() if (d / "manifest.json").exists()]
        if len(dirs) != 1:
            return None
        m = json.loads((dirs[0] / "manifest.json").read_text())
        return m if set(m["robots"]) == {"rover", "rover2"} else None

    m = wait_until(manifest, 15, "one session with both robots")
    assert m["logger"] == {"host": socket.gethostname(), "pid": service.pid, "service": True}
    assert all(r["simulated"] for r in m["robots"].values())
    assert m["topics"].get(bus.robot_key("rover2", "state"), 0) > 0 and m["topics"].get(bus.robot_key("rover", "state"), 0) > 0


@needs_rover
@pytest.mark.parametrize("other", ["none", "console logger"])
def test_the_launcher_starts_its_own_logger_without_the_service(lab, other):
    others = set()
    if other == "console logger":  # another console's logger stops when that console closes: not a service
        others.add((socket.gethostname(), lab.logger(lab.tmp / "console-sessions").pid))
    run_dir = lab.tmp / "run"
    _, lines = lab.launcher(run_dir, "--service-wait", "2")
    assert any("no logger service on the bus" in ln for ln in lines), lines
    assert (run_dir / "logger.log").exists()
    assert (run_dir / "video.log").exists(), "the robot's camera records with the run's own logger"
    own = wait_until(lambda: set(lab.heard()) - others, 15, "the launcher's own logger")
    (key,) = own
    assert not lab.heard()[key].service
