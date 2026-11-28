"""The registry of simulators and consoles running on this machine (robo/registry.py)."""
import json
import os
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

from robo import registry
from robo.testing.wire import free_port

ROOT = Path(__file__).resolve().parent.parent
pytestmark = pytest.mark.timeout(60)


def sim(pid: int, endpoint: str, robot_id: str = "rover") -> registry.SimRecord:
    return registry.SimRecord(robot_id, "Rover", "t_ns", endpoint, pid, "/tmp/run", time.time(), "/x/robot.json")


@pytest.fixture
def listener():
    """An endpoint that accepts connections, as an adapter's does."""
    s = socket.socket()
    s.bind(("127.0.0.1", free_port()))
    s.listen()
    done = threading.Event()

    def accept() -> None:
        s.settimeout(0.2)
        while not done.is_set():
            try:
                s.accept()[0].close()
            except OSError:
                pass

    t = threading.Thread(target=accept, daemon=True)
    t.start()
    yield f"tcp/127.0.0.1:{s.getsockname()[1]}"
    done.set()
    t.join(2)
    s.close()


def dead_endpoint() -> str:
    return f"tcp/127.0.0.1:{free_port()}"     # this worker's slice: no other test listens there


def dead_pid() -> int:
    p = subprocess.Popen([sys.executable, "-c", "pass"])
    p.wait()
    return p.pid


def test_write_read_remove(tmp_path, listener):
    rec = sim(os.getpid(), listener)
    path = registry.write(registry.SIMS, rec, tmp_path)
    assert path == tmp_path / "sims" / f"{os.getpid()}.json" and rec.path == path
    assert json.loads(path.read_text())["endpoint"] == listener
    assert registry.running_sims(tmp_path) == [rec]
    assert [p.name for p in (tmp_path / "sims").iterdir()] == [path.name]     # no temporary file left
    registry.remove(path)
    registry.remove(path)                                                      # already gone: fine
    registry.remove(None)
    assert registry.running_sims(tmp_path) == []


def test_default_directory_is_the_settings_directory(tmp_path, monkeypatch, listener):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path))
    registry.write(registry.SIMS, sim(os.getpid(), listener))
    assert (tmp_path / "sims" / f"{os.getpid()}.json").exists()


def test_a_record_whose_launcher_is_gone_is_stale_and_deleted(tmp_path, listener):
    path = registry.write(registry.SIMS, sim(dead_pid(), listener), tmp_path)
    assert registry.running_sims(tmp_path) == [] and not path.exists()


def test_a_record_whose_endpoint_does_not_answer_is_stale_and_deleted(tmp_path):
    path = registry.write(registry.SIMS, sim(os.getpid(), dead_endpoint()), tmp_path)
    assert registry.running_sims(tmp_path) == [] and not path.exists()


def test_an_endpoint_that_does_not_answer_in_time_is_left_out_but_kept(tmp_path):
    path = registry.write(registry.SIMS, sim(os.getpid(), "tcp/127.0.0.1:1"), tmp_path)
    assert registry.running_sims(tmp_path, answering=lambda e: None) == [] and path.exists()
    assert len(registry.running_sims(tmp_path, answering=lambda e: True)) == 1


def test_unreadable_and_foreign_files_are_skipped(tmp_path, listener):
    d = tmp_path / "sims"
    d.mkdir()
    (d / "1.json").write_text("{not json")
    (d / "2.json").write_text(json.dumps({"robot_id": "x"}))                  # fields missing
    (d / ".3-abc.tmp").write_text("{}")
    good = registry.write(registry.SIMS, sim(os.getpid(), listener), tmp_path)
    assert [r.path for r in registry.running_sims(tmp_path)] == [good]


def test_consoles_are_listed_while_their_process_lives(tmp_path):
    me = registry.ConsoleRecord(os.getpid(), os.getppid(), "rover", "t_ns", ["tcp/127.0.0.1:1"], False, time.time())
    gone = registry.ConsoleRecord(dead_pid(), 1, "rover", "t_ns", [], True, time.time())
    registry.write(registry.CONSOLES, me, tmp_path)
    gone_path = registry.write(registry.CONSOLES, gone, tmp_path)
    assert registry.open_consoles(tmp_path) == [me] and not gone_path.exists()
    me.hostname, me.attached = "robot-a", True                                  # rewritten in place
    registry.write(registry.CONSOLES, me, tmp_path)
    assert [(c.hostname, c.attached) for c in registry.open_consoles(tmp_path)] == [("robot-a", True)]


WRITER = """
import os, sys, time
from robo import registry
from robo.testing.wire import free_port
base, endpoint, n = sys.argv[1], sys.argv[2], int(sys.argv[3])
rec = registry.SimRecord("rover", "Rover", "t_ns", endpoint, os.getpid(), "/tmp", time.time(), "/x")
for i in range(n):                       # rewrite the record over and over while others read
    rec.started = time.time()
    registry.write(registry.SIMS, rec, __import__("pathlib").Path(base))
print("ok", flush=True)
sys.stdin.read()                         # stay alive until told to go
"""


def test_concurrent_launchers_each_keep_their_own_record(tmp_path, listener):
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(ROOT), str(ROOT / "build" / "gen" / "py")]))
    procs = [subprocess.Popen([sys.executable, "-c", WRITER, str(tmp_path), listener, "200"], env=env,
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) for _ in range(6)]
    try:
        seen = set()
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and len(seen) < 6:
            for r in registry.running_sims(tmp_path):                         # never a torn file
                assert r.robot_id == "rover" and r.endpoint == listener
                seen.add(r.pid)
        for p in procs:
            assert p.stdout.readline().strip() == "ok"
        assert {r.pid for r in registry.running_sims(tmp_path)} == {p.pid for p in procs}
        assert not list((tmp_path / "sims").glob("*.tmp"))
    finally:
        for p in procs:
            p.stdin.close()
            p.wait(10)
    assert registry.running_sims(tmp_path) == []                                # all exited: all stale
    assert list((tmp_path / "sims").glob("*.json")) == []


def test_pid_alive():
    assert registry.pid_alive(os.getpid())
    assert not registry.pid_alive(dead_pid())
    assert not registry.pid_alive(0)
