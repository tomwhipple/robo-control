"""tools/run_limited.py: the gate's hard time limit (robo-control#103)."""
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

TOOL = Path(__file__).resolve().parent.parent / "tools" / "run_limited.py"
pytestmark = pytest.mark.timeout(60)


def run(limit, grace, *cmd):
    return subprocess.run([sys.executable, str(TOOL), str(limit), str(grace), *cmd],
                          capture_output=True, text=True, timeout=30)


def alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


def wait_dead(pid: int, seconds: float = 8.0) -> bool:
    deadline = time.monotonic() + seconds
    while alive(pid) and time.monotonic() < deadline:
        time.sleep(0.1)
    return not alive(pid)


# What a test starts with robo.testing.procs.popen leads a session (a group) of its own: the command's group
# does not hold it. The command here starts one, as a gate's test starts a simulator stack, and waits.
SESSION_CHILD = ("import subprocess, sys, time\n"
                 "c = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(300)'], start_new_session=True)\n"
                 "open({pidfile!r}, 'w').write(str(c.pid))\n"
                 "time.sleep({wait})\n")


def test_a_stack_in_a_session_of_its_own_dies_with_a_timed_out_command(tmp_path):
    pidfile = tmp_path / "stack.pid"
    r = run(6, 1, sys.executable, "-c", SESSION_CHILD.format(pidfile=str(pidfile), wait=300))   # 6 s: time to start
    assert r.returncode == 124 and "TIMED OUT" in r.stderr
    assert "left behind" in r.stderr
    assert wait_dead(int(pidfile.read_text()))


def test_a_stack_left_by_a_command_that_ended_is_stopped_too(tmp_path):
    pidfile = tmp_path / "stack.pid"
    r = run(30, 1, sys.executable, "-c", SESSION_CHILD.format(pidfile=str(pidfile), wait=1))
    assert r.returncode == 0
    assert wait_dead(int(pidfile.read_text()))


def test_an_interrupted_run_stops_the_stack_in_its_own_session_too(tmp_path):
    import signal
    pidfile = tmp_path / "stack.pid"
    p = subprocess.Popen([sys.executable, str(TOOL), "60", "1", sys.executable, "-c",
                          SESSION_CHILD.format(pidfile=str(pidfile), wait=300)])
    deadline = time.monotonic() + 15
    while not pidfile.exists() and time.monotonic() < deadline:
        time.sleep(0.1)
    assert pidfile.exists()
    p.send_signal(signal.SIGTERM)
    assert p.wait(20) == 128 + signal.SIGTERM
    assert wait_dead(int(pidfile.read_text()))


def test_a_silent_command_fails_at_its_idle_limit_and_a_busy_one_does_not(tmp_path):
    log = tmp_path / "out.log"
    env = dict(os.environ, RUN_LIMITED_IDLE="5", RUN_LIMITED_WATCH=str(log))

    def go(code):
        with open(log, "w") as out:
            return subprocess.run([sys.executable, str(TOOL), "60", "1", sys.executable, "-u", "-c", code],
                                  stdout=out, stderr=subprocess.PIPE, text=True, env=env, timeout=40)

    t0 = time.monotonic()
    r = go("import time; print('start', flush=True); time.sleep(300)")
    assert r.returncode == 124 and "nothing written" in r.stderr
    assert time.monotonic() - t0 < 30                              # far inside the total limit
    # eight seconds of work that prints every second is longer than the idle limit and is not a hang
    assert go("import time\nfor i in range(8):\n    print(i, flush=True)\n    time.sleep(1)").returncode == 0


def test_the_commands_own_status_passes_through():
    assert run(10, 1, sys.executable, "-c", "raise SystemExit(0)").returncode == 0
    assert run(10, 1, sys.executable, "-c", "raise SystemExit(3)").returncode == 3


def test_a_hung_command_fails_with_124_and_its_children_die(tmp_path):
    pidfile = tmp_path / "child.pid"
    # the command starts a child that ignores SIGTERM, then waits for ever, as a pytest parent waits for a worker
    code = ("import subprocess, sys, time\n"
            "c = subprocess.Popen([sys.executable, '-c', 'import signal, time; "
            "signal.signal(signal.SIGTERM, signal.SIG_IGN); time.sleep(300)'])\n"
            f"open({str(pidfile)!r}, 'w').write(str(c.pid))\n"
            "time.sleep(300)\n")
    t0 = time.monotonic()
    r = run(1, 1, sys.executable, "-c", code)
    assert r.returncode == 124 and "TIMED OUT" in r.stderr
    assert time.monotonic() - t0 < 15
    pid = int(pidfile.read_text())
    deadline = time.monotonic() + 5
    while alive(pid) and time.monotonic() < deadline:
        time.sleep(0.1)
    assert not alive(pid)
