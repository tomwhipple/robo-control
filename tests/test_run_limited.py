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
