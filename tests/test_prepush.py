"""tools/prepush.sh: an interrupted gate leaves nothing running (robo-control#155)."""
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
pytestmark = pytest.mark.timeout(90)


def alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


def wait_for(cond, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.1)
    return cond()


def test_an_interrupted_gate_stops_the_stack_its_test_started_in_a_session_of_its_own(tmp_path):
    pidfile = tmp_path / "stack.pid"
    child = ("import subprocess, sys, time; "
             "c = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(300)'], start_new_session=True); "
             f"open({str(pidfile)!r}, 'w').write(str(c.pid)); time.sleep(300)")
    fake_make = tmp_path / "fake-make"
    fake_make.write_text(f"#!/bin/sh\n[ \"$1\" = stuck ] || exit 0\nexec {sys.executable} -c \"{child}\"\n")
    fake_make.chmod(0o755)
    p = subprocess.Popen(["sh", str(ROOT / "tools" / "prepush.sh"), "first", "stuck"],
                         env=dict(os.environ, MAKE=str(fake_make), PREPUSH_GRACE="1", PREPUSH_PYTHON=sys.executable),
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        assert wait_for(pidfile.exists, 30), "the gate's command never started"
        stack = int(pidfile.read_text())
        p.send_signal(signal.SIGTERM)
        assert p.wait(30) == 130
        assert wait_for(lambda: not alive(stack), 10), "the stack its test started is still running"
    finally:
        if p.poll() is None:
            p.kill()
        p.stdout.close()
