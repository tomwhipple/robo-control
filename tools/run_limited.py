#!/usr/bin/env python3
"""Run a command with a hard time limit, killing everything it started: the gate's guard against a hang.

    python3 tools/run_limited.py <seconds> <grace-seconds> <command> [<argument> ...]

The command runs in a session of its own, so its children (pytest's xdist workers, a robot lock's
subprocess) are in one process group. When the limit passes, the group gets SIGTERM; whatever is still
alive after the grace period gets SIGKILL. A pytest parent whose worker died of a segfault waits for
that worker for ever (robo-control#103); this turns the wait into a failure.

Exit status: the command's own, or 124 after a timeout (what GNU timeout uses), with a line on stderr
saying so. Python and POSIX only: macOS has no `timeout`, and its gate runs this too.
"""
import os
import signal
import subprocess
import sys
import time

TIMED_OUT = 124


def _kill_group(pgid: int, sig: int) -> None:
    try:
        os.killpg(pgid, sig)
    except ProcessLookupError:
        pass


def _group_alive(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def run(limit: float, grace: float, cmd: list[str]) -> int:
    proc = subprocess.Popen(cmd, start_new_session=True)
    pgid = proc.pid

    def forward(signum, _frame):           # the gate itself was interrupted: take the group with it
        _kill_group(pgid, signal.SIGTERM)
        proc.wait()
        sys.exit(128 + signum)

    signal.signal(signal.SIGINT, forward)
    signal.signal(signal.SIGTERM, forward)
    try:
        rc = proc.wait(timeout=limit)
    except subprocess.TimeoutExpired:
        print(f"TIMED OUT: no exit within {limit:g} s; killing the process group "
              f"(a pytest-xdist worker that died leaves its parent waiting)", file=sys.stderr, flush=True)
        _kill_group(pgid, signal.SIGTERM)
        deadline = time.monotonic() + grace
        while time.monotonic() < deadline and _group_alive(pgid):
            try:
                proc.wait(timeout=0.1)
            except subprocess.TimeoutExpired:
                pass
        _kill_group(pgid, signal.SIGKILL)
        proc.wait()
        return TIMED_OUT
    _kill_group(pgid, signal.SIGKILL)      # nothing of the command outlives it (a worker left behind)
    return rc


def main(argv: list[str]) -> int:
    if len(argv) < 4:
        print(__doc__, file=sys.stderr)
        return 2
    return run(float(argv[1]), float(argv[2]), argv[3:])


if __name__ == "__main__":
    sys.exit(main(sys.argv))
