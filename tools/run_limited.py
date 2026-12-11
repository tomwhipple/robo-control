#!/usr/bin/env python3
"""Run a command with a hard time limit, killing everything it started: the gate's guard against a hang.

    python3 tools/run_limited.py <seconds> <grace-seconds> <command> [<argument> ...]

The command runs in a session of its own, so its children (pytest's xdist workers, a robot lock's
subprocess) are in one process group. When the limit passes, the group gets SIGTERM; whatever is still
alive after the grace period gets SIGKILL. A pytest parent whose worker died of a segfault waits for
that worker for ever (robo-control#103); this turns the wait into a failure.

RUN_LIMITED_IDLE=<s> with RUN_LIMITED_WATCH=<file> (the file the command's output goes to) adds a second
limit: no change to the file for <s> seconds. The gate gives pytest a generous total (a gate beside other
gates is several times slower than alone) and this one, which is what finds a dead worker: a run that keeps
printing is slow, a silent one is hung.

What a test starts in a session of its own (a simulator stack, robo.testing.procs.popen) is not in that
group. Every process of the command carries ROBO_GATE_RUN=<id> in its environment, and whatever still
carries it when the command ended, timed out or was interrupted is stopped too (robo-control#155).

Exit status: the command's own, or 124 after a timeout (what GNU timeout uses), with a line on stderr
saying so. Python and POSIX only: macOS has no `timeout`, and its gate runs this too.
"""
import os
import signal
import subprocess
import sys
import time
import uuid
from pathlib import Path

TIMED_OUT = 124
GATE_RUN_VAR = "ROBO_GATE_RUN"      # in the environment of everything the command starts: how its strays are found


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


def _reap_marked(run_id: str, grace: float) -> None:
    """Stop what the command started in sessions of its own. The tests start simulator stacks with
    robo.testing.procs.popen, each in a session (a group) of its own, so killing the command's group does not
    reach them: a gate that timed out or was interrupted left roverd, the twin and the launcher running, parented
    to init (robo-control#155). Every process of the run carries ROBO_GATE_RUN=<run_id>; this finds them by it,
    asks them to stop, and kills what is still alive after `grace` seconds."""
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    try:
        from robo.testing import procs
    except ImportError:                       # not a checkout with robo/: nothing to look for
        return
    found = procs.marked(run_id, GATE_RUN_VAR)
    for pid, _ in found:
        try:
            os.kill(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass
    procs.reap(run_id, grace, GATE_RUN_VAR)
    if found:
        print(f"run_limited: stopped {len(found)} process(es) the command left behind in sessions of their own: "
              + "; ".join(f"{pid} {cmd[:80]}" for pid, cmd in found[:6]), file=sys.stderr, flush=True)


def _mtime(path: str, started: float) -> float:
    """When `path` last changed (wall clock); the time the command started while it does not exist yet."""
    try:
        return os.stat(path).st_mtime
    except OSError:
        return time.time() - (time.monotonic() - started)


def run(limit: float, grace: float, cmd: list[str], idle: float = 0.0, watch: str = "") -> int:
    """`idle` > 0 with `watch` (a file the command writes its output to): also a failure when the file has not
    changed for `idle` seconds. A slow run that keeps printing is not a hang; one that is silent is."""
    run_id = f"{uuid.uuid4().hex[:12]}-{os.getpid()}"
    proc = subprocess.Popen(cmd, start_new_session=True, env=dict(os.environ, **{GATE_RUN_VAR: run_id}))
    pgid = proc.pid

    def forward(signum, _frame):           # the gate itself was interrupted: take the group with it
        _kill_group(pgid, signal.SIGTERM)
        try:
            proc.wait(grace)
        except subprocess.TimeoutExpired:
            _kill_group(pgid, signal.SIGKILL)
            proc.wait()
        _reap_marked(run_id, grace)
        sys.exit(128 + signum)

    signal.signal(signal.SIGINT, forward)
    signal.signal(signal.SIGTERM, forward)
    t0 = time.monotonic()
    why = ""
    while True:
        try:
            rc = proc.wait(timeout=1.0 if idle > 0 else limit)
            break
        except subprocess.TimeoutExpired:
            pass
        if time.monotonic() - t0 >= limit:
            why = f"no exit within {limit:g} s"
        elif idle > 0 and watch and time.time() - _mtime(watch, t0) > idle:
            why = f"nothing written to {watch} for {idle:g} s (a test worker that died leaves its parent waiting)"
        if why:
            break
    if why:
        print(f"TIMED OUT: {why}; killing the process group "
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
        _reap_marked(run_id, grace)
        return TIMED_OUT
    _kill_group(pgid, signal.SIGKILL)      # nothing of the command outlives it (a worker left behind)
    _reap_marked(run_id, min(grace, 3.0))
    return rc


def main(argv: list[str]) -> int:
    if len(argv) < 4:
        print(__doc__, file=sys.stderr)
        return 2
    return run(float(argv[1]), float(argv[2]), argv[3:], idle=float(os.environ.get("RUN_LIMITED_IDLE", "0") or 0),
               watch=os.environ.get("RUN_LIMITED_WATCH", ""))


if __name__ == "__main__":
    sys.exit(main(sys.argv))
