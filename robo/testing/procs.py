"""Processes a test starts, stopped as a whole, and the check that none outlive the test run.

A test that starts a stack (the launcher, and under it the twin, adapter, logger, console; the lab simulator
service; an agent) starts it with `popen` or `run`: in a session of its own, so its process group holds
everything it starts, and `stop` kills that whole group once the leader has had its chance to stop cleanly.
A launcher killed while its children run would otherwise leave them reparented to init, running for ever.

Stop a launcher with SIGTERM, not SIGINT: `make prepush` runs its gates as background jobs of a
non-interactive shell (tools/prepush.sh), which start with SIGINT ignored; the launcher never sees a SIGINT
there, the test gave up waiting and killed it alone, and its logger was left running (#66).

Every process of a test run carries `ROBO_TEST_RUN=<id of this run>` in its environment (robo.testing.leakcheck
sets it before any test starts), so `marked` finds what a run left behind without touching another run's
processes (several gates run side by side on the lab server). Works on Linux (/proc) and macOS (`ps eww`).
"""
from __future__ import annotations

import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

RUN_VAR = "ROBO_TEST_RUN"


def popen(cmd: list[str], **kw: Any) -> subprocess.Popen:
    """subprocess.Popen in a new session: the process leads a group holding everything it starts."""
    return subprocess.Popen(cmd, start_new_session=True, **kw)


def kill_group(pgid: int) -> None:
    """SIGKILL every process left in a group (none left: nothing to do)."""
    try:
        os.killpg(pgid, signal.SIGKILL)
    except (ProcessLookupError, PermissionError):
        pass


def stop(proc: subprocess.Popen, sig: int = signal.SIGTERM, timeout: float = 20.0) -> int | None:
    """Stop a process started by `popen` and everything in its group: `sig` to the leader, which stops its
    own children as it exits; after `timeout` (or at once, once the leader is gone) SIGKILL to the group, so
    nothing it started outlives it. Returns the leader's exit code."""
    if proc.poll() is None:
        try:
            proc.send_signal(sig)
            proc.wait(timeout)
        except subprocess.TimeoutExpired:
            pass
        except ProcessLookupError:
            pass
    kill_group(proc.pid)
    try:
        return proc.wait(10)
    except subprocess.TimeoutExpired:
        return None


def run(cmd: list[str], *, timeout: float, input: str | bytes | None = None, check: bool = False,
        **kw: Any) -> subprocess.CompletedProcess:
    """subprocess.run, but the process runs in its own group, and the whole group is killed when it times out
    (subprocess.run kills only the process it started) or once it has exited."""
    if kw.pop("capture_output", False):
        kw["stdout"] = kw["stderr"] = subprocess.PIPE
    if input is not None:
        kw["stdin"] = subprocess.PIPE
    with popen(cmd, **kw) as proc:
        try:
            out, err = proc.communicate(input, timeout=timeout)
        except subprocess.TimeoutExpired as exc:
            kill_group(proc.pid)
            exc.stdout, exc.stderr = proc.communicate()
            raise
        except BaseException:
            kill_group(proc.pid)
            proc.wait()
            raise
        finally:
            kill_group(proc.pid)
    done = subprocess.CompletedProcess(proc.args, proc.returncode, out, err)
    if check:
        done.check_returncode()
    return done


def marked(value: str, var: str = RUN_VAR) -> list[tuple[int, str]]:
    """Live (not zombie) processes of this user whose environment holds `var=value`: (pid, command line)."""
    entry = f"{var}={value}"
    if Path("/proc/self/environ").exists():
        return _marked_proc(entry.encode())
    return _marked_ps(entry)


def _marked_proc(entry: bytes) -> list[tuple[int, str]]:
    out = []
    for p in Path("/proc").iterdir():
        if not p.name.isdigit() or int(p.name) == os.getpid():
            continue
        try:
            if entry not in (p / "environ").read_bytes().split(b"\0"):
                continue
            stat = (p / "stat").read_text()
            if stat[stat.rindex(")") + 2] == "Z":
                continue
            cmd = (p / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
        except (OSError, ValueError, IndexError):
            continue
        out.append((int(p.name), cmd))
    return out


def _marked_ps(entry: str) -> list[tuple[int, str]]:
    # macOS: no /proc. `ps eww` prints each command line followed by its environment (own processes only).
    # The ps process itself inherits the mark, so it is left out by its pid.
    with subprocess.Popen(["ps", "eww", "-x", "-o", "pid=,stat=,command="], stdout=subprocess.PIPE,
                          stderr=subprocess.DEVNULL, text=True) as ps:
        listing, _ = ps.communicate(timeout=30)
    pids = []
    for line in listing.splitlines():
        parts = line.split(None, 2)
        if len(parts) < 3 or not parts[0].isdigit() or parts[1].startswith("Z"):
            continue
        if int(parts[0]) not in (os.getpid(), ps.pid) and f" {entry} " in f" {parts[2]} ":
            pids.append(int(parts[0]))
    if not pids:
        return []
    # Their command lines alone, from a second ps: the first one's text carries each environment, which
    # holds secrets and must not reach a test report.
    names = subprocess.run(["ps", "ww", "-o", "pid=,command=", "-p", ",".join(map(str, pids))],
                           capture_output=True, text=True, timeout=30)
    cmd = {}
    for line in names.stdout.splitlines():
        parts = line.split(None, 1)
        if parts and parts[0].isdigit():
            cmd[int(parts[0])] = parts[1] if len(parts) > 1 else ""
    return [(pid, cmd[pid]) for pid in pids if pid in cmd]      # one gone by now is not left


def reap(value: str, grace: float = 10.0, var: str = RUN_VAR) -> list[tuple[int, str]]:
    """Wait up to `grace` seconds for the processes marked `var=value` to exit; SIGKILL any still alive and
    return them (empty: nothing was left)."""
    deadline = time.monotonic() + grace
    left = marked(value, var)
    while left and time.monotonic() < deadline:
        time.sleep(0.2)
        left = marked(value, var)
    for pid, _ in left:
        try:
            os.kill(pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
    return left


if __name__ == "__main__":  # python -m robo.testing.procs <run id>: what that run left alive
    for pid, cmd in marked(sys.argv[1]):
        print(pid, cmd)
