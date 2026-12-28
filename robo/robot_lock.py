"""Who may build a robot's side for this robo-control checkout, and who may run from that build.

A robot's repo beside this one (robots.json) serves every robo-control checkout on the machine: the main
one and each worktree. What its `make robo-control` builds against a checkout (the rover's roverd, from
this checkout's core/ and schemas/) goes into a directory of that checkout, `build/robots/<robot id>`
(`build_dir`), which the robot's `make robo-control` and `make test` get as ROBO_CONTROL_BUILD and its
launch commands as `{build}` (docs/interfaces.md §3). So two checkouts' gates build and run from the
robot's repo at the same time, each from its own build; what the robot's repo builds that does not depend
on the checkout, it shares, and renames into place when it rebuilds it.

Within one checkout, the steps that run from that build share it with any build of it: a process started
while the linker writes its binary fails (`Permission denied`). So each takes a lock on it,
`build/robots/<robot id>.lock` (fcntl.flock: Linux and macOS): a build (`make robo-control`) is
exclusive, running from it is shared. Another checkout never waits for it.

A wait is printed, with how long it took. A process that holds the lock passes ROBO_ROBOT_LOCK=<build
dir> to what it runs; robo.launch started under it neither builds nor locks again. ROBO_ROBOT_LOCK_LOG=
<file> appends every build, hold and release there, one JSON line each.

    python -m robo.robot_lock --repo DIR --robot ID [--checkout DIR] [--build] [--label NAME] [-- CMD ...]

--build builds first; CMD then runs holding the shared lock. A directory without robo/robot.json is not a
robot checkout: CMD runs without a lock.
"""
from __future__ import annotations

import argparse
import contextlib
import fcntl
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import IO, Iterator

LOCK_ENV = "ROBO_ROBOT_LOCK"
LOG_ENV = "ROBO_ROBOT_LOCK_LOG"
BUILD_ENV = "ROBO_CONTROL_BUILD"
CHECKOUT = Path(__file__).resolve().parent.parent


def build_dir(robot_id: str, checkout: Path = CHECKOUT) -> Path:
    """Where the robot's repo builds what depends on this checkout (mk/test.mk names the rover's too)."""
    return Path(checkout).resolve() / "build" / "robots" / robot_id


def build_failed(repo: Path, env: dict[str, str] | None = None) -> str:
    """What to say when `make robo-control` fails in `repo`: the build links native libraries (zenoh-c,
    zenoh-cpp, protobuf, OpenCV), and where they are off the default path it finds them through
    CMAKE_PREFIX_PATH, which the lab services read from ~/.config/robo-control/lab.env."""
    prefix = (os.environ if env is None else env).get("CMAKE_PREFIX_PATH", "")
    if prefix:
        where = (f"CMAKE_PREFIX_PATH is {prefix}; if the build says a library was not found, it is not under "
                 "that prefix: fix the prefix")
    else:
        where = ("CMAKE_PREFIX_PATH is not set here; if the build says a library was not found, set it to the "
                 "prefix that holds them")
    return (f"`make robo-control` failed in {repo}\n{where} (on the lab server "
            "CMAKE_PREFIX_PATH=$HOME/.local/opt/robo-native in ~/.config/robo-control/lab.env, docs/lab-server.md), "
            "then restart the service")


def held(build: Path) -> bool:
    """True if a parent process already holds the lock on `build` (and built it)."""
    return os.environ.get(LOCK_ENV) == str(Path(build).resolve())


class RobotLock:
    def __init__(self, repo: Path, robot_id: str, checkout: Path = CHECKOUT, label: str = "") -> None:
        self.repo = Path(repo).resolve()
        self.checkout = Path(checkout).resolve()
        self.build_dir = build_dir(robot_id, self.checkout)
        self.label = label or "robo-control"
        self.path = self.build_dir.parent / f"{robot_id}.lock"

    def is_robot(self) -> bool:
        return (self.repo / "robo" / "robot.json").exists()

    def _event(self, event: str, **more) -> None:
        log = os.environ.get(LOG_ENV)
        if not log:
            return
        line = json.dumps({"t": round(time.time(), 3), "pid": os.getpid(), "label": self.label,
                           "checkout": str(self.checkout), "repo": str(self.repo), "build": str(self.build_dir),
                           "event": event, **more})
        with open(log, "a") as f:
            f.write(line + "\n")

    @contextlib.contextmanager
    def _flock(self, exclusive: bool) -> Iterator[IO]:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        mode = "exclusive" if exclusive else "shared"
        f = open(self.path, "a")
        try:
            op = fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH
            t0 = time.monotonic()
            try:
                fcntl.flock(f, op | fcntl.LOCK_NB)
            except BlockingIOError:
                busy = "steps running from it" if exclusive else "its build"
                print(f"robot-lock: {self.label} waits for {self.build_dir} ({mode}; {busy})",
                      file=sys.stderr, flush=True)
                self._event("wait", mode=mode)
                fcntl.flock(f, op)
                print(f"robot-lock: {self.label} got {self.build_dir} ({mode}) after {time.monotonic() - t0:.0f} s",
                      file=sys.stderr, flush=True)
            self._event("acquired", mode=mode, waited_s=round(time.monotonic() - t0, 3))
            try:
                yield f
            finally:
                self._event("released", mode=mode)
                fcntl.flock(f, fcntl.LOCK_UN)
        finally:
            f.close()

    def build(self, python: str = sys.executable) -> bool:
        """`make robo-control` in the robot's repo, for this checkout into its build dir, alone among this
        checkout's steps. False if the build failed. A robot repo with a .venv of its own runs its own generators on it
        (PY): the biped's need packages this checkout's `python` does not have. ROBO_PY is always `python`."""
        own = self.repo / ".venv" / "bin" / "python"
        with self._flock(exclusive=True):
            self._event("build-start")
            rc = subprocess.run(["make", "-C", str(self.repo), "robo-control", f"ROBO_CONTROL_DIR={self.checkout}",
                                 f"{BUILD_ENV}={self.build_dir}", f"PY={own if own.exists() else python}", f"ROBO_PY={python}"]).returncode
            self._event("build-end", rc=rc)
            return rc == 0

    @contextlib.contextmanager
    def shared(self) -> Iterator[None]:
        """Hold the shared lock: run from this checkout's build while nothing rebuilds it."""
        with self._flock(exclusive=False):
            yield


def _run(cmd: list[str], env: dict[str, str]) -> int:
    proc = subprocess.Popen(cmd, env=env)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda n, _f: proc.send_signal(n))
    rc = proc.wait()
    return 128 - rc if rc < 0 else rc


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--repo", type=Path, required=True, help="the robot's checkout")
    ap.add_argument("--robot", required=True, help="the robot's id in robots.json: its build is build/robots/<id>")
    ap.add_argument("--checkout", type=Path, default=CHECKOUT, help="the robo-control checkout it builds for")
    ap.add_argument("--build", action="store_true", help="build it first")
    ap.add_argument("--label", default="", help="what is running, for the wait messages")
    ap.add_argument("cmd", nargs=argparse.REMAINDER, help="-- the command to run holding the shared lock")
    args = ap.parse_args(argv)
    cmd = args.cmd[1:] if args.cmd[:1] == ["--"] else args.cmd
    lock = RobotLock(args.repo, args.robot, args.checkout, args.label or (Path(cmd[0]).name if cmd else ""))
    if not lock.is_robot():
        return _run(cmd, dict(os.environ)) if cmd else 0
    if args.build and not lock.build():
        print(f"robot-lock: {build_failed(lock.repo)}", file=sys.stderr)
        return 2
    if not cmd:
        return 0
    with lock.shared():
        return _run(cmd, dict(os.environ, **{LOCK_ENV: str(lock.build_dir)}))


if __name__ == "__main__":
    sys.exit(main())
