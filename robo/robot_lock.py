"""Who may build a robot's checkout, and who may run from it, when several robo-control checkouts share it.

A robot's repo beside this one (robots.json) serves every robo-control checkout on the machine: the main
one and each worktree. Its `make robo-control` builds against the checkout that asks (ROBO_CONTROL_DIR),
so two gates side by side rebuild it under each other: a process started while the linker writes its
binary fails (`Permission denied`), and a stack can run a binary built against the other checkout's core.

So every step that builds or runs from a robot checkout takes a lock on it, `<robot repo>/build/
robo-control.lock` (fcntl.flock: Linux and macOS):

- a build (`make robo-control`) is exclusive, and records the checkout it built for in
  `<robot repo>/build/robo-control.owner`;
- running from it is shared, among the steps of the checkout it was last built for. A step of another
  checkout waits until they are all done, then rebuilds it for its own checkout and runs.

A wait is printed, with how long it took. A process that holds the lock passes ROBO_ROBOT_LOCK=<robot repo>
to what it runs; robo.launch started under it neither builds nor locks again. ROBO_ROBOT_LOCK_LOG=<file>
appends every build, hold and release there, one JSON line each.

    python -m robo.robot_lock --repo DIR [--checkout DIR] [--build] [--label NAME] [-- CMD ...]

--build builds first even when the last build was for this checkout; CMD then runs holding the shared
lock. A directory without robo/robot.json is not a robot checkout: CMD runs without a lock.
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
CHECKOUT = Path(__file__).resolve().parent.parent


def held(repo: Path) -> bool:
    """True if a parent process already holds the lock on `repo` (and built it for this checkout)."""
    return os.environ.get(LOCK_ENV) == str(Path(repo).resolve())


class RobotLock:
    def __init__(self, repo: Path, checkout: Path = CHECKOUT, label: str = "") -> None:
        self.repo = Path(repo).resolve()
        self.checkout = Path(checkout).resolve()
        self.label = label or "robo-control"
        self.path = self.repo / "build" / "robo-control.lock"
        self.owner_path = self.repo / "build" / "robo-control.owner"

    def is_robot(self) -> bool:
        return (self.repo / "robo" / "robot.json").exists()

    def owner(self) -> str:
        try:
            return self.owner_path.read_text().strip()
        except OSError:
            return ""

    def _event(self, event: str, **more) -> None:
        log = os.environ.get(LOG_ENV)
        if not log:
            return
        line = json.dumps({"t": round(time.time(), 3), "pid": os.getpid(), "label": self.label,
                           "checkout": str(self.checkout), "repo": str(self.repo), "event": event, **more})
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
                busy = self.owner() or "an unknown checkout"
                print(f"robot-lock: {self.label} waits for {self.repo} ({mode}; it is built for {busy})",
                      file=sys.stderr, flush=True)
                self._event("wait", mode=mode)
                fcntl.flock(f, op)
                print(f"robot-lock: {self.label} got {self.repo} ({mode}) after {time.monotonic() - t0:.0f} s",
                      file=sys.stderr, flush=True)
            self._event("acquired", mode=mode, waited_s=round(time.monotonic() - t0, 3))
            try:
                yield f
            finally:
                self._event("released", mode=mode)
                fcntl.flock(f, fcntl.LOCK_UN)
        finally:
            f.close()

    def _make(self, python: str) -> bool:
        """`make robo-control` in the robot's repo, for this checkout; the caller holds the exclusive lock."""
        with contextlib.suppress(FileNotFoundError):
            self.owner_path.unlink()
        self._event("build-start")
        rc = subprocess.run(["make", "-C", str(self.repo), "robo-control",
                             f"ROBO_CONTROL_DIR={self.checkout}", f"PY={python}"]).returncode
        self._event("build-end", rc=rc)
        if rc == 0:
            self.owner_path.write_text(str(self.checkout) + "\n")
        return rc == 0

    def build(self, python: str = sys.executable, only_if_stale: bool = False) -> bool:
        """Build the robot's checkout for this robo-control checkout, alone. False if the build failed."""
        with self._flock(exclusive=True):
            if only_if_stale and self.owner() == str(self.checkout):
                return True
            return self._make(python)

    @contextlib.contextmanager
    def shared(self, python: str = sys.executable, rebuild: bool = True) -> Iterator[None]:
        """Hold the shared lock: run from the robot's checkout while nothing builds it. With `rebuild`,
        only once it is built for this checkout, building it first if another checkout's build is there."""
        while True:
            with self._flock(exclusive=False):
                if not rebuild or self.owner() == str(self.checkout):
                    yield
                    return
            if not self.build(python, only_if_stale=True):
                raise RuntimeError(f"`make robo-control` failed in {self.repo}")


def _run(cmd: list[str], env: dict[str, str]) -> int:
    proc = subprocess.Popen(cmd, env=env)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda n, _f: proc.send_signal(n))
    rc = proc.wait()
    return 128 - rc if rc < 0 else rc


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--repo", type=Path, required=True, help="the robot's checkout")
    ap.add_argument("--checkout", type=Path, default=CHECKOUT, help="the robo-control checkout it builds for")
    ap.add_argument("--build", action="store_true", help="build it first, even if the last build was for this checkout")
    ap.add_argument("--label", default="", help="what is running, for the wait messages")
    ap.add_argument("cmd", nargs=argparse.REMAINDER, help="-- the command to run holding the shared lock")
    args = ap.parse_args(argv)
    cmd = args.cmd[1:] if args.cmd[:1] == ["--"] else args.cmd
    lock = RobotLock(args.repo, args.checkout, args.label or (Path(cmd[0]).name if cmd else ""))
    if not lock.is_robot():
        return _run(cmd, dict(os.environ)) if cmd else 0
    if args.build and not lock.build():
        print(f"robot-lock: `make robo-control` failed in {lock.repo}", file=sys.stderr)
        return 2
    if not cmd:
        return 0
    try:
        with lock.shared():
            return _run(cmd, dict(os.environ, **{LOCK_ENV: str(lock.repo)}))
    except RuntimeError as err:
        print(f"robot-lock: {err}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
