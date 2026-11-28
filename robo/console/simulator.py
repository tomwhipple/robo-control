"""The simulated robot the Setup tab's "Connect simulator" button starts and attaches to.

The stack is the one `python -m robo.launch --sim` starts (the twin and adapter the robot's
description lists under `launch.sim`), in the console's own bus namespace, on a free loopback port,
with a scratch directory of its own. It lives until the console closes; on Linux its processes also die
with the console if it is killed (macOS has no equivalent). A console that the launcher started with
`--sim` already has one: the launcher names it in ROBO_SIM_ENDPOINT, and the button attaches to that
instead of starting another, provided something still listens there.
"""
from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from robo import bus as busmod
from robo import launch
from robo.endpoints import _listen_host_port


def listening(endpoint: str) -> bool:
    """True when something accepts TCP connections at a tcp/host:port endpoint."""
    parts = _listen_host_port(endpoint)
    if not parts or parts[0] != "tcp":
        return False
    try:
        with socket.create_connection((parts[1], int(parts[2])), timeout=0.3):
            return True
    except OSError:
        return False


class Simulator:
    def __init__(self, description_path: str | Path, robot_id: str, *, extra: dict[str, list[str]] | None = None,
                 existing: str | None = None) -> None:
        self.description_path = Path(description_path)
        self.robot_id = robot_id
        self.extra = extra or {}
        self._existing = existing if existing is not None else os.environ.get("ROBO_SIM_ENDPOINT") or None
        self._run: launch.Run | None = None
        self._endpoint: str | None = None
        self._lock = threading.Lock()
        self._stopped = False
        # One thread starts every process, and lives as long as the console: Linux's parent-death signal
        # is tied to the thread that forked, so a short-lived start thread would kill the stack.
        self._spawner = ThreadPoolExecutor(1, thread_name_prefix="simulator-spawn")

    @property
    def run_dir(self) -> Path | None:
        return self._run.run_dir if self._run else None

    @property
    def endpoint(self) -> str | None:
        """Where a running simulator listens (the launcher's, if it still answers, or the one this console
        started), else None."""
        if self._existing and listening(self._existing):
            return self._existing
        if self._run is not None and self._endpoint and not self._run.dead():
            return self._endpoint
        return None

    def start(self) -> str:
        """The endpoint of a running simulator, starting one if there is none. Blocks until the adapter's
        bus endpoint is open (seconds); call it off the GUI thread. Raises RuntimeError with the failing
        process's log on failure, and with nothing left running."""
        try:
            return self._spawner.submit(self._start).result()
        except RuntimeError as e:
            if self._stopped and "cannot schedule" in str(e):
                raise RuntimeError("the console is closing") from None
            raise

    def _start(self) -> str:
        with self._lock:
            if self._stopped:
                raise RuntimeError("the console is closing")
            if (endpoint := self.endpoint) is not None:
                return endpoint
            if self._run is not None:      # a stack that died: clear it out before starting afresh
                self._run.stop_all()
            repo = self.description_path.resolve().parent.parent
            description = json.loads(self.description_path.read_text())
            if not description.get("launch", {}).get("sim"):
                raise RuntimeError(f"{description.get('name', self.robot_id)} has no simulated stack "
                                   f"(launch.sim in {self.description_path})")
            from robo.controller import RobotDescription
            home = RobotDescription.from_dict(description).home
            commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=repo, capture_output=True,
                                    text=True)
            run = launch.Run(Path(tempfile.mkdtemp(prefix=f"robo-{self.robot_id}-sim-")), die_with_parent=True)
            self._run, self._endpoint = run, None
            subst = {"repo": str(repo), "python": sys.executable, "run_dir": str(run.run_dir),
                     "robot_id": description["id"], "commit": commit.stdout.strip() or "unknown"}
            # The console's own namespace, so the simulated robot is only reachable from here.
            env = launch.stack_env(dict(os.environ, ROBO_NS=busmod.namespace()))
            env.pop("ROBO_ZENOH_CONNECT", None)
            try:
                connect = launch.start_sim(run, description, repo, env, subst, home, self.extra,
                                           stopped=lambda: self._stopped)
                if self._stopped:
                    raise RuntimeError("the console is closing")
            except BaseException:
                run.stop_all()
                raise
            self._endpoint = connect["ROBO_ZENOH_CONNECT"]
            return self._endpoint

    def stop(self, timeout_s: float = 2.0) -> None:
        """Stop what this console started (not the launcher's). Safe at any time, from any thread; a start
        in progress is abandoned and its processes stopped."""
        self._stopped = True
        run = self._run
        if run is not None:
            run.stop_all(timeout_s)
        self._spawner.shutdown(wait=False)
