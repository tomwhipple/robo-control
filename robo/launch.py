"""Start a robot's console, and for a simulated run everything under it.

    python -m robo.launch --robot rover --sim

Builds what the console needs in the robot's repo, starts the processes its description lists
(docs/interfaces.md §3), the logger and the console window, and stops them all when the window closes.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

CHECKOUT = Path(__file__).resolve().parent.parent


def main_checkout() -> Path:
    out = subprocess.run(["git", "rev-parse", "--path-format=absolute", "--git-common-dir"],
                         cwd=CHECKOUT, capture_output=True, text=True)
    return Path(out.stdout.strip()).parent if out.returncode == 0 else CHECKOUT


def robot_repo(robot_id: str) -> Path:
    override = os.environ.get(f"ROBO_ROBOT_PATH_{robot_id.upper()}")
    if override:
        return Path(override).expanduser().resolve()
    registry = json.loads((CHECKOUT / "robots.json").read_text())
    if robot_id not in registry:
        sys.exit(f"unknown robot '{robot_id}': robots.json lists {sorted(registry)}")
    return (main_checkout().parent / registry[robot_id]).resolve()


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Run:
    def __init__(self, run_dir: Path, *, die_with_parent: bool = False) -> None:
        self.run_dir = run_dir
        self.procs: list[tuple[str, subprocess.Popen]] = []
        self.ports: dict[str, int] = {}
        self.closed = False          # stop_all() has begun: start() refuses from then on
        self._lock = threading.Lock()
        # Linux: children get SIGTERM when the thread that started them exits (the console's
        # simulator-spawner thread lives as long as the console), so they never outlive a console that
        # was killed. `setpriv` (util-linux) sets it before exec; without it a preexec hook does (a
        # multithreaded process should avoid one). macOS has no equivalent: a killed console can leave
        # its simulator running there.
        self._prefix: list[str] = []
        self._preexec = None
        if die_with_parent and sys.platform.startswith("linux"):
            setpriv = shutil.which("setpriv")
            if setpriv:
                self._prefix = [setpriv, "--pdeathsig", "TERM", "--"]
            else:
                import ctypes
                libc = ctypes.CDLL("libc.so.6", use_errno=True)
                sigterm, parent = int(signal.SIGTERM), os.getpid()

                def preexec() -> None:   # in the child between fork and exec
                    libc.prctl(1, sigterm)   # PR_SET_PDEATHSIG
                    if os.getppid() != parent:   # the parent went before the signal was armed
                        os._exit(1)

                self._preexec = preexec

    def port(self, name: str) -> int:
        if name not in self.ports:
            self.ports[name] = free_port()
        return self.ports[name]

    def expand(self, text: str, subst: dict[str, str], home: dict[str, float] | None = None) -> str:
        text = re.sub(r"\{port:(\w+)\}", lambda m: str(self.port(m.group(1))), text)
        def home_value(m: re.Match) -> str:
            if m.group(1) not in (home or {}):
                raise RuntimeError(f"{m.group(0)}: the description has no position channel {m.group(1)!r}")
            return f"{home[m.group(1)]:g}"

        text = re.sub(r"\{home:(\w+)\}", home_value, text)
        for k, v in subst.items():
            text = text.replace("{" + k + "}", v)
        return text

    def start(self, name: str, cmd: list[str], env: dict[str, str], cwd: Path) -> subprocess.Popen:
        with self._lock:
            if self.closed:
                raise RuntimeError(f"not starting {name}: the run is stopping")
        log = open(self.run_dir / f"{name}.log", "wb")
        proc = subprocess.Popen(self._prefix + cmd, env=env, cwd=cwd, stdout=log, stderr=subprocess.STDOUT,
                                preexec_fn=self._preexec)
        with self._lock:
            if not self.closed:
                self.procs.append((name, proc))
                return proc
        proc.kill()      # stop_all() began while it was starting, and has not seen it
        proc.wait()
        raise RuntimeError(f"not starting {name}: the run is stopping")

    def log_tail(self, name: str, lines: int = 25) -> str:
        try:
            text = (self.run_dir / f"{name}.log").read_text(errors="replace")
        except OSError:
            return ""
        return "\n".join(text.splitlines()[-lines:])

    def dead(self) -> bool:
        """True when any process of the run has exited."""
        return any(proc.poll() is not None for _, proc in self.procs)

    def check_alive(self) -> None:
        for name, proc in self.procs:
            if proc.poll() is not None:
                raise RuntimeError(f"{name} exited with code {proc.returncode}:\n{self.log_tail(name)}")

    def wait_for(self, what: str, ready, timeout: float = 30.0) -> None:
        deadline = time.monotonic() + timeout
        while not ready():
            self.check_alive()
            if time.monotonic() > deadline:
                raise RuntimeError(f"timed out waiting for {what}")
            time.sleep(0.05)

    def stop_all(self, timeout_s: float = 5.0) -> None:
        with self._lock:
            self.closed = True
            procs = list(self.procs)
        for _, proc in reversed(procs):
            if proc.poll() is None:
                proc.send_signal(signal.SIGTERM)
        deadline = time.monotonic() + timeout_s
        for _, proc in reversed(procs):
            try:
                proc.wait(max(0.0, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                proc.kill()


def logger_env(env: dict[str, str], robot_id: str) -> dict[str, str]:
    """A real run's logger reaches the robot the way the console will at startup: by the robot host
    saved in the console's settings, unless the environment already names an endpoint."""
    from robo.console.settings import Settings
    from robo.endpoints import robot_endpoint

    if env.get("ROBO_ZENOH_CONNECT"):
        return env
    try:
        endpoint = robot_endpoint(str(Settings(robot_id).get("robot_host") or ""))
    except ValueError:
        return env
    if not endpoint:
        return env
    return dict(env, ROBO_ZENOH_CONNECT=endpoint, ROBO_ZENOH_SCOUTING="0")


def stack_env(env: dict[str, str]) -> dict[str, str]:
    """The environment a process of the stack runs in: the checkout and the generated protobuf code on
    its path."""
    out = dict(env)
    out["PYTHONPATH"] = os.pathsep.join([str(CHECKOUT), str(CHECKOUT / "build" / "gen" / "py")])
    return out


def start_sim(run: Run, description: dict, repo: Path, env: dict[str, str], subst: dict[str, str],
              home: dict[str, float], extra: dict[str, list[str]] | None = None,
              *, stopped=lambda: False) -> dict[str, str]:
    """Start the processes the description's `launch.sim` lists (the twin, then the adapter, which
    listens on a free loopback port). Returns the environment that reaches that bus: scouting off,
    ROBO_ZENOH_CONNECT the adapter's endpoint, ROBO_SIM_ENDPOINT the same, for whoever started in it.
    `env` carries the bus namespace. `stopped()` true abandons the start (raises RuntimeError)."""
    extra = extra or {}
    bus_port = run.port("bus")
    env = dict(env, ROBO_ZENOH_SCOUTING="0")
    # Each process also listens on loopback so the others can reach it directly (peers do not relay).
    endpoint = f"tcp/127.0.0.1:{bus_port}"
    connect = dict(env, ROBO_ZENOH_CONNECT=endpoint, ROBO_ZENOH_LISTEN="tcp/127.0.0.1:0",
                   ROBO_SIM_ENDPOINT=endpoint)
    listen = dict(env, ROBO_ZENOH_LISTEN=endpoint)
    for spec in description["launch"]["sim"]:
        if stopped():
            raise RuntimeError("the simulator start was cancelled")
        name = spec["name"]
        cmd = [run.expand(c, subst, home) for c in spec["cmd"]] + extra.get(name, [])
        run.start(name, cmd, listen if spec.get("bus") == "listen" else connect, repo)
        if "ready_file" in spec:
            path = Path(run.expand(spec["ready_file"], subst))
            run.wait_for(f"{name} ({path.name})", path.exists)
        if spec.get("bus") == "listen":
            run.wait_for(f"{name} (bus endpoint)", lambda: port_open(bus_port))
    return connect


def port_open(port: int) -> bool:
    with socket.socket() as s:
        s.settimeout(0.2)
        return s.connect_ex(("127.0.0.1", port)) == 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", default="rover")
    ap.add_argument("--sim", action="store_true", help="run the robot's simulated twin locally")
    ap.add_argument("--no-logger", action="store_true")
    ap.add_argument("--no-console", action="store_true", help="run everything but the window, until interrupted")
    ap.add_argument("--bus-port", type=int, help="loopback TCP port for a simulated run's bus (default: a free one)")
    ap.add_argument("--run-dir", type=Path, help="scratch directory for this run (default: a new temp directory)")
    ap.add_argument("--no-build", action="store_true", help="skip the robot repo's `make robo-control`")
    ap.add_argument("--extra", action="append", default=[], metavar="NAME=ARGS",
                    help="extra arguments for a launched process (twin, adapter, logger, console)")
    args = ap.parse_args(argv)

    extra: dict[str, list[str]] = {}
    for item in args.extra:
        name, _, rest = item.partition("=")
        extra.setdefault(name, []).extend(shlex.split(rest))

    repo = robot_repo(args.robot)
    if not (repo / "robo" / "robot.json").exists():
        sys.exit(f"no robot description at {repo}/robo/robot.json")
    python = sys.executable
    if not args.no_build:
        build = subprocess.run(["make", "-C", str(repo), "robo-control",
                                f"ROBO_CONTROL_DIR={CHECKOUT}", f"PY={python}"])
        if build.returncode:
            sys.exit(f"`make robo-control` failed in {repo}")
    description_path = repo / "robo" / "robot.json"
    description = json.loads(description_path.read_text())
    from robo.controller import RobotDescription
    home = RobotDescription.from_dict(description).home

    env = stack_env(dict(os.environ))
    if CHECKOUT != main_checkout() and "ROBO_NS" not in env:
        # A development checkout must not command a robot the main checkout is driving.
        env["ROBO_NS"] = "robo_dev_" + re.sub(r"\W", "_", CHECKOUT.name)

    if args.run_dir:
        args.run_dir.mkdir(parents=True, exist_ok=True)
    run = Run(args.run_dir or Path(tempfile.mkdtemp(prefix=f"robo-{args.robot}-")))
    if args.bus_port:
        run.ports["bus"] = args.bus_port
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=repo, capture_output=True, text=True)
    subst = {"repo": str(repo), "python": python, "run_dir": str(run.run_dir),
             "robot_id": description["id"], "commit": commit.stdout.strip() or "unknown"}
    code = 1
    try:
        if args.sim:
            env = start_sim(run, description, repo, env, subst, home, extra)
        if not args.no_logger:
            run.start("logger", [python, "-m", "robo.logger"] + extra.get("logger", []),
                      env if args.sim else logger_env(env, description["id"]), CHECKOUT)
        if args.no_console:
            print(f"{description['name']}: running without a console; logs in {run.run_dir}", flush=True)
            while True:
                run.check_alive()
                time.sleep(0.2)
        console = run.start("console", [python, "-m", "robo.console", "--robot", description["id"],
                                        "--description", str(description_path)] + extra.get("console", []),
                            env, CHECKOUT)
        print(f"{description['name']}: console running; logs in {run.run_dir}", flush=True)
        while console.poll() is None:
            for name, proc in run.procs:
                if proc is not console and proc.poll() is not None:
                    print(f"warning: {name} exited with code {proc.returncode}:\n{run.log_tail(name)}",
                          file=sys.stderr, flush=True)
                    run.procs.remove((name, proc))
            time.sleep(0.2)
        code = console.returncode
        if code:
            print(run.log_tail("console"), file=sys.stderr)
    except RuntimeError as err:
        print(f"launch failed: {err}", file=sys.stderr)
    except KeyboardInterrupt:
        code = 130
    finally:
        run.stop_all()
    return code


if __name__ == "__main__":
    sys.exit(main())
