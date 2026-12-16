"""Start a robot's console, and for a simulated run everything under it.

    python -m robo.launch --robot rover --sim
    python -m robo.launch                       # no robot: the console's New Connection dialog

Builds what the console needs in the robot's repo, starts the processes its description lists
(docs/interfaces.md §3), the logger and the console window, and stops them all when the window closes.
A simulated run is listed in the simulator registry (robo/registry.py) while it runs.

The logger: a run on the network (no --sim) first looks for the lab server's logger service on its bus
(robo/logger/service.py) and starts a logger of its own only when none answers. A simulated run's bus is
private (loopback, scouting off), so no service can be on it: it always starts its own.
"""
from __future__ import annotations

import argparse
import contextlib
import json
import os
import re
import shlex
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from robo import registry, robot_lock
from robo.console.camera_why import left_out_env, no_render_env

CHECKOUT = Path(__file__).resolve().parent.parent
STOP_GRACE_S = 10.0     # after SIGTERM to the stack, before what is left is killed (the lab service's own grace is longer)
RESTART_CODE = 75       # EX_TEMPFAIL: a process that ends with it asks to be started again (rover-bot's mapper, roverslam)
RESTART_DELAY_S = 2.0   # before it is started again, as the rover's systemd unit (RestartSec=2) does
RESTART_LIMIT = 5       # starts again allowed within RESTART_WINDOW_S; one more is an ordinary exit
RESTART_WINDOW_S = 30.0
LABELLER_ENV = "ROBO_SIM_LABELLER"   # 1: a simulated run starts its own labeller (--labeller)


def main_checkout() -> Path:
    out = subprocess.run(["git", "rev-parse", "--path-format=absolute", "--git-common-dir"],
                         cwd=CHECKOUT, capture_output=True, text=True)
    return Path(out.stdout.strip()).parent if out.returncode == 0 else CHECKOUT


def robot_repo(robot_id: str) -> Path:
    override = os.environ.get(f"ROBO_ROBOT_PATH_{robot_id.upper()}")
    if override:
        return Path(override).expanduser().resolve()
    known = json.loads((CHECKOUT / "robots.json").read_text())
    if robot_id not in known:
        sys.exit(f"unknown robot '{robot_id}': robots.json lists {sorted(known)}")
    return (main_checkout().parent / known[robot_id]).resolve()


def default_namespace(env: dict[str, str] | None = None) -> str:
    """ROBO_NS if set; else `robo` in the main checkout and `robo_dev_<checkout>` in any other, so a
    development checkout cannot command a robot the main checkout is driving."""
    env = os.environ if env is None else env
    if env.get("ROBO_NS"):
        return env["ROBO_NS"]
    return "robo" if CHECKOUT == main_checkout() else "robo_dev_" + re.sub(r"\W", "_", CHECKOUT.name)


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Run:
    def __init__(self, run_dir: Path) -> None:
        self.run_dir = run_dir
        self.procs: list[tuple[str, subprocess.Popen]] = []
        self.ports: dict[str, int] = {}
        # the recipe's `optional` processes left out because their program is not built on this machine: {name: why}
        self.left_out: dict[str, str] = {}
        # processes the run goes on without when they end (the simulator's labeller)
        self.helpers: set[str] = set()
        # how to start a process again (cmd, env, cwd), when it ends with RESTART_CODE; the moment (time.monotonic) a
        # restart is due, per name; the times of the restarts made, per name
        self.again: dict[str, tuple[list[str], dict[str, str], Path]] = {}
        self.restart_due: dict[str, float] = {}
        self.restarted: dict[str, list[float]] = {}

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

    def start(self, name: str, cmd: list[str], env: dict[str, str], cwd: Path,
              restartable: bool = True) -> subprocess.Popen:
        """Start a process of the run, its output in `<name>.log`. One that ends with RESTART_CODE is started again
        (`restartable`; see `restarts`)."""
        log = open(self.run_dir / f"{name}.log", "wb")
        proc = subprocess.Popen(cmd, env=env, cwd=cwd, stdout=log, stderr=subprocess.STDOUT)
        log.close()
        self.procs.append((name, proc))
        if restartable:
            self.again[name] = (cmd, env, cwd)
        return proc

    def restarts(self) -> set[str]:
        """Start again the processes that ended with RESTART_CODE, as the rover's systemd unit does (`Restart=on-failure`,
        `RestartSec=2`): a process that ends with it is said, and started again RESTART_DELAY_S later (this does not wait: call
        it in every loop that watches the processes). The new process takes the old one's place in `procs`, its log goes on
        in the same file, and what the recipe waited for (ready files, ports) is not waited for again. After RESTART_LIMIT
        starts again within RESTART_WINDOW_S the process is left to end like any other. Returns the names that are waiting to
        be started again, which the caller does not treat as ended."""
        now = time.monotonic()
        for i, (name, proc) in enumerate(list(self.procs)):
            if name not in self.again or proc.poll() != RESTART_CODE:
                continue
            if name not in self.restart_due:
                times = [t for t in self.restarted.get(name, []) if now - t < RESTART_WINDOW_S]
                if len(times) >= RESTART_LIMIT:
                    print(f"{name} exited with code {RESTART_CODE} again; {RESTART_LIMIT} restarts in "
                          f"{RESTART_WINDOW_S:g} s are enough, not starting it again", file=sys.stderr, flush=True)
                    self.again.pop(name)
                    continue
                self.restart_due[name] = now + RESTART_DELAY_S
                print(f"{name} exited with code {RESTART_CODE} (asks to be started again); starting it again in "
                      f"{RESTART_DELAY_S:g} s", flush=True)
            elif now >= self.restart_due[name]:
                cmd, env, cwd = self.again[name]
                log = open(self.run_dir / f"{name}.log", "ab")
                fresh = subprocess.Popen(cmd, env=env, cwd=cwd, stdout=log, stderr=subprocess.STDOUT)
                log.close()
                self.procs[i] = (name, fresh)
                del self.restart_due[name]
                self.restarted[name] = [t for t in self.restarted.get(name, []) if now - t < RESTART_WINDOW_S] + [now]
        return set(self.restart_due)

    def log_tail(self, name: str, lines: int = 25) -> str:
        try:
            text = (self.run_dir / f"{name}.log").read_text(errors="replace")
        except OSError:
            return ""
        return "\n".join(text.splitlines()[-lines:])

    def log_text(self, name: str) -> str:
        try:
            return (self.run_dir / f"{name}.log").read_text(errors="replace")
        except OSError:
            return ""

    def check_alive(self) -> None:
        """Raise when a process of the run has ended; one the run can do without (`helpers`) is said and dropped."""
        waiting = self.restarts()
        for name, proc in list(self.procs):
            if proc.poll() is not None and name not in waiting:
                if name in self.helpers:
                    print(f"warning: {name} exited with code {proc.returncode}; the run goes on without it:\n"
                          f"{self.log_tail(name)}", file=sys.stderr, flush=True)
                    self.procs.remove((name, proc))
                    continue
                raise RuntimeError(f"{name} exited with code {proc.returncode}:\n{self.log_tail(name)}")

    def drop_ended(self, keep: subprocess.Popen) -> None:
        """The console's loop: a process other than `keep` (the console) that has ended is said and dropped; the run goes on."""
        waiting = self.restarts()
        for name, proc in list(self.procs):
            if proc is not keep and proc.poll() is not None and name not in waiting:
                print(f"warning: {name} exited with code {proc.returncode}:\n{self.log_tail(name)}",
                      file=sys.stderr, flush=True)
                self.procs.remove((name, proc))

    def wait_for(self, what: str, ready, timeout: float = 30.0) -> None:
        deadline = time.monotonic() + timeout
        while not ready():
            self.check_alive()
            if time.monotonic() > deadline:
                raise RuntimeError(f"timed out waiting for {what}")
            time.sleep(0.05)

    def stop_all(self) -> None:
        # The video recorder goes first: it sends its closing report while the logger is still listening.
        for name, proc in self.procs:
            if name == "video" and proc.poll() is None:
                proc.send_signal(signal.SIGTERM)
                try:
                    proc.wait(10)
                except subprocess.TimeoutExpired:
                    proc.kill()
        for _, proc in reversed(self.procs):
            if proc.poll() is None:
                proc.send_signal(signal.SIGTERM)
        # The mapper saves its map as it ends (a second or two), so this is longer than the twin and the adapter need.
        deadline = time.monotonic() + STOP_GRACE_S
        for _, proc in reversed(self.procs):
            try:
                proc.wait(max(0.0, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                proc.kill()


def stack_env(env: dict[str, str]) -> dict[str, str]:
    """The environment a process of the stack runs in: the checkout and the generated protobuf code on
    its path."""
    out = dict(env)
    out["PYTHONPATH"] = os.pathsep.join([str(CHECKOUT), str(CHECKOUT / "build" / "gen" / "py")])
    return out


def start_sim(run: Run, description: dict, repo: Path, env: dict[str, str], subst: dict[str, str],
              home: dict[str, float], extra: dict[str, list[str]] | None = None,
              listen_host: str = "127.0.0.1", core: bool = False) -> dict[str, str]:
    """Start the processes the description's `launch.sim` lists, in order (docs/interfaces.md §3: the twin, the
    adapter, which listens on a free port of listen_host: loopback, or `[::]` for every interface so a console on
    another machine can connect, and for a rover the mapper). Each starts when the one before is ready: its
    `ready_file` (one path or a list) exists, its log matches `ready_log`, its bus endpoint accepts connections. Returns the
    environment that reaches that bus from this machine: scouting off, ROBO_ZENOH_CONNECT the adapter's loopback
    endpoint. `env` carries the bus namespace.

    A process marked `optional` whose program (the command's first word) is not built on this machine is left out, with a
    line that says so, and recorded in `run.left_out`; the robot runs without it (the rover's mapper, roverslam, is built on
    Linux only)."""
    extra = extra or {}
    bus_port = run.port("bus")
    env = dict(env, ROBO_ZENOH_SCOUTING="0")
    # Each process also listens (on the same interfaces) so the others, and a console that links to the
    # adapter, can reach it directly: peers do not relay.
    endpoint = f"tcp/127.0.0.1:{bus_port}"
    connect = dict(env, ROBO_ZENOH_CONNECT=endpoint, ROBO_ZENOH_LISTEN=f"tcp/{listen_host}:0")
    listen = dict(env, ROBO_ZENOH_LISTEN=f"tcp/{listen_host}:{bus_port}")
    for spec in sim_specs(description, core):
        name = spec["name"]
        cmd = [run.expand(c, subst, home) for c in spec["cmd"]] + extra.get(name, [])
        why = left_out_why(spec, cmd)
        if why:
            run.left_out[name] = why
            print(f"{name}: not available on this machine ({why}); the simulator runs without it", flush=True)
            continue
        proc_env = dict(listen if spec.get("bus") == "listen" else connect)
        for key, value in (spec.get("env") or {}).items():
            proc_env[key] = run.expand(value, subst, home)
        for d in spec.get("mkdir") or []:
            Path(run.expand(d, subst, home)).mkdir(parents=True, exist_ok=True)
        run.start(name, cmd, proc_env, repo)
        files = spec.get("ready_file") or []
        for ready in [files] if isinstance(files, str) else files:
            path = Path(run.expand(ready, subst))
            run.wait_for(f"{name} ({path.name})", path.exists)
        if spec.get("ready_log"):
            pattern = re.compile(run.expand(spec["ready_log"], subst, home))
            run.wait_for(f"{name} (its log saying {spec['ready_log']!r})", lambda: pattern.search(run.log_text(name)),
                         timeout=float(spec.get("ready_timeout_s", 30.0)))
        if spec.get("bus") == "listen":
            run.wait_for(f"{name} (bus endpoint)", lambda: port_open(bus_port))
    return connect


def left_out_why(spec: dict, cmd: list[str]) -> str:
    """Why an `optional` process of a recipe is left out on this machine ("" when it starts): its program, a path, is not
    there (the robot's `make robo-control` does not build it here). A program named without a path is never left out."""
    if not spec.get("optional") or not cmd or os.sep not in cmd[0]:
        return ""
    program = Path(cmd[0])
    return "" if program.exists() else f"{program.name} is not built here: no {program}"


def sim_specs(description: dict, core: bool = False) -> list[dict]:
    """The processes of a simulated run, in the order they start: `launch.sim`, the whole robot. `core` asks for
    `launch.sim_core` instead when the description has one: the twin and the adapter only, in a room of no account, for tests
    of the bus and the control that must not depend on a mapper (robo-control#153)."""
    launch_ = description["launch"]
    return launch_["sim_core"] if core and launch_.get("sim_core") else launch_["sim"]


def port_open(port: int) -> bool:
    with socket.socket() as s:
        s.settimeout(0.2)
        return s.connect_ex(("127.0.0.1", port)) == 0


def find_logger_service(python: str, env: dict[str, str], timeout_s: float) -> dict | None:
    """The lab logger service on the bus `env` reaches (robo.logger.service), or None."""
    try:
        out = subprocess.run([python, "-m", "robo.logger.service", "--timeout", str(timeout_s)], env=env,
                             cwd=CHECKOUT, capture_output=True, text=True, timeout=timeout_s + 30)
    except subprocess.TimeoutExpired:
        return None
    if out.returncode != 0:
        if out.returncode != 3:  # 3: none answered; anything else is worth seeing
            print(f"warning: looking for the logger service failed:\n{out.stderr.strip()}", file=sys.stderr)
        return None
    try:
        return json.loads(out.stdout.strip().splitlines()[-1])
    except (ValueError, IndexError):
        return None


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", help="robot id in robots.json (default: choose in the New Connection dialog)")
    ap.add_argument("--sim", action="store_true", help="run the robot's simulated twin locally")
    ap.add_argument("--no-logger", action="store_true", help="start no logger, and do not look for the service")
    ap.add_argument("--service-wait", type=float, default=4.0, metavar="S",
                    help="without --sim: seconds to wait for the lab logger service before starting a logger "
                         "of this run's own (default %(default)s)")
    ap.add_argument("--video", action="store_true",
                    help="with --sim: the simulated cameras record into the session (renders both cameras; "
                         "docs/recording.md); a robot on the network's cameras record without it whenever this run "
                         "starts its own logger")
    ap.add_argument("--core", action="store_true",
                    help="with --sim: only the robot's `launch.sim_core` (the twin and the adapter: no mapper, the simplest room) "
                         "when its description has one, for tests of the bus and the control")
    ap.add_argument("--labeller", action=argparse.BooleanOptionalAction,
                    default=os.environ.get(LABELLER_ENV, "").strip().lower() in ("1", "true", "yes"),
                    help="with --sim: start a labeller (robo.labeller) on the simulator's bus, so what its mapper's keyframes "
                         "show appears on its map as objects; Ollama and the model as the labeller's own settings say "
                         f"(docs/labeller.md); the simulator runs on if it ends (default ${LABELLER_ENV}, else off)")
    ap.add_argument("--no-console", action="store_true", help="run everything but the window, until interrupted")
    ap.add_argument("--bus-port", type=int, help="TCP port of a simulated run's adapter (default: a free one)")
    ap.add_argument("--listen-all", action="store_true",
                    help="with --sim: the stack listens on every interface, not only loopback, so a console on "
                         "another machine can connect to the adapter (the lab simulator service, robo/labsim)")
    ap.add_argument("--run-dir", type=Path, help="scratch directory for this run (default: a new temp directory)")
    ap.add_argument("--no-build", action="store_true", help="skip the robot repo's `make robo-control`")
    ap.add_argument("--extra", action="append", default=[], metavar="NAME=ARGS",
                    help="extra arguments for a launched process (twin, adapter, logger, console)")
    args = ap.parse_args(argv)

    extra: dict[str, list[str]] = {}
    for item in args.extra:
        name, _, rest = item.partition("=")
        extra.setdefault(name, []).extend(shlex.split(rest))

    env = stack_env(dict(os.environ))
    env["ROBO_NS"] = default_namespace(env)
    python = sys.executable
    if args.listen_all and not args.sim:
        ap.error("--listen-all needs --sim")
    if args.core and not args.sim:
        ap.error("--core needs --sim")
    labeller = args.labeller and args.sim and not args.core
    if not args.robot:
        if args.sim or args.no_console:
            ap.error("--sim and --no-console need --robot")
        try:
            return subprocess.call([python, "-m", "robo.console"] + extra.get("console", []), env=env, cwd=CHECKOUT)
        except KeyboardInterrupt:
            return 130

    repo = robot_repo(args.robot)
    if not (repo / "robo" / "robot.json").exists():
        sys.exit(f"no robot description at {repo}/robo/robot.json")
    # The robot's repo builds what depends on this checkout into a directory of this checkout, `{build}` in
    # its launch commands (robo/robot_lock.py): build it alone among this checkout's runs, and start the
    # stack from it while nothing rebuilds it. Under a gate step that holds the lock (and built it), neither
    # again.
    build = robot_lock.build_dir(args.robot)
    lock = None if robot_lock.held(build) else robot_lock.RobotLock(repo, args.robot, CHECKOUT, "robo.launch")
    if lock and not args.no_build and not lock.build(python):
        sys.exit(robot_lock.build_failed(repo))
    description_path = repo / "robo" / "robot.json"
    description = json.loads(description_path.read_text())
    from robo.controller import RobotDescription
    home = RobotDescription.from_dict(description).home

    if args.run_dir:
        args.run_dir.mkdir(parents=True, exist_ok=True)
    run = Run(args.run_dir or Path(tempfile.mkdtemp(prefix=f"robo-{args.robot}-")))
    if args.bus_port:
        run.ports["bus"] = args.bus_port
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=repo, capture_output=True, text=True)
    subst = {"repo": str(repo), "build": str(build), "python": python, "run_dir": str(run.run_dir),
             "robot_id": description["id"], "commit": commit.stdout.strip() or "unknown",
             # the address a process of the stack that serves something other than the bus (the twin's camera streams)
             # listens on: every interface when a console on another machine will connect, else loopback
             "bind": "0.0.0.0" if args.listen_all else "127.0.0.1"}
    env[robot_lock.BUILD_ENV] = str(build)
    code = 1
    record = None
    # The twin was told not to render: it makes no camera pictures. The registry record and the environment of the
    # console this launcher opens say so, so the console's camera panes can say why they are empty.
    no_render = args.sim and "--no-render" in extra.get("twin", [])
    try:
        if args.sim:
            with lock.shared() if lock else contextlib.nullcontext():
                env = start_sim(run, description, repo, env, subst, home, extra,
                                listen_host="[::]" if args.listen_all else "127.0.0.1", core=args.core)
            record = registry.write(registry.SIMS, registry.SimRecord(
                robot_id=description["id"], name=description.get("name", description["id"]),
                namespace=env.get("ROBO_NS", "robo"), endpoint=env["ROBO_ZENOH_CONNECT"], pid=os.getpid(),
                run_dir=str(run.run_dir), started=time.time(), description=str(description_path),
                no_render=no_render, left_out=dict(run.left_out)))
            if labeller and "mapper" not in run.left_out:
                # The lab's labeller service follows the lab bus only; a simulator's bus is its own, so it gets a labeller
                # of its own, which keeps nothing after the run (--no-history).
                run.start("labeller", [python, "-m", "robo.labeller", "--robot", description["id"], "--no-history"]
                          + extra.get("labeller", []), env, CHECKOUT)
                run.helpers.add("labeller")
                print(f"labeller: on the simulator's bus, logs in {run.run_dir / 'labeller.log'}", flush=True)
        if not args.no_logger:
            service = None if args.sim else find_logger_service(python, env, args.service_wait)
            if service:
                print(f"recording: the logger service on {service['host']} "
                      f"(sessions in {service['host']}:{service['sessions_dir']}); starting no logger", flush=True)
            else:
                if not args.sim:
                    print("recording: no logger service on the bus; starting a logger of this run's own", flush=True)
                run.start("logger", [python, "-m", "robo.logger"] + extra.get("logger", []), env, CHECKOUT)
                if args.sim and args.video:  # opt in: the twin renders every camera while recording
                    run.start("video", [python, "-m", "robo.logger.video"] + extra.get("video", []), env, CHECKOUT)
                elif not args.sim:
                    # A real robot's cameras stream anyway; their frames carry capture times (docs/recording.md).
                    run.start("video", [python, "-m", "robo.logger.video", "--real-only"] + extra.get("video", []),
                              env, CHECKOUT)
        if args.no_console:
            print(f"{description['name']}: running without a console; logs in {run.run_dir}", flush=True)
            while True:
                run.check_alive()
                time.sleep(0.2)
        console = run.start("console", [python, "-m", "robo.console", "--robot", description["id"],
                                        "--description", str(description_path)] + extra.get("console", []),
                            dict(env, **no_render_env(no_render), **left_out_env(run.left_out)), CHECKOUT,
                            restartable=False)
        print(f"{description['name']}: console running; logs in {run.run_dir}", flush=True)
        while console.poll() is None:
            run.drop_ended(console)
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
        registry.remove(record)
    return code


if __name__ == "__main__":
    sys.exit(main())
