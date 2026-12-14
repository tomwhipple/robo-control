"""The lab server's simulator service: starts robots' simulated stacks on request (docs/interfaces.md §7).

    python -m robo.labsim.service [--max 3] [--robot ID[=REPO] ...] [--extra NAME=ARGS ...]

Answers `<ns>/lab/simulators/request` queries (start a robot's simulator, stop one) and publishes what it
runs on `<ns>/lab/simulators` every second and on each change. Each simulator is one launcher
(`python -m robo.launch --robot ID --sim --no-console --listen-all`) in a process group of its own, in a bus
namespace of its own (`<ns>_labsim<k>`, never the lab's), with scouting off: it is reachable only by
connecting to its adapter's endpoint, and is listed as running only once its adapter's Info says it is
simulated. Never more than --max at once. A stopped simulator's processes are terminated (the launcher
first, then whatever is left of its group); SIGTERM or SIGINT stops them all before the service exits.

The service itself only publishes its announcement and answers queries on the lab bus: it never sends a
robot a command.
"""
from __future__ import annotations

import argparse
import ipaddress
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
from dataclasses import dataclass, field
from pathlib import Path

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import labsim
from robo.endpoints import _listen_host_port, advertised_endpoints

CHECKOUT = Path(__file__).resolve().parents[2]
DEFAULT_MAX = 3
TERM_GRACE_S = 15.0       # the launcher stops its stack (logger finalising) before the group is killed
ROBOT_ID = re.compile(r"[a-z0-9][a-z0-9_-]{0,31}")


def log(text: str) -> None:
    print(f"labsim: {text}", flush=True)


def free_port() -> int:
    """A TCP port free on every interface (the adapter of a simulator listens on all of them)."""
    with socket.socket(socket.AF_INET6 if socket.has_ipv6 else socket.AF_INET) as s:
        s.bind(("::" if socket.has_ipv6 else "", 0))
        return s.getsockname()[1]


def port_open(port: int) -> bool:
    with socket.socket() as s:
        s.settimeout(0.2)
        return s.connect_ex(("127.0.0.1", port)) == 0


def simulatable(robot_id: str, repo: Path) -> dict | None:
    """The robot's description when it has a simulated stack to launch, else None."""
    try:
        d = json.loads((repo / "robo" / "robot.json").read_text())
    except (OSError, ValueError):
        return None
    if d.get("id") != robot_id or not (d.get("launch") or {}).get("sim"):
        return None
    return d


TAILNET = ipaddress.ip_network("100.64.0.0/10")   # Tailscale's addresses (CGNAT space)


def console_endpoints(info_endpoints: list[str], port: int, listen_all: bool) -> list[str]:
    """Where a console on another machine connects to a simulator's adapter: the lab server's address on its
    default route (the LAN), then any Tailscale address its adapter reports. Not every address the adapter
    lists: on the lab server those include a dozen container bridges no other machine can reach."""
    if not listen_all:
        return [f"tcp/127.0.0.1:{port}"]
    out = advertised_endpoints([f"tcp/[::]:{port}"])
    for e in info_endpoints:
        parts = _listen_host_port(e)
        if not parts or parts[2] != str(port):
            continue
        try:
            if ipaddress.ip_address(parts[1]) in TAILNET:
                out.append(e)
        except ValueError:
            continue
    return list(dict.fromkeys(out))


@dataclass
class Sim:
    id: str
    robot_id: str
    name: str
    namespace: str
    port: int
    run_dir: Path
    sessions_dir: str
    requester: str
    started_ns: int
    state: int = pb.LAB_SIM_STARTING
    endpoints: list[str] = field(default_factory=list)
    description_commit: str = ""
    no_render: bool = False
    proc: subprocess.Popen | None = None
    stop_requested: bool = False
    gone: threading.Event = field(default_factory=threading.Event)

    def to_pb(self, host: str) -> pb.LabSimulator:
        return pb.LabSimulator(id=self.id, robot_id=self.robot_id, name=self.name, namespace=self.namespace,
                               endpoints=self.endpoints, state=self.state, simulated=True,
                               started_ns=self.started_ns, host=host, description_commit=self.description_commit,
                               run_dir=str(self.run_dir), sessions_dir=self.sessions_dir, requester=self.requester,
                               no_render=self.no_render)


class Service:
    def __init__(self, bus: robo_bus.Bus, robots: dict[str, Path], *, max_running: int = DEFAULT_MAX,
                 listen_all: bool = True, build: bool = True, logger: bool = True, core: bool = False,
                 labeller: bool = False, extra: list[str] | None = None, run_root: Path | None = None, sessions_root: Path | None = None,
                 start_timeout_s: float = labsim.START_TIMEOUT_S - 20, python: str = sys.executable) -> None:
        self.bus = bus
        self.ns = robo_bus.namespace()
        self.host = socket.gethostname()
        self.robot_repos = dict(robots)
        self.max_running = max_running
        self.listen_all = listen_all
        self.build = build
        self.logger = logger
        self.core = core
        self.labeller = labeller
        self.extra = list(extra or [])
        # A twin told not to render makes no camera pictures: every simulator says so (LabSimulator.no_render)
        self.no_render = any(name == "twin" and "--no-render" in shlex.split(rest)
                             for name, _, rest in (e.partition("=") for e in self.extra))
        self.run_root = run_root
        self.sessions_root = sessions_root if sessions_root is not None else Path.home() / "lab-sessions"
        self.start_timeout_s = start_timeout_s
        self.python = python
        self._lock = threading.Lock()
        self._start_lock = threading.Lock()   # one start (and robot build) at a time
        self._sims: dict[str, Sim] = {}
        self._next = 1
        self._robots: list[str] = []
        self._robots_checked = 0.0
        self._closing = threading.Event()
        self._changed = threading.Event()
        self._thread = threading.Thread(target=self._run, name="labsim", daemon=True)

    # --- the bus side ---

    def start(self) -> "Service":
        self.bus.serve(robo_bus.lab_key(labsim.REQUEST), self.handle, pb.LabSimRequest)
        self._thread.start()
        log(f"namespace {self.ns}, at most {self.max_running} simulators; robots: {', '.join(self.robots()) or 'none'}")
        return self

    def robots(self) -> list[str]:
        """The robot ids it can start: those whose repo has a description with a simulated stack."""
        now = time.monotonic()
        if now - self._robots_checked > 10 or not self._robots_checked:
            self._robots = sorted(r for r, repo in self.robot_repos.items() if simulatable(r, repo))
            self._robots_checked = now
        return self._robots

    def announcement(self) -> pb.LabSimulators:
        with self._lock:
            sims = [s.to_pb(self.host) for s in sorted(self._sims.values(), key=lambda s: s.started_ns)]
        return pb.LabSimulators(host=self.host, pid=os.getpid(), max_running=self.max_running,
                                robots=self.robots(), simulators=sims)

    def publish(self) -> None:
        self.bus.publish(robo_bus.lab_key(labsim.ANNOUNCE), self.announcement())

    def _run(self) -> None:
        next_announce = 0.0
        while not self._closing.is_set():
            self._reap()
            now = time.monotonic()
            if self._changed.is_set() or now >= next_announce:
                self._changed.clear()
                self.publish()
                next_announce = now + labsim.ANNOUNCE_PERIOD_S
            self._changed.wait(0.25)

    def _reap(self) -> None:
        """A simulator whose launcher exited on its own (a process of its stack died) goes from the list."""
        with self._lock:
            dead = [s for s in self._sims.values()
                    if s.proc is not None and s.proc.poll() is not None and not s.stop_requested
                    and s.state == pb.LAB_SIM_RUNNING]
        for s in dead:
            log(f"{s.id}: its launcher exited with code {s.proc.returncode}; removed (logs in {s.run_dir})")
            self._kill_group(s)
            self._remove(s, keep_logs=True)

    def handle(self, req: pb.LabSimRequest) -> pb.LabSimReply:
        who = req.requester or "?"
        if req.action == pb.LabSimRequest.START:
            log(f"start {req.robot_id!r} asked by {who}")
            reply = self.start_sim(req.robot_id, who)
        elif req.action == pb.LabSimRequest.STOP:
            log(f"stop {req.id!r} asked by {who}")
            reply = self.stop_sim(req.id)
        else:
            reply = pb.LabSimReply(ok=False, error="unknown action")
        if not reply.ok:
            log(f"refused: {reply.error}")
        return reply

    # --- starting ---

    def _allocate(self, robot_id: str, description: dict, requester: str) -> Sim | str:
        with self._lock:
            if self._closing.is_set():
                return "the simulator service is shutting down"
            if len(self._sims) >= self.max_running:
                return (f"the lab server already runs {len(self._sims)} simulators (at most {self.max_running}); "
                        f"stop one first")
            while f"{self.ns}_labsim{self._next}" in {s.namespace for s in self._sims.values()}:
                self._next += 1
            k = self._next
            self._next += 1
            ns = f"{self.ns}_labsim{k}"
            sim = Sim(id=f"{robot_id}-sim{k}", robot_id=robot_id, name=description.get("name", robot_id),
                      namespace=ns, port=free_port(),
                      run_dir=Path(tempfile.mkdtemp(prefix=f"labsim-{robot_id}-sim{k}-",
                                                    dir=str(self.run_root) if self.run_root else None)),
                      sessions_dir=str(self.sessions_root / ns) if self.logger else "",
                      requester=requester, started_ns=time.time_ns(), no_render=self.no_render)
            self._sims[sim.id] = sim
        self._changed.set()
        return sim

    def start_sim(self, robot_id: str, requester: str) -> pb.LabSimReply:
        if not ROBOT_ID.fullmatch(robot_id or ""):
            return pb.LabSimReply(ok=False, error=f"not a robot id: {robot_id!r}")
        repo = self.robot_repos.get(robot_id)
        description = simulatable(robot_id, repo) if repo else None
        if description is None:
            return pb.LabSimReply(ok=False, error=f"the lab server cannot simulate {robot_id!r}: it can start "
                                                  f"{', '.join(self.robots()) or 'nothing'}")
        sim = self._allocate(robot_id, description, requester)
        if isinstance(sim, str):
            return pb.LabSimReply(ok=False, error=sim)
        with self._start_lock:
            try:
                self._launch(sim, repo)
                self._wait_ready(sim)
            except RuntimeError as err:
                self._kill_group(sim)
                self._remove(sim, keep_logs=True)
                return pb.LabSimReply(ok=False, error=f"{sim.id} did not start: {err} (logs on {self.host} in "
                                                      f"{sim.run_dir})")
        with self._lock:
            sim.state = pb.LAB_SIM_RUNNING
        self.publish()  # before the reply, so the asker's next look at the list has it running
        log(f"{sim.id} running: namespace {sim.namespace}, adapter at {', '.join(sim.endpoints)}, for {requester}")
        return pb.LabSimReply(ok=True, simulator=sim.to_pb(self.host))

    def _launch(self, sim: Sim, repo: Path) -> None:
        env = {k: v for k, v in os.environ.items() if not k.startswith("ROBO_ZENOH_")}
        env.update(ROBO_NS=sim.namespace, PYTHONUNBUFFERED="1", **{f"ROBO_ROBOT_PATH_{sim.robot_id.upper()}": str(repo)})
        if sim.sessions_dir:
            env["ROBO_SESSIONS_DIR"] = sim.sessions_dir
        cmd = [self.python, "-m", "robo.launch", "--robot", sim.robot_id, "--sim", "--no-console",
               "--bus-port", str(sim.port), "--run-dir", str(sim.run_dir)]
        if self.listen_all:
            cmd.append("--listen-all")
        if not self.build:
            cmd.append("--no-build")
        if not self.logger:
            cmd.append("--no-logger")
        if self.core:
            cmd.append("--core")
        cmd.append("--labeller" if self.labeller else "--no-labeller")
        for e in self.extra:
            cmd += ["--extra", e]
        out = open(sim.run_dir / "launch.log", "wb")
        try:
            # A session (and so a process group) of its own: stopping it reaches every process of its stack.
            sim.proc = subprocess.Popen(cmd, env=env, cwd=CHECKOUT, stdout=out, stderr=subprocess.STDOUT,
                                        stdin=subprocess.DEVNULL, start_new_session=True)
        finally:
            out.close()

    def _wait_ready(self, sim: Sim) -> None:
        """Until the adapter's endpoint is open and its Info says it is simulated."""
        deadline = time.monotonic() + self.start_timeout_s

        def check() -> None:
            if sim.stop_requested:
                raise RuntimeError("stopped while starting")
            if self._closing.is_set():
                raise RuntimeError("the simulator service is shutting down")
            if sim.proc.poll() is not None:
                raise RuntimeError(f"its launcher exited with code {sim.proc.returncode}:\n{self._tail(sim)}")
            if time.monotonic() > deadline:
                raise RuntimeError(f"not up within {self.start_timeout_s:g} s")

        while not port_open(sim.port):
            check()
            time.sleep(0.1)
        infos: list[pb.Info] = []
        got = threading.Event()

        def on_info(_key: str, m: pb.Info) -> None:
            infos.append(m)
            got.set()

        # A session of its own on the simulator's private bus, only to hear its adapter's Info.
        probe = robo_bus.Bus(connect=[f"tcp/127.0.0.1:{sim.port}"], scouting=False, listen=["tcp/127.0.0.1:0"])
        try:
            probe.subscribe(f"{sim.namespace}/robot/{sim.robot_id}/info", on_info, pb.Info)
            while not got.wait(0.2):
                check()
        finally:
            probe.close()
        info = infos[0]
        if not info.simulated:
            raise RuntimeError("its adapter does not say it is simulated (Info.simulated is false): a lab "
                               "simulator must never look like a real robot")
        sim.endpoints = console_endpoints(list(info.endpoints), sim.port, self.listen_all)
        sim.description_commit = info.description_commit

    @staticmethod
    def _tail(sim: Sim, lines: int = 20) -> str:
        try:
            text = (sim.run_dir / "launch.log").read_text(errors="replace")
        except OSError:
            return ""
        return "\n".join(text.splitlines()[-lines:])

    # --- stopping ---

    def stop_sim(self, sim_id: str) -> pb.LabSimReply:
        with self._lock:
            sim = self._sims.get(sim_id)
            if sim is None:
                known = ", ".join(sorted(self._sims)) or "none"
                return pb.LabSimReply(ok=False, error=f"no simulator {sim_id!r} on the lab server (running: {known})")
            first = not sim.stop_requested
            sim.stop_requested = True
            sim.state = pb.LAB_SIM_STOPPING
            snapshot = sim.to_pb(self.host)
        self._changed.set()
        if first:
            self._terminate(sim)
            self._remove(sim)
            self.publish()  # before the reply: the entry is gone from the list the asker sees next
        elif not sim.gone.wait(TERM_GRACE_S + 10):
            return pb.LabSimReply(ok=False, error=f"{sim_id} is still stopping")
        log(f"{sim_id} stopped")
        return pb.LabSimReply(ok=True, simulator=snapshot)

    def _terminate(self, sim: Sim) -> None:
        """SIGTERM to the launcher (it stops its stack in order), then SIGKILL to whatever is left of its group."""
        proc = sim.proc
        if proc is not None and proc.poll() is None:
            try:
                proc.send_signal(signal.SIGTERM)
                proc.wait(TERM_GRACE_S)
            except subprocess.TimeoutExpired:
                log(f"{sim.id}: the launcher did not stop within {TERM_GRACE_S:g} s; killing its group")
            except ProcessLookupError:
                pass
        self._kill_group(sim)

    @staticmethod
    def _kill_group(sim: Sim) -> None:
        if sim.proc is None:
            return
        try:
            os.killpg(sim.proc.pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
        try:
            sim.proc.wait(5)
        except subprocess.TimeoutExpired:
            pass

    def _remove(self, sim: Sim, keep_logs: bool = False) -> None:
        with self._lock:
            self._sims.pop(sim.id, None)
        sim.gone.set()
        self._changed.set()
        if not keep_logs:
            shutil.rmtree(sim.run_dir, ignore_errors=True)

    def close(self) -> None:
        """Stop every simulator (in parallel), announce the empty list, and stop answering."""
        self._closing.set()
        with self._lock:
            sims = list(self._sims.values())
            for s in sims:
                s.stop_requested = True
                s.state = pb.LAB_SIM_STOPPING
        workers = [threading.Thread(target=lambda s=s: (self._terminate(s), self._remove(s))) for s in sims]
        for w in workers:
            w.start()
        for w in workers:
            w.join()
        self._changed.set()
        self._thread.join(2)
        try:
            self.publish()
        except Exception:
            pass
        if sims:
            log(f"stopped {', '.join(s.id for s in sims)}")


def parse_robot(text: str) -> tuple[str, Path | None]:
    rid, sep, path = text.partition("=")
    return rid, (Path(path).expanduser().resolve() if sep else None)


def known_robots(chosen: list[tuple[str, Path | None]]) -> dict[str, Path]:
    """robots.json's robots (their repos beside the main checkout), or only those chosen (ID[=REPO])."""
    from robo.launch import robot_repo

    if not chosen:
        known = json.loads((CHECKOUT / "robots.json").read_text())
        return {rid: robot_repo(rid) for rid in known}
    return {rid: path or robot_repo(rid) for rid, path in chosen}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.labsim.service", description=__doc__.splitlines()[0])
    ap.add_argument("--max", type=int, default=DEFAULT_MAX, help="simulators at once (default %(default)s)")
    ap.add_argument("--robot", action="append", default=[], type=parse_robot, metavar="ID[=REPO]",
                    help="a robot it may simulate, and its repo (default: every robot in robots.json)")
    ap.add_argument("--extra", action="append", default=[], metavar="NAME=ARGS",
                    help="extra arguments for a process of every simulated stack (robo.launch --extra)")
    ap.add_argument("--loopback", action="store_true",
                    help="simulators listen on loopback only (tests); default: every interface, for other machines")
    ap.add_argument("--no-build", action="store_true", help="do not run the robot's `make robo-control` first")
    ap.add_argument("--no-logger", action="store_true", help="simulators record nothing")
    ap.add_argument("--core", action="store_true",
                    help="start each robot's `launch.sim_core` (the twin and the adapter, no mapper) where it has one (tests)")
    ap.add_argument("--labeller", action="store_true",
                    help="each simulator starts a labeller of its own on its bus (robo.launch --labeller: the objects its "
                         "keyframes show, on its map), with the Ollama and model of this service's environment (docs/labeller.md)")
    ap.add_argument("--sessions-root", type=Path, default=None,
                    help="a simulator's logger records into ROOT/<its namespace> (default ~/lab-sessions)")
    ap.add_argument("--run-root", type=Path, default=None, help="where run directories go (default: the temp dir)")
    ap.add_argument("--start-timeout", type=float, default=labsim.START_TIMEOUT_S - 20, metavar="S")
    args = ap.parse_args(argv)
    if args.max < 1:
        ap.error("--max must be at least 1")
    for e in args.extra:
        name, sep, rest = e.partition("=")
        if not sep or not name:
            ap.error(f"--extra {e!r}: NAME=ARGS")
        shlex.split(rest)

    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    bus = robo_bus.Bus()
    svc = Service(bus, known_robots(args.robot), max_running=args.max, listen_all=not args.loopback,
                  build=not args.no_build, logger=not args.no_logger, core=args.core, labeller=args.labeller,
                  extra=args.extra,
                  run_root=args.run_root,
                  sessions_root=args.sessions_root, start_timeout_s=args.start_timeout).start()
    try:
        stop.wait()
    finally:
        svc.close()
        bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
