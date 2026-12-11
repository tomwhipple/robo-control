"""Simulators on the lab server: the client side (docs/interfaces.md §7).

The lab server's simulator service (`python -m robo.labsim.service`, the unit `robo-labsim@robo`) starts a
robot's simulated stack on request, each in a bus namespace of its own, and lists what it runs on
`<ns>/lab/simulators`. This module asks it, over the lab bus of the environment (ROBO_NS, ROBO_ZENOH_*):

    with labsim.Client() as lab:
        lab.service()                  # the service's announcement, or None when none answers
        sim = lab.start("rover")       # blocks until the stack is up; raises LabSimError when refused
        lab.stop(sim.id)

The CLI is `python -m robo.labsim list|start ROBOT|stop ID|env ID`.
"""
from __future__ import annotations

import getpass
import socket
import threading
import time
from dataclasses import dataclass, field

import robo_v1_pb2 as pb
from robo import bus as robo_bus

ANNOUNCE = "simulators"            # <ns>/lab/simulators: LabSimulators, every 1 s and on each change
REQUEST = "simulators/request"     # <ns>/lab/simulators/request: a LabSimRequest query, one LabSimReply
ANNOUNCE_PERIOD_S = 1.0
ABSENT_AFTER_S = 3.0               # no announcement for this long: no service
DEFAULT_WAIT_S = 4.0               # to scout and link to the lab server, then hear one announcement
START_TIMEOUT_S = 240.0            # the service builds the robot (`make robo-control`) before it starts it
STOP_TIMEOUT_S = 40.0

STATES = {pb.LAB_SIM_STARTING: "starting", pb.LAB_SIM_RUNNING: "running", pb.LAB_SIM_STOPPING: "stopping"}


class LabSimError(RuntimeError):
    """The service refused or failed a request; the message is for the operator."""


class NoService(LabSimError):
    """No simulator service answered on this bus."""


@dataclass
class Simulator:
    id: str
    robot_id: str
    name: str
    namespace: str
    endpoints: list[str]
    state: str                    # "starting", "running", "stopping"
    host: str
    started_ns: int
    description_commit: str = ""
    run_dir: str = ""
    sessions_dir: str = ""
    requester: str = ""
    simulated: bool = True
    no_render: bool = False       # started without rendering: its twin makes no camera pictures

    @classmethod
    def from_pb(cls, m: pb.LabSimulator) -> "Simulator":
        return cls(id=m.id, robot_id=m.robot_id, name=m.name, namespace=m.namespace, endpoints=list(m.endpoints),
                   state=STATES.get(m.state, "unknown"), host=m.host, started_ns=m.started_ns,
                   description_commit=m.description_commit, run_dir=m.run_dir, sessions_dir=m.sessions_dir,
                   requester=m.requester, simulated=m.simulated, no_render=m.no_render)

    def bus_env(self) -> dict[str, str]:
        """The bus environment of a console window on this simulator (docs/interfaces.md §1, "How a console
        window reaches its robot"): its namespace, scouting off, its adapter's endpoints. Every other
        ROBO_ZENOH_* of the opening process is dropped."""
        env = {"ROBO_NS": self.namespace, "ROBO_ZENOH_SCOUTING": "0", "ROBO_ZENOH_CONNECT": ",".join(self.endpoints)}
        if self.no_render:      # the window says why its camera panes are empty (robo/console/camera_why.py)
            env["ROBO_SIM_NO_RENDER"] = "1"
        return env

    def as_dict(self) -> dict:
        return dict(self.__dict__)


@dataclass
class Service:
    host: str
    pid: int
    max_running: int
    robots: list[str]
    simulators: list[Simulator] = field(default_factory=list)

    @classmethod
    def from_pb(cls, m: pb.LabSimulators) -> "Service":
        return cls(host=m.host, pid=m.pid, max_running=m.max_running, robots=list(m.robots),
                   simulators=[Simulator.from_pb(s) for s in m.simulators])

    def as_dict(self) -> dict:
        return {"host": self.host, "pid": self.pid, "max_running": self.max_running, "robots": self.robots,
                "simulators": [s.as_dict() for s in self.simulators]}


def default_requester() -> str:
    try:
        user = getpass.getuser()
    except Exception:
        user = "?"
    return f"{user}@{socket.gethostname()}"


class Client:
    """A bus session on the lab namespace that listens for the service and sends it requests.

    `bus` defaults to a new robo.bus.Bus() with the environment's settings, closed with the client."""

    def __init__(self, bus: robo_bus.Bus | None = None, requester: str | None = None) -> None:
        self._own = bus is None
        self.bus = bus or robo_bus.Bus()
        self.requester = requester or default_requester()
        self._cond = threading.Condition()
        self._latest: pb.LabSimulators | None = None
        self._latest_rx = 0.0      # time.monotonic() it arrived
        self._count = 0
        self.bus.subscribe(robo_bus.lab_key(ANNOUNCE), self._on_announce, pb.LabSimulators)

    def _on_announce(self, _key: str, m: pb.LabSimulators) -> None:
        with self._cond:
            self._latest = m
            self._latest_rx = time.monotonic()
            self._count += 1
            self._cond.notify_all()

    def service(self, timeout_s: float = DEFAULT_WAIT_S, fresh: bool = False) -> Service | None:
        """The service's latest announcement, waiting up to timeout_s for one (fresh: for one sent after this
        call), or None when none came or the latest is more than ABSENT_AFTER_S old (the service is gone).
        timeout_s=0 never waits: what a dialog calls on each refresh."""
        with self._cond:
            seen = self._count
            self._cond.wait_for(lambda: self._count > (seen if fresh else 0) and self._current(), timeout_s)
            if not self._current() or (fresh and self._count == seen):
                return None
            return Service.from_pb(self._latest)

    def _current(self) -> bool:
        return self._latest is not None and time.monotonic() - self._latest_rx <= ABSENT_AFTER_S

    def list(self, timeout_s: float = DEFAULT_WAIT_S) -> list[Simulator]:
        """The service's simulators. Raises NoService when none answers."""
        svc = self.service(timeout_s)
        if svc is None:
            raise NoService(f"no lab simulator service on namespace {robo_bus.namespace()}")
        return svc.simulators

    def _ask(self, req: pb.LabSimRequest, timeout_s: float, wait_s: float) -> Simulator:
        if self.service(wait_s) is None:  # its announcement is the sign the bus has linked to it
            raise NoService(f"no lab simulator service on namespace {robo_bus.namespace()}")
        req.requester = req.requester or self.requester
        reply = self.bus.request(robo_bus.lab_key(REQUEST), req, pb.LabSimReply, timeout_s)
        if reply is None:
            raise LabSimError(f"the lab simulator service did not answer within {timeout_s:g} s")
        if not reply.ok:
            raise LabSimError(reply.error or "refused")
        return Simulator.from_pb(reply.simulator)

    def start(self, robot_id: str, timeout_s: float = START_TIMEOUT_S, wait_s: float = DEFAULT_WAIT_S) -> Simulator:
        """Start a simulator of robot_id on the lab server; returns it once its adapter answers."""
        return self._ask(pb.LabSimRequest(action=pb.LabSimRequest.START, robot_id=robot_id), timeout_s, wait_s)

    def stop(self, sim_id: str, timeout_s: float = STOP_TIMEOUT_S, wait_s: float = DEFAULT_WAIT_S) -> Simulator:
        """Stop a simulator; returns it once its processes are gone."""
        return self._ask(pb.LabSimRequest(action=pb.LabSimRequest.STOP, id=sim_id), timeout_s, wait_s)

    def close(self) -> None:
        if self._own:
            self.bus.close()

    def __enter__(self) -> "Client":
        return self

    def __exit__(self, *exc) -> None:
        self.close()
