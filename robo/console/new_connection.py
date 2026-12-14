"""New Connection: everything this machine could attach a console window to, and opening it.

A console window is one connection for its whole life. Choosing what to connect to happens here, and the
choice opens in a new window in a new process; the window the dialog was opened from keeps its robot.

What is listed, refreshed while the dialog is open:

- robots on the network: a listen-only Zenoh session with multicast scouting on, subscribed to
  `*/robot/*/info`, separate from the session the window drives with. It never publishes;
- running simulators: the launcher's records (robo/registry.py);
- new simulators: robots in robots.json whose description has a `launch.sim` recipe;
- the lab server's simulators: the latest announcement of the lab simulator service (robo/labsim) in this
  console's namespace, heard on the discovery session, and one item per robot it can start. The service is
  found by multicast, and also through the lab server's endpoint when one is configured (ROBO_LAB_SERVER,
  else this machine's saved "Lab server" setting: `lab_server_setting`);
- other: a host typed by hand, and the hosts opened that way before.
"""
from __future__ import annotations

import datetime as dt
import getpass
import itertools
import json
import os
import re
import socket
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Mapping, Protocol, Sequence

from PyQt6.QtCore import QEvent, QObject, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QFont, QKeySequence, QShortcut
from PyQt6.QtWidgets import (QAbstractItemView, QApplication, QComboBox, QDialog, QFormLayout, QHBoxLayout,
                             QHeaderView, QLabel, QLineEdit, QMenu, QMessageBox, QPushButton, QTreeWidget,
                             QTreeWidgetItem, QVBoxLayout, QWidget)

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import labsim, launch, registry
from robo.console import camera_why, theme
from robo.console.camera_why import left_out_env, no_render_env
from robo.console.settings import Settings, config_dir
from robo.endpoints import ROBO_DEFAULT_PORT, robot_endpoint
from robo.robots import KnownRobot, known_robots

ROBOTS, SIMS, NEW_SIM, LAB, OTHER = "robots", "sims", "new_sim", "lab", "other"
GROUPS = {ROBOTS: "ROBOTS ON THE NETWORK", SIMS: "RUNNING SIMULATORS", NEW_SIM: "NEW SIMULATOR",
          LAB: "LAB SERVER", OTHER: "OTHER"}
LAB_NEW = "labnew:"         # key prefix of the "+ New simulator on the lab server" items
LAB_SETTING = "labsetting:"  # the lab server setting, listed when it is not valid
OTHER_KEY = "other:host"
INFO_STALE_S = 6.0          # an adapter publishes Info every 2 s
SEARCHING_S = 4.0           # "searching…" until then, "none found" after
RECENT_FILE = "recent-hosts.json"
RECENT_MAX = 6


# -- what can be opened --------------------------------------------------------------------------------
@dataclass
class Discovered:
    """A robot heard on the network: its latest Info."""
    namespace: str
    robot_id: str
    kind: str = ""
    hostname: str = ""
    endpoints: list[str] = field(default_factory=list)
    simulated: bool = False


@dataclass
class Launch:
    """A process to start: a console window (`robo.console`) or the launcher (`robo.launch --sim`)."""
    argv: list[str]
    env: dict[str, str]
    cwd: Path
    launcher: bool
    label: str              # what is being opened, for the operator


@dataclass
class Entry:
    group: str
    key: str
    title: str
    where: str = ""
    note: str = ""
    why_not: str = ""       # set: not attachable, and why
    why_short: str = ""     # the same, for the list
    launch: Launch | None = None
    robot_id: str = ""      # OTHER entries: the description to use
    host: str = ""
    tip: str = ""           # more, for the tooltip
    lab_sim: labsim.Simulator | None = None    # a simulator on the lab server
    lab_robot: str = ""     # "+ New simulator on the lab server": the robot to start there

    def why_text(self) -> str:
        if self.key == LAB_SETTING:
            return self.why_not
        return f"{'Cannot start' if self.key.startswith(LAB_NEW) else 'Not attachable'}: {self.why_not}"


def child_env(base: Mapping[str, str], namespace: str, **robo: str) -> dict[str, str]:
    """`base` with its bus settings replaced: ROBO_NS and the ROBO_ZENOH_* given, nothing else of the bus
    inherited. Other variables (ROBO_CONFIG_DIR, ROBO_ROBOT_PATH_*, the display) pass through."""
    env = {k: v for k, v in base.items()
           if not k.startswith("ROBO_ZENOH_") and k not in ("ROBO_NS", camera_why.NO_RENDER_ENV, camera_why.LEFT_OUT_ENV)}
    env["ROBO_NS"] = namespace
    env.update(robo)
    return launch.stack_env(env)


def console_launch(robot_id: str, description: Path | str, label: str, env: dict[str, str]) -> Launch:
    return Launch([sys.executable, "-m", "robo.console", "--robot", robot_id, "--description", str(description)],
                  env, launch.CHECKOUT, False, label)


def robot_launch(d: Discovered, robot: KnownRobot, base: Mapping[str, str]) -> Launch:
    """A robot found by multicast is reached the same way: scouting on, no endpoint."""
    return console_launch(d.robot_id, robot.description, f"{robot.name} on {d.hostname or 'the network'}",
                          child_env(base, d.namespace, ROBO_ZENOH_SCOUTING="1"))


def sim_launch(rec: registry.SimRecord, base: Mapping[str, str]) -> Launch:
    """The simulator's own bus: its namespace and endpoint, scouting off, like every process of its stack."""
    return console_launch(rec.robot_id, rec.description, f"the {rec.name} simulator",
                          child_env(base, rec.namespace, ROBO_ZENOH_SCOUTING="0", ROBO_ZENOH_CONNECT=rec.endpoint,
                                    ROBO_ZENOH_LISTEN="tcp/127.0.0.1:0", **no_render_env(rec.no_render),
                                    **left_out_env(rec.left_out)))


def lab_launch(sim: labsim.Simulator, robot: KnownRobot, base: Mapping[str, str]) -> Launch:
    """A simulator on the lab server: the bus environment it gives (its namespace, scouting off, its endpoints),
    as for a simulator of this machine. Closing the window leaves the simulator running."""
    env = sim.bus_env()
    return console_launch(sim.robot_id, robot.description, f"the {robot.name} simulator on {sim.host}",
                          child_env(base, env.pop("ROBO_NS"), **env))


def host_launch(endpoint: str, robot: KnownRobot, namespace: str, base: Mapping[str, str]) -> Launch:
    return console_launch(robot.id, robot.description, f"{robot.name} at {endpoint}",
                          child_env(base, namespace, ROBO_ZENOH_SCOUTING="0", ROBO_ZENOH_CONNECT=endpoint))


def new_sim_launch(robot: KnownRobot, namespace: str, base: Mapping[str, str],
                   extra: Sequence[str] = ()) -> Launch:
    """The launcher builds if stale, starts the stack and its own console, and stops the stack when that
    console closes."""
    return Launch([sys.executable, "-m", "robo.launch", "--robot", robot.id, "--sim", *extra],
                  child_env(base, namespace), launch.CHECKOUT, True, f"a new {robot.name} simulator")


def _windows_note(consoles: list[registry.ConsoleRecord], this_pid: int,
                  match: Callable[[registry.ConsoleRecord], bool]) -> str:
    hits = [c for c in consoles if match(c)]
    here = any(c.pid == this_pid for c in hits)
    others = len(hits) - here
    parts = ["open in this window"] if here else []
    if others:
        parts.append("open in another window" if others == 1 else f"open in {others} other windows")
    return " · ".join(parts)


def _on_lab_sim(c: registry.ConsoleRecord, s: labsim.Simulator) -> bool:
    return c.namespace == s.namespace and bool(set(c.connect) & set(s.endpoints))


def stop_question(sim: labsim.Simulator, consoles: Sequence[registry.ConsoleRecord]) -> str:
    """What the dialog asks before it stops a lab simulator. The service does not say who is attached to one,
    so the count is of this machine's console windows (robo/registry.py), and says so."""
    n = sum(1 for c in consoles if _on_lab_sim(c, sim))
    here = ("No console window on this machine is attached to it; consoles on other machines may be." if n == 0
            else f"{n} console window{' is' if n == 1 else 's are'} attached to it on this machine; consoles "
                 f"on other machines may be too.")
    return (f"Stop {sim.id} on {sim.host}?\n\nA lab simulator is shared: stopping it stops it for every console "
            f"attached to it, on this machine and on any other.\n\n{here}")


def _robot_matches(c: registry.ConsoleRecord, d: Discovered) -> bool:
    if c.namespace != d.namespace or c.robot_id != d.robot_id:
        return False
    if c.hostname:
        return c.hostname == d.hostname
    return bool(set(c.connect) & set(d.endpoints)) or (not c.connect and c.scouting)


def _addresses(endpoints: Sequence[str]) -> str:
    return ", ".join(e.split("/", 1)[-1] for e in endpoints[:2]) + (" …" if len(endpoints) > 2 else "")


def build_entries(*, found: Sequence[Discovered], sims: Sequence[registry.SimRecord],
                  consoles: Sequence[registry.ConsoleRecord], known: Sequence[KnownRobot], namespace: str,
                  recent: Sequence[dict], base_env: Mapping[str, str], launcher_extra: Sequence[str] = (),
                  this_pid: int | None = None, lab: labsim.Service | None = None,
                  lab_absent: tuple[str, str] = ("no lab simulator service answers", "no lab server"),
                  lab_setting: "LabServerSetting | None" = None) -> list[Entry]:
    """Every entry of the dialog, group by group. `lab`: the lab service's latest announcement in this
    console's namespace, or None, and then `lab_absent` says why (long, short). `lab_setting`: the lab server
    setting, listed first in its group when it is not valid."""
    this_pid = os.getpid() if this_pid is None else this_pid
    consoles = list(consoles)
    by_id = {r.id: r for r in known}
    out: list[Entry] = []
    lab_namespaces = {s.namespace for s in lab.simulators} if lab is not None else set()
    found = [d for d in found if d.namespace not in lab_namespaces]   # listed once: in the lab group

    def foreign(ns: str) -> tuple[str, str]:
        if ns == namespace:
            return "", ""
        return (f"it is in bus namespace '{ns}' and this console works in '{namespace}' (a console from a "
                f"development checkout cannot command what the main checkout drives, and the reverse)",
                f"other namespace: {ns}")

    for d in sorted(found, key=lambda d: (d.namespace != namespace, d.robot_id, d.hostname)):
        robot = by_id.get(d.robot_id)
        name = robot.name if robot and robot.present else d.robot_id
        why, short = foreign(d.namespace)
        if not why and robot is None:
            why, short = f"no description: '{d.robot_id}' is not in robots.json", "no description"
        elif not why and not robot.present:
            why, short = robot.problem, "no description"
        notes = [n for n in ("simulated" if d.simulated else "",
                             _windows_note(consoles, this_pid, lambda c, d=d: _robot_matches(c, d))) if n]
        where = " · ".join(x for x in (d.hostname or "unknown host", _addresses(d.endpoints)) if x)
        out.append(Entry(ROBOTS, f"robot:{d.namespace}/{d.robot_id}@{d.hostname}",
                         f"{name}  ·  {d.robot_id}" + (f", {d.kind}" if d.kind else ""), where, " · ".join(notes),
                         why, short, None if why else robot_launch(d, robot, base_env)))

    for s in sorted(sims, key=lambda s: (s.namespace != namespace, s.started)):
        why, short = foreign(s.namespace)
        if not why and not Path(s.description).exists():
            why, short = f"no description at {s.description}", "no description"
        windows = _windows_note(consoles, this_pid,
                                lambda c, s=s: c.namespace == s.namespace and s.endpoint in c.connect)
        started = dt.datetime.fromtimestamp(s.started).strftime("%H:%M")
        out.append(Entry(SIMS, f"sim:{s.pid}", f"{s.name} simulator  ·  {s.robot_id}",
                         f"this machine · {s.endpoint.split('/', 1)[-1]}",
                         f"started {started} · {windows or 'no window attached'}", why, short,
                         None if why else sim_launch(s, base_env)))

    for r in known:
        if r.present and r.has_sim:
            out.append(Entry(NEW_SIM, f"new:{r.id}", f"+ New simulator: {r.name}", "this machine",
                             "starts a stack with its own window",
                             launch=new_sim_launch(r, namespace, base_env, launcher_extra)))

    if lab_setting is not None and lab_setting.error:
        out.append(Entry(LAB, LAB_SETTING, "Lab server setting not valid", lab_setting.text, "", lab_setting.error,
                         "not valid", tip=f"from {lab_setting.source}; the lab server is looked for by multicast only"))
    out += _lab_entries(lab, lab_absent, by_id, consoles, this_pid, base_env)

    for item in recent:
        host, rid = str(item.get("host", "")), str(item.get("robot", ""))
        robot = by_id.get(rid)
        try:
            endpoint = robot_endpoint(host)
        except ValueError:
            continue
        if not endpoint:
            continue
        why = "" if robot and robot.present else (robot.problem if robot else f"'{rid}' is not in robots.json")
        out.append(Entry(OTHER, f"recent:{host}|{rid}", host, endpoint, f"{robot.name if robot else rid} · recent",
                         why, "no description" if why else "",
                         None if why else host_launch(endpoint, robot, namespace, base_env), rid, host))
    out.append(Entry(OTHER, OTHER_KEY, "Other host…", "type a host or endpoint below"))
    return out


def _lab_entries(lab: labsim.Service | None, absent: tuple[str, str], by_id: Mapping[str, KnownRobot],
                 consoles: list[registry.ConsoleRecord], this_pid: int, base_env: Mapping[str, str]) -> list[Entry]:
    """The lab server's simulators, then one "+ New simulator on the lab server" item per robot it can start.
    Their namespaces are the service's own (`<ns>_labsim<k>`): the own-namespace rule is the service's."""
    if lab is None:
        return [Entry(LAB, LAB_NEW, "+ New simulator on the lab server", "", "", absent[0], absent[1])]
    out: list[Entry] = []
    for s in lab.simulators:
        robot = by_id.get(s.robot_id)
        name = robot.name if robot is not None and robot.present else (s.name or s.robot_id)
        by = f"by {s.requester}" if s.requester else "by ?"
        if s.state != "running":
            why, short = f"it is {s.state} on the lab server; it opens once it runs", f"{s.state} · {by}"
        elif robot is None:
            why, short = f"no description: '{s.robot_id}' is not in robots.json", "no description"
        elif not robot.present:
            why, short = robot.problem, "no description"
        elif not s.endpoints:
            why, short = "the lab server gives no endpoint for it", "no endpoint"
        else:
            why, short = "", ""
        windows = _windows_note(consoles, this_pid, lambda c, s=s: _on_lab_sim(c, s))
        started = dt.datetime.fromtimestamp(s.started_ns / 1e9).strftime("%H:%M") if s.started_ns else "?"
        where = _addresses(s.endpoints[:1]) + (" …" if len(s.endpoints) > 1 else "")
        out.append(Entry(LAB, f"lab:{s.id}", f"{name} (simulated on {s.host}) — {s.id}", where or "no endpoint yet",
                         " · ".join(x for x in (f"{s.state} · {by}", windows) if x), why, short,
                         None if why else lab_launch(s, robot, base_env),
                         tip=(f"{s.id} on {s.host}, bus namespace {s.namespace}, started {started} {by}"
                              + (f"\nendpoints: {', '.join(s.endpoints)}" if s.endpoints else "")),
                         lab_sim=s))
    full = len(lab.simulators) >= lab.max_running
    for rid in lab.robots:
        robot = by_id.get(rid)
        name = robot.name if robot is not None and robot.present else rid
        if full:
            why, short = (f"the lab server already runs {len(lab.simulators)} simulators (at most "
                          f"{lab.max_running}); stop one first"), "lab server full"
        elif robot is None or not robot.present:
            why = (robot.problem if robot is not None else f"'{rid}' is not in robots.json") \
                + ": no console here could open it"
            short = "no description"
        else:
            why, short = "", ""
        out.append(Entry(LAB, f"{LAB_NEW}{rid}", f"+ New simulator on the lab server: {name}", lab.host,
                         "starts there, then opens a window on it", why, short, lab_robot=rid))
    if not lab.robots:
        out.append(Entry(LAB, LAB_NEW, "+ New simulator on the lab server", lab.host, "",
                         "the lab server lists no robot it can simulate", "nothing to start"))
    return out


# -- recent hosts --------------------------------------------------------------------------------------
def recent_hosts(base: Path | None = None) -> list[dict]:
    try:
        data = json.loads(((base or config_dir()) / RECENT_FILE).read_text())
    except (OSError, ValueError):
        return []
    return [d for d in data if isinstance(d, dict)][:RECENT_MAX] if isinstance(data, list) else []


def remember_host(host: str, robot_id: str, base: Path | None = None) -> None:
    items = [{"host": host, "robot": robot_id}] + [d for d in recent_hosts(base)
                                                   if (d.get("host"), d.get("robot")) != (host, robot_id)]
    d = base or config_dir()
    try:
        d.mkdir(parents=True, exist_ok=True)
        tmp = d / f".{RECENT_FILE}.{uuid.uuid4().hex[:8]}"
        tmp.write_text(json.dumps(items[:RECENT_MAX], indent=1))
        os.replace(tmp, d / RECENT_FILE)
    except OSError:
        pass


# -- the lab server's endpoint -------------------------------------------------------------------------
LAB_SERVER_ENV = "ROBO_LAB_SERVER"
LAB_SERVER_KEY = "lab_server"       # in this machine's settings (Settings.machine())
LAB_SERVER_EXAMPLE = "tcp/192.168.2.5:7449,tcp/192.168.2.5:7450"   # the simulator and session services
_TCP_HOST_PORT = re.compile(r"tcp/(\[[^\]]*\]|[^:/\[\]]+):([^:/]*)")


def parse_lab_server(text: str) -> list[str]:
    """The endpoints of a lab server setting: `tcp/host:port`, comma-separated; empty: none (multicast only).
    Raises ValueError with a message for the operator."""
    if not text.strip():
        return []
    out: list[str] = []
    for item in (x.strip() for x in text.split(",")):
        if not item:
            raise ValueError("an empty item between commas")
        if not _TCP_HOST_PORT.fullmatch(item):
            raise ValueError(f"'{item}' is not tcp/host:port")
        try:
            endpoint = robot_endpoint(item)
        except ValueError as err:
            raise ValueError(f"'{item}': {err}") from None
        if endpoint not in out:
            out.append(endpoint)
    return out


@dataclass(frozen=True)
class LabServerSetting:
    """Where New Connection and the History tab also look for the lab server: ROBO_LAB_SERVER when it is set
    (even empty), else this machine's saved setting. No endpoints: New Connection looks by multicast scouting only,
    History on its window's bus."""
    text: str = ""
    source: str = ""                  # "ROBO_LAB_SERVER" or "the saved setting"; "" when there is none
    endpoints: tuple[str, ...] = ()
    error: str = ""                   # not valid: why (and no endpoints)

    @property
    def short_source(self) -> str:
        return LAB_SERVER_ENV if self.source == LAB_SERVER_ENV else "saved setting"


def lab_server_setting(env: Mapping[str, str] | None = None, config_base: Path | None = None) -> LabServerSetting:
    env = os.environ if env is None else env
    if LAB_SERVER_ENV in env:
        text, source = env[LAB_SERVER_ENV], LAB_SERVER_ENV
    else:
        text = str(Settings.machine(config_base).get(LAB_SERVER_KEY) or "")
        source = "the saved setting" if text else ""
    try:
        endpoints = parse_lab_server(text)
    except ValueError as err:
        where = LAB_SERVER_ENV if source == LAB_SERVER_ENV else "The saved Lab server setting"
        return LabServerSetting(text, source, (), f"{where} is not valid: {err}. Give tcp/host:port, "
                                                  f"comma-separated ({LAB_SERVER_EXAMPLE}).")
    return LabServerSetting(text, source, tuple(endpoints))


def _link_addresses(endpoint: str) -> set[str]:
    """The `tcp/<address>:<port>` a Zenoh link to endpoint shows as its destination (a host name resolved)."""
    m = _TCP_HOST_PORT.fullmatch(endpoint)
    if not m:
        return set()
    host, port = m.group(1).strip("[]"), m.group(2)
    try:
        infos = socket.getaddrinfo(host, int(port), type=socket.SOCK_STREAM)
    except (OSError, ValueError):
        return set()
    return {f"tcp/[{i[4][0]}]:{port}" if i[0] == socket.AF_INET6 else f"tcp/{i[4][0]}:{port}" for i in infos}


class QuerySession:
    """A Zenoh session that only asks: peer mode, listening on nothing, connected to `connect`, multicast scouting
    as `scouting`; `bus` (a QueryBus) sends its queries and declares its subscribers, never a publisher. The
    discovery session is one, and so is the History tab's session for the lab server's sessions.

    open() blocks (zenoh.open takes about half a second; a peer's open does not wait for its connect endpoints,
    and Zenoh keeps retrying one that does not answer): call it off the GUI thread. close() returns at once and
    closes on a thread of its own, since closing a session still trying an unreachable endpoint can take
    seconds."""

    def __init__(self, connect: Sequence[str], scouting: bool) -> None:
        self.connect, self.scouting = list(dict.fromkeys(connect)), scouting
        self.session = None
        self.bus: QueryBus | None = None
        self._addrs: dict[str, set[str]] = {}

    def config(self):
        import zenoh
        cfg = zenoh.Config()
        cfg.insert_json5("mode", '"peer"')
        cfg.insert_json5("listen/endpoints", "[]")
        if self.connect:
            cfg.insert_json5("connect/endpoints", json.dumps(self.connect))
        cfg.insert_json5("scouting/multicast/enabled", "true" if self.scouting else "false")
        return cfg

    def open(self) -> "QuerySession":
        import zenoh
        self._addrs = {ep: _link_addresses(ep) for ep in self.connect}     # may ask DNS: on this thread
        self.session = zenoh.open(self.config())
        self.bus = QueryBus(self.session)
        return self

    def links(self, endpoints: Sequence[str] | None = None) -> list[str]:
        """Those of `endpoints` (default: every connect endpoint) this session has a link to."""
        session = self.session
        if session is None:
            return []
        try:
            dst = {str(link.dst) for link in session.info.links()}
        except Exception:
            return []
        return [ep for ep in (self.connect if endpoints is None else endpoints) if self._addrs.get(ep, set()) & dst]

    def close(self) -> None:
        session, self.session = self.session, None
        if session is not None:
            threading.Thread(target=_close_quietly, args=(session,), name="query-session-close", daemon=True).start()


# -- discovery -----------------------------------------------------------------------------------------
class Discovery:
    """Robots on the network, from their Info. Its own Zenoh session: peer mode, multicast scouting on,
    listening on nothing, subscribed to `*/robot/*/info` in every namespace. It never declares a publisher.

    The same session carries `lab`, a robo.labsim.Client in this process's namespace (ROBO_NS): it subscribes to
    the lab service's announcements and sends it queries (start, stop), still without a publisher. With a lab
    server endpoint (`lab_server`) the session also connects there, so the service is found where multicast
    does not reach; `lab_links()` says which of those endpoints it has a link to.

    The session opens on a thread and closes on one: zenoh.open takes about half a second, and closing a
    session still trying an unreachable endpoint can take seconds. A peer's open does not wait for its connect
    endpoints (eclipse-zenoh 1.10.2: a refused or an unroutable one opens in ~0.5 s, and Zenoh keeps retrying
    it, so a lab server that comes up later is linked to).
    ROBO_DISCOVERY=0 turns it off (the tests do: they reach fake adapters by `connect` instead of multicast);
    ROBO_DISCOVERY_SCOUTING=0 turns its multicast scouting off, leaving the configured endpoints.
    """

    KEY = "*/robot/*/info"

    def __init__(self, *, connect: Sequence[str] = (), scouting: bool | None = None, enabled: bool | None = None,
                 clock: Callable[[], float] = time.monotonic, lab_server: LabServerSetting | None = None) -> None:
        self._connect, self._clock = list(connect), clock
        self.scouting = os.environ.get("ROBO_DISCOVERY_SCOUTING", "1") != "0" if scouting is None else scouting
        self.lab_server = lab_server or LabServerSetting()
        self.enabled = os.environ.get("ROBO_DISCOVERY", "1") != "0" if enabled is None else enabled
        self._lock = threading.Lock()
        self._seen: dict[tuple[str, str, str], tuple[float, Discovered]] = {}
        self._query: QuerySession | None = None
        self._closed = False
        self.lab: labsim.Client | None = None
        self.lab_namespace = busmod.namespace()
        self.started_at: float | None = None
        self.error = "" if self.enabled else "multicast discovery is off (ROBO_DISCOVERY=0)"

    def start(self) -> "Discovery":
        self.started_at = self._clock()
        if not self.enabled:
            return self
        threading.Thread(target=self._open, name="discovery-open", daemon=True).start()
        return self

    def reconfigured(self, lab_server: LabServerSetting) -> "Discovery":
        """A discovery like this one with another lab server setting (not started)."""
        return Discovery(connect=self._connect, scouting=self.scouting, enabled=self.enabled, clock=self._clock,
                         lab_server=lab_server)

    def _query_session(self) -> QuerySession:
        return QuerySession([*self._connect, *self.lab_server.endpoints], self.scouting)

    def _config(self):
        return self._query_session().config()

    def _open(self) -> None:
        try:
            query = self._query_session().open()
        except Exception as err:
            self.error = f"discovery failed: {type(err).__name__}: {err}"
            return
        try:
            query.session.declare_subscriber(self.KEY, self._on_sample)
            lab = labsim.Client(query.bus, requester=lab_requester())
        except Exception as err:
            query.close()
            self.error = f"discovery failed: {type(err).__name__}: {err}"
            return
        with self._lock:
            closed = self._closed
            if not closed:
                self._query, self.lab = query, lab
        if closed:
            query.close()

    def lab_links(self) -> list[str]:
        """The lab server endpoints this session has a link to."""
        with self._lock:
            query = self._query
        return query.links(self.lab_server.endpoints) if query is not None else []

    def _on_sample(self, sample) -> None:
        parts = str(sample.key_expr).split("/")
        if len(parts) != 4 or parts[1] != "robot":
            return
        info = pb.Info()
        try:
            info.ParseFromString(sample.payload.to_bytes())
        except Exception:
            return
        d = Discovered(parts[0], parts[2], info.kind, info.hostname, list(info.endpoints), info.simulated)
        with self._lock:
            self._seen[(d.namespace, d.robot_id, d.hostname)] = (self._clock(), d)

    def robots(self) -> list[Discovered]:
        now = self._clock()
        with self._lock:
            for k in [k for k, (t, _) in self._seen.items() if now - t > INFO_STALE_S]:
                del self._seen[k]
            return [d for _, d in self._seen.values()]

    @property
    def searching(self) -> bool:
        return not self.error and (self.started_at is None or self._clock() - self.started_at < SEARCHING_S)

    def close(self) -> None:
        with self._lock:
            self._closed = True
            query, self._query, self.lab = self._query, None, None
        if query is not None:
            query.close()


def _close_quietly(session) -> None:
    try:
        session.close()
    except Exception:
        pass


def lab_requester() -> str:
    """Who asks the lab server, as its list shows it: `<user>@<host> console`."""
    try:
        user = getpass.getuser()
    except Exception:
        user = "?"
    return f"{user}@{socket.gethostname().split('.')[0]} console"


class QueryBus:
    """What labsim.Client and labsessions.Client use of a robo.bus.Bus (subscribe, request), over a
    QuerySession: a Bus of its own would listen on an endpoint, which a query session must not. It declares
    subscribers and sends queries, never a publisher. Its QuerySession closes the Zenoh session."""

    def __init__(self, session) -> None:
        self._session = session
        self._handles: list = []

    def subscribe(self, key_expr: str, callback: Callable[[str, object], None], cls: type) -> None:
        def on_sample(sample) -> None:
            msg = cls()
            try:
                msg.ParseFromString(sample.payload.to_bytes())
            except Exception:
                return
            callback(str(sample.key_expr), msg)

        self._handles.append(self._session.declare_subscriber(key_expr, on_sample))

    def request(self, key: str, msg, reply_cls: type, timeout_s: float):
        if not msg.header.source_time_ns:
            msg.header.CopyFrom(pb.Header(source_time_ns=busmod.now_ns(), synced=busmod.clock_synced()))
        for r in self._session.get(key, payload=msg.SerializeToString(), timeout=timeout_s):
            if r.ok is None:
                continue
            out = reply_cls()
            try:
                out.ParseFromString(r.ok.payload.to_bytes())
            except Exception:
                continue
            return out
        return None

    def close(self) -> None:
        pass


class _LabRelay(QObject):
    """Carries a lab request's result from its worker thread to the GUI thread (a queued signal). One for the
    process, never deleted, so a worker that finishes after its dialog closed emits into nothing."""

    done = pyqtSignal(int, object)      # token, the Simulator or the LabSimError


_relay: _LabRelay | None = None
_tokens = itertools.count(1)


def lab_relay() -> _LabRelay:
    """Created on first use, which is on the GUI thread (a dialog's constructor)."""
    global _relay
    if _relay is None:
        _relay = _LabRelay()
    return _relay


@dataclass
class Snapshot:
    found: list[Discovered] = field(default_factory=list)
    sims: list[registry.SimRecord] = field(default_factory=list)
    consoles: list[registry.ConsoleRecord] = field(default_factory=list)
    searching: bool = True
    discovery_error: str = ""
    scouting: bool = True
    lab_server: LabServerSetting = field(default_factory=LabServerSetting)
    lab_links: list[str] = field(default_factory=list)     # lab server endpoints the discovery has a link to


class Sources:
    """Discovery and the registry, read on a thread once a second so the GUI thread never waits on them.

    With a Discovery of this module, the lab server setting is read on that thread too (`env`, default the
    process environment, and this machine's saved setting in config_base): when it changes, the discovery is
    replaced by one with the new setting, opened and the old one closed on threads of their own."""

    def __init__(self, discovery: Discovery | None = None, *, config_base: Path | None = None,
                 period_s: float = 1.0, env: Mapping[str, str] | None = None) -> None:
        self.discovery = discovery if discovery is not None else Discovery()
        self.config_base = config_base
        self._env = env
        self._watch = isinstance(self.discovery, Discovery)
        self._period = period_s
        self._snap = Snapshot()
        self._stop = threading.Event()
        self._swap = threading.Lock()       # a replaced discovery is never left open by close()
        self._thread = threading.Thread(target=self._run, name="new-connection-sources", daemon=True)

    def lab_setting(self) -> LabServerSetting:
        return lab_server_setting(self._env, self.config_base)

    def start(self) -> "Sources":
        if self._watch:
            self.discovery.lab_server = self.lab_setting()
            self._snap = Snapshot(scouting=self.discovery.scouting, lab_server=self.discovery.lab_server)
        self.discovery.start()
        self._thread.start()
        return self

    def refresh(self) -> Snapshot:
        disc = self.discovery
        if self._watch:
            setting = self.lab_setting()
            if setting != disc.lab_server:
                with self._swap:
                    if self._stop.is_set():
                        return self._snap
                    old, disc = disc, disc.reconfigured(setting).start()
                    self.discovery = disc
                old.close()
        self._snap = Snapshot(disc.robots(), registry.running_sims(self.config_base),
                              registry.open_consoles(self.config_base), disc.searching, disc.error,
                              getattr(disc, "scouting", True), getattr(disc, "lab_server", LabServerSetting()),
                              disc.lab_links() if self._watch else [])
        return self._snap

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.refresh()
            except Exception:  # a registry file mid-write, a directory removed: next round
                pass
            self._stop.wait(self._period)

    def snapshot(self) -> Snapshot:
        return self._snap

    def close(self) -> None:
        with self._swap:
            self._stop.set()
            disc = self.discovery
        disc.close()


# -- starting a window ---------------------------------------------------------------------------------
class Child(Protocol):
    pid: int

    def poll(self) -> int | None: ...

    def output(self) -> str: ...


class Spawned:
    def __init__(self, proc: subprocess.Popen, log: Path) -> None:
        self.proc, self.log, self.pid = proc, log, proc.pid

    def poll(self) -> int | None:
        return self.proc.poll()

    def output(self, lines: int = 8) -> str:
        try:
            text = self.log.read_text(errors="replace")
        except OSError:
            return ""
        return "\n".join([line for line in text.splitlines() if line.strip()][-lines:])


def spawn(job: Launch) -> Spawned:
    """Start a process detached from this one (its own session), so closing this window does not close it.
    Its output goes to a log file in the temp directory, which is where a failure's reason comes from."""
    fd, log = tempfile.mkstemp(prefix="robo-launch-" if job.launcher else "robo-console-", suffix=".log")
    with os.fdopen(fd, "wb") as out:
        proc = subprocess.Popen(job.argv, env=job.env, cwd=job.cwd, stdin=subprocess.DEVNULL, stdout=out,
                                stderr=subprocess.STDOUT, start_new_session=True)
    threading.Thread(target=proc.wait, name="reap", daemon=True).start()
    return Spawned(proc, Path(log))


STARTING, OPEN, FAILED = "starting", "open", "failed"


class Opening(QObject):
    """A window being opened: done once the new console registers itself (robo/registry.py), failed if its
    process exits first. For a new simulator the console is the one the launcher starts."""

    changed = pyqtSignal()

    def __init__(self, job: Launch, child: Child, *, config_base: Path | None = None,
                 parent: QObject | None = None, poll_ms: int = 200) -> None:
        super().__init__(parent)
        self.job, self.child, self.config_base = job, child, config_base
        self.state = STARTING
        self.text = (f"Starting {job.label}: building if needed, then the stack…" if job.launcher
                     else f"Opening {job.label} in a new window…")
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.poll)
        self._timer.start(poll_ms)

    def poll(self) -> None:
        if self.state != STARTING:
            return
        consoles = registry.read(registry.CONSOLES, registry.ConsoleRecord, self.config_base)
        pid = self.child.pid
        if any((c.ppid if self.job.launcher else c.pid) == pid for c in consoles):
            self._finish(OPEN, f"{self.job.label[0].upper()}{self.job.label[1:]} is open in a new window")
            return
        code = self.child.poll()
        if code is not None:
            reason = self.child.output().strip() or f"it exited with code {code}"
            self._finish(FAILED, f"Could not open {self.job.label}: {reason}")
            return
        if self.job.launcher and any(s.pid == pid for s in registry.read(registry.SIMS, registry.SimRecord,
                                                                           self.config_base)):
            self._set(f"Starting {self.job.label}: the stack is running, opening its window…")

    def _set(self, text: str) -> None:
        if text != self.text:
            self.text = text
            self.changed.emit()

    def _finish(self, state: str, text: str) -> None:
        self._timer.stop()
        self.state, self.text = state, text
        self.changed.emit()


# -- the dialog ----------------------------------------------------------------------------------------
class NewConnectionDialog(QDialog):
    """Modeless: the window it was opened from keeps driving (its 20 Hz tick, STOP button and keys work
    while this is open). Opened from a window (`stop` given), Esc sends STOP to that window's robot and
    closes the dialog, and Space outside a text field sends STOP, as everywhere in the console; Cancel
    closes without stopping. Opened alone (no window yet), Esc cancels.

    Stopping a lab simulator asks first (`confirm`, given the question; the default is a message box whose
    default and Esc button is Cancel). While that question is up and the dialog was opened from a window, Esc
    sends STOP to the window's robot and answers Cancel (the dialog stays open), and Space sends STOP and
    presses nothing. Enter answers Cancel whichever button has the focus: only a click stops the simulator."""

    opened = pyqtSignal(object)      # the Opening, once its window is up
    handoff = pyqtSignal(object)     # an Opening still in progress when the dialog closed

    def __init__(self, parent: QWidget | None = None, *, sources: Sources | None = None,
                 spawner: Callable[[Launch], Child] = spawn, known: Sequence[KnownRobot] | None = None,
                 namespace: str | None = None, stop: Callable[[str], None] | None = None, robot_name: str = "",
                 base_env: Mapping[str, str] | None = None, launcher_extra: Sequence[str] = (),
                 config_base: Path | None = None, this_pid: int | None = None,
                 confirm: Callable[[str], bool] | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("New Connection")
        self.setModal(False)
        self.setWindowModality(Qt.WindowModality.NonModal)
        self.sources = (sources or Sources(config_base=config_base)).start()
        self.spawner = spawner
        self.confirm = confirm or self._confirm_stop
        self.confirm_box: QMessageBox | None = None      # the question, while it is up
        self.known = list(known) if known is not None else known_robots()
        self.namespace = namespace or busmod.namespace()
        self._stop = stop
        self.base_env = dict(os.environ if base_env is None else base_env)
        self.launcher_extra = list(launcher_extra)
        self.config_base = config_base
        self.this_pid = this_pid
        self.entries: dict[str, Entry] = {}
        self.opening: Opening | None = None
        self._groups: dict[str, QTreeWidgetItem] = {}
        self._keys: dict[str, list[str]] = {}
        self._finished = False
        self.lab_service: labsim.Service | None = None
        self._lab_pending: dict[int, tuple[str, str]] = {}     # token: (action, simulator id or robot id)
        self._lab_msg: tuple[str, str] | None = None           # (text, colour) of the latest lab request
        self._refreshing = False
        lab_relay().done.connect(self._lab_done)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(16, 14, 16, 12)
        lay.setSpacing(10)
        head = QLabel("Open a robot or simulator in a new console window."
                      + (f" This window stays on {robot_name}." if robot_name else ""))
        head.setWordWrap(True)
        head.setStyleSheet(f"color:{theme.TEXT}; font-size:14px; font-weight:600;")
        lay.addWidget(head)

        self.tree = QTreeWidget()
        self.tree.setColumnCount(3)
        self.tree.setHeaderLabels(["Robot", "Where", "Status"])
        self.tree.setRootIsDecorated(False)
        self.tree.setItemsExpandable(False)
        self.tree.setIndentation(14)
        self.tree.setUniformRowHeights(True)
        self.tree.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.tree.setAllColumnsShowFocus(True)
        hdr = self.tree.header()
        hdr.setStretchLastSection(True)
        hdr.setSectionResizeMode(0, QHeaderView.ResizeMode.Interactive)
        hdr.setSectionResizeMode(1, QHeaderView.ResizeMode.Interactive)
        self.tree.setColumnWidth(0, 290)
        self.tree.setColumnWidth(1, 250)
        self.tree.setStyleSheet(
            f"QTreeWidget {{ background:{theme.PANEL}; border:1px solid {theme.BORDER}; border-radius:6px; }}"
            f"QTreeWidget::item {{ padding:4px 4px; }}"
            f"QTreeWidget::item:selected {{ background:#24364f; color:{theme.TEXT}; }}")
        for g, title in GROUPS.items():
            item = QTreeWidgetItem([title])
            item.setFlags(Qt.ItemFlag.ItemIsEnabled)
            f = QFont(item.font(0))
            f.setBold(True)
            f.setPointSize(max(8, f.pointSize() - 2))
            f.setLetterSpacing(QFont.SpacingType.AbsoluteSpacing, 1.0)
            item.setFont(0, f)
            item.setForeground(0, theme.qc(theme.MUTED))
            self.tree.addTopLevelItem(item)
            item.setFirstColumnSpanned(True)
            item.setExpanded(True)
            self._groups[g] = item
            self._keys[g] = []
        self.tree.currentItemChanged.connect(self._on_current_item)
        self.tree.itemDoubleClicked.connect(self._on_item_double_clicked)
        self.tree.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
        self.tree.customContextMenuRequested.connect(self._context_menu)
        lay.addWidget(self.tree, 1)

        other = QWidget()
        form = QFormLayout(other)
        form.setContentsMargins(0, 0, 0, 0)
        form.setVerticalSpacing(6)
        form.setLabelAlignment(Qt.AlignmentFlag.AlignRight)
        self.host = QLineEdit()
        self.host.setPlaceholderText(f"rover.local, 192.168.2.31, host:{ROBO_DEFAULT_PORT} or tcp/host:port")
        self.host.setClearButtonEnabled(True)
        self.host.textEdited.connect(self._host_edited)
        self.robot_pick = QComboBox()
        for r in self.known:
            if r.present:
                self.robot_pick.addItem(f"{r.name}  ({r.id})", r.id)
        self.robot_pick.currentIndexChanged.connect(self._on_robot_pick)
        row = QHBoxLayout()
        row.addWidget(self.host, 3)
        row.addWidget(QLabel("Robot description"))
        row.addWidget(self.robot_pick, 2)
        form.addRow("Other host", row)
        lay.addWidget(other)

        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.status.setMinimumHeight(20)
        lay.addWidget(self.status)
        hint = QLabel(("Enter or double-click opens.  Esc stops " + (robot_name or "this window's robot")
                       + " and closes this dialog (STOP, as everywhere in the console); Cancel only closes it.")
                      if stop else "Enter or double-click opens.  Esc or Cancel closes.")
        hint.setWordWrap(True)
        hint.setStyleSheet(f"color:{theme.MUTED}; font-size:11px;")
        buttons = QHBoxLayout()
        buttons.addWidget(hint, 1)
        self.stop_sim_btn = QPushButton("Stop simulator")
        self.stop_sim_btn.setToolTip("Stop this simulator on the lab server, for every console on it")
        self.stop_sim_btn.setAutoDefault(False)
        self.stop_sim_btn.clicked.connect(self.stop_lab_selected)
        self.stop_sim_btn.hide()
        self.cancel_btn = QPushButton("Cancel")
        self.open_btn = QPushButton("Open")
        self.open_btn.setObjectName("take")       # the theme's blue: the default action
        self.open_btn.setDefault(True)
        self.open_btn.setAutoDefault(True)
        self.cancel_btn.setAutoDefault(False)
        self.cancel_btn.clicked.connect(self.reject)
        self.open_btn.clicked.connect(self.open_selected)
        buttons.addWidget(self.stop_sim_btn)
        buttons.addWidget(self.cancel_btn)
        buttons.addWidget(self.open_btn)
        lay.addLayout(buttons)
        QShortcut(QKeySequence(QKeySequence.StandardKey.Close), self, activated=self.reject)

        self.resize(900, 600)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.refresh)
        self._timer.start(500)
        if stop is not None:
            QApplication.instance().installEventFilter(self)
        self.refresh()
        self._select_first()

    # -- entries -----------------------------------------------------------------------------------
    def lab(self) -> labsim.Client | None:
        """The lab client of the discovery session, when it asks in this console's namespace."""
        disc = self.sources.discovery
        lab = getattr(disc, "lab", None)
        return lab if lab is not None and getattr(disc, "lab_namespace", None) == self.namespace else None

    def _lab_absent(self, snap: "Snapshot") -> tuple[str, str]:
        if snap.discovery_error:
            return snap.discovery_error, "no lab server"
        if getattr(self.sources.discovery, "lab_namespace", self.namespace) != self.namespace:
            return (f"the lab server is asked in bus namespace '{self.sources.discovery.lab_namespace}' and this "
                    f"console works in '{self.namespace}'"), "other namespace"
        ls = snap.lab_server
        how = "by multicast" if snap.scouting else "(multicast scouting is off)"
        if ls.endpoints:
            eps = ", ".join(ls.endpoints)
            if snap.searching:
                return (f"looking for the lab server's simulator service at {eps} ({ls.short_source}) "
                        + ("and by multicast" if snap.scouting else "only: multicast scouting is off")), "searching…"
            if not snap.lab_links:
                return (f"the lab server {eps} ({ls.short_source}) does not answer, and no lab simulator service "
                        f"was found {how}"), f"lab server {eps} does not answer"
            return (f"the lab server answers at {', '.join(snap.lab_links)} ({ls.short_source}), but no lab "
                    f"simulator service answers in bus namespace '{self.namespace}' (none heard for "
                    f"{labsim.ABSENT_AFTER_S:g} s)"), "no lab simulator service"
        if snap.searching:
            return "looking for the lab server's simulator service " + how, "searching…"
        return (f"no lab simulator service answers in bus namespace '{self.namespace}' (none heard for "
                f"{labsim.ABSENT_AFTER_S:g} s)"), "no lab server"

    def refresh(self) -> None:
        snap = self.sources.snapshot()
        lab = self.lab()
        self.lab_service = svc = lab.service(0) if lab is not None else None     # never waits
        entries = build_entries(found=snap.found, sims=snap.sims, consoles=snap.consoles, known=self.known,
                                namespace=self.namespace, recent=recent_hosts(self.config_base),
                                base_env=self.base_env, launcher_extra=self.launcher_extra, this_pid=self.this_pid,
                                lab=svc, lab_absent=self._lab_absent(snap), lab_setting=snap.lab_server)
        self.entries = {e.key: e for e in entries}
        placeholders = {
            ROBOTS: (snap.discovery_error if snap.discovery_error
                     else "multicast scouting is off for discovery" if not snap.scouting
                     else "searching the local network (multicast)…" if snap.searching
                     else "none found on the local network (multicast)"),
            SIMS: "none running on this machine",
            NEW_SIM: "no robot in robots.json has a simulator (launch.sim)",
            LAB: "",
        }
        title = GROUPS[LAB] + (f" ({svc.host})" if svc is not None else "")
        if svc is not None and snap.lab_links:
            title += f"  ·  through {', '.join(snap.lab_links)} ({snap.lab_server.short_source})"
        if self._groups[LAB].text(0) != title:
            self._groups[LAB].setText(0, title)
        self._refreshing = True
        try:
            self._refresh_items(entries, placeholders)
        finally:
            self._refreshing = False
        self._update_buttons()

    def _refresh_items(self, entries: list[Entry], placeholders: dict[str, str]) -> None:
        current = self._current_key()
        for g, group in self._groups.items():
            mine = [e for e in entries if e.group == g]
            keys = [e.key for e in mine] or [f"empty:{g}"]
            if keys != self._keys[g]:
                group.takeChildren()
                for e in mine:
                    item = QTreeWidgetItem()
                    item.setData(0, Qt.ItemDataRole.UserRole, e.key)
                    group.addChild(item)
                if not mine:
                    item = QTreeWidgetItem([placeholders[g]])
                    item.setFlags(Qt.ItemFlag.NoItemFlags)
                    item.setForeground(0, theme.qc(theme.DIM))
                    group.addChild(item)
                    item.setFirstColumnSpanned(True)
                self._keys[g] = keys
            for i in range(group.childCount()):
                item = group.child(i)
                e = self.entries.get(item.data(0, Qt.ItemDataRole.UserRole))
                if e is None:
                    if item.text(0) != placeholders[g]:
                        item.setText(0, placeholders[g])
                    continue
                self._show(item, e)
        if current and current != self._current_key():
            self._select(current)

    def _show(self, item: QTreeWidgetItem, e: Entry) -> None:
        texts = (e.title, e.where, e.why_short or e.why_not or e.note)
        tip = "\n".join(x for x in (e.why_text() if e.why_not else e.note, e.tip) if x)
        for col, text in enumerate(texts):
            if item.text(col) != text:
                item.setText(col, text)
            item.setToolTip(col, tip)
        item.setForeground(0, theme.qc(theme.DIM if e.why_not else theme.INFO if e.group == NEW_SIM or e.lab_robot
                                       else theme.TEXT))
        item.setForeground(1, theme.qc(theme.MUTED))
        colour = (theme.WARN if e.why_not else theme.SIM if e.note.startswith("simulated") or e.lab_sim is not None
                  else theme.MUTED)
        item.setForeground(2, theme.qc(colour))

    def _current_key(self) -> str:
        item = self.tree.currentItem()
        return item.data(0, Qt.ItemDataRole.UserRole) if item is not None else ""

    def _select(self, key: str) -> bool:
        for g in self._groups.values():
            for i in range(g.childCount()):
                if g.child(i).data(0, Qt.ItemDataRole.UserRole) == key:
                    self.tree.setCurrentItem(g.child(i))
                    return True
        return False

    def _select_first(self) -> None:
        """The first entry that can be opened and is not this window's own robot."""
        for key, e in self.entries.items():
            if e.launch is not None and not e.why_not and "open in this window" not in e.note:
                self._select(key)
                return
        self._select(OTHER_KEY)

    def _selection_changed(self) -> None:
        if self.opening is not None and self.opening.state == FAILED:
            self.opening = None              # the failure was about the previous choice
        if not self._refreshing and not self._lab_pending:
            self._lab_msg = None             # the operator chose another entry
        self._update_buttons()

    def selected(self) -> Entry | None:
        return self.entries.get(self._current_key())

    # -- other host --------------------------------------------------------------------------------
    def _host_edited(self, _text: str) -> None:
        if self._current_key() != OTHER_KEY:
            self._select(OTHER_KEY)
        self._update_buttons()

    def _other_launch(self) -> tuple[Launch | None, str]:
        text = self.host.text().strip()
        if not text:
            return None, "Type a hostname, an IP address, host:port or tcp/host:port."
        try:
            endpoint = robot_endpoint(text)
        except ValueError as err:
            return None, str(err)
        robot = next((r for r in self.known if r.id == self.robot_pick.currentData()), None)
        if robot is None:
            return None, "No robot description to use: robots.json lists none that is present."
        return host_launch(endpoint, robot, self.namespace, self.base_env), ""

    # -- opening -----------------------------------------------------------------------------------
    def _lab_starting(self) -> bool:
        return any(action == "start" for action, _ in self._lab_pending.values())

    def _update_buttons(self) -> None:
        e = self.selected()
        busy = self.opening is not None and self.opening.state == STARTING or self._lab_starting()
        sim = e.lab_sim if e is not None else None
        self.stop_sim_btn.setVisible(sim is not None)
        self.stop_sim_btn.setEnabled(sim is not None and sim.state != "stopping"
                                     and ("stop", sim.id) not in self._lab_pending.values())
        if e is not None and e.group == OTHER and e.key != OTHER_KEY and self.host.text() != e.host:
            self.host.setText(e.host)
            i = self.robot_pick.findData(e.robot_id)
            if i >= 0:
                self.robot_pick.setCurrentIndex(i)
        if e is None:
            ok, why = False, ""
        elif e.key == OTHER_KEY:
            job, why = self._other_launch()
            ok = job is not None
        else:
            ok, why = (e.launch is not None or bool(e.lab_robot)) and not e.why_not, e.why_not
        self.open_btn.setEnabled(ok and not busy)
        if busy:
            return
        if self.opening is not None and self.opening.state == FAILED:
            return
        if self._lab_msg is not None:
            self._say(*self._lab_msg)
            return
        self._say(e.why_text() if why and e is not None and e.key != OTHER_KEY
                  else why if self.host.text().strip() else "", theme.WARN)

    def _say(self, text: str, colour: str) -> None:
        self.status.setText(text)
        self.status.setStyleSheet(f"color:{colour};")

    def _on_robot_pick(self, _i: int = 0) -> None:
        self._update_buttons()

    def _on_current_item(self, *_args) -> None:
        self._selection_changed()

    def _on_item_double_clicked(self, item: QTreeWidgetItem, _column: int = 0) -> None:
        self._open_item(item)

    def _open_item(self, item: QTreeWidgetItem) -> None:
        if item.data(0, Qt.ItemDataRole.UserRole) in self.entries:
            self.tree.setCurrentItem(item)
            self.open_selected()

    def open_selected(self) -> None:
        if self.opening is not None and self.opening.state == STARTING or self._lab_starting():
            return
        e = self.selected()
        if e is None:
            return
        if e.key.startswith(LAB_NEW):
            if e.why_not or not e.lab_robot:
                self._say(e.why_text(), theme.WARN)
            else:
                self.start_on_lab(e.lab_robot)
            return
        if e.key == OTHER_KEY:
            job, why = self._other_launch()
            if job is None:
                self._say(why, theme.BAD)
                return
            remember_host(self.host.text().strip(), self.robot_pick.currentData(), self.config_base)
        elif e.launch is None or e.why_not:
            self._say(e.why_text(), theme.WARN)
            return
        else:
            job = e.launch
            if e.group == OTHER:
                remember_host(e.host, e.robot_id, self.config_base)
        self._spawn(job)

    def _spawn(self, job: Launch) -> None:
        try:
            child = self.spawner(job)
        except Exception as err:
            self._say(f"Could not start {job.label}: {err}", theme.BAD)
            return
        self.opening = Opening(job, child, config_base=self.config_base, parent=self)
        self.opening.changed.connect(self._on_opening)
        self._on_opening()

    def _on_opening(self) -> None:
        o = self.opening
        if o is None:
            return
        colour = {STARTING: theme.INFO, OPEN: theme.OK, FAILED: theme.BAD}[o.state]
        self._say(o.text, colour)
        self._update_buttons()
        if o.state == OPEN:
            self.opened.emit(o)
            self.accept()

    # -- the lab server ----------------------------------------------------------------------------
    def start_on_lab(self, robot_id: str) -> None:
        """Ask the lab server for a new simulator of robot_id, off the GUI thread (it answers once the stack is
        up: seconds, minutes when it builds the robot first); a console window opens on it then."""
        svc = self.lab_service
        name = next((r.name for r in self.known if r.id == robot_id and r.present), robot_id)
        where = f"on the lab server ({svc.host})" if svc is not None else "on the lab server"
        self._lab_request("start", robot_id, f"Starting a {name} simulator {where}: it builds the robot if "
                                             f"needed, then starts its stack (up to "
                                             f"{labsim.START_TIMEOUT_S / 60:g} min)…")

    def stop_lab_selected(self) -> None:
        """Stop the selected lab simulator once the operator confirms, off the GUI thread. Its entry goes with
        the next announcement."""
        e = self.selected()
        sim = e.lab_sim if e is not None else None
        if sim is None or sim.state == "stopping" or ("stop", sim.id) in self._lab_pending.values():
            return
        ok = self.confirm(stop_question(sim, self.sources.snapshot().consoles))
        if self._finished or ("stop", sim.id) in self._lab_pending.values():
            return
        if not ok:
            self._lab_msg = (f"Not stopped: {sim.id} keeps running on the lab server ({sim.host})", theme.MUTED)
            self._say(*self._lab_msg)
            return
        self._lab_request("stop", sim.id, f"Stopping {sim.id} on the lab server ({sim.host})…")

    def _confirm_stop(self, question: str) -> bool:
        title, _, rest = question.partition("\n\n")
        box = QMessageBox(QMessageBox.Icon.Warning, "Stop simulator", title, parent=self)
        box.setInformativeText(rest)
        yes = box.addButton("Stop simulator", QMessageBox.ButtonRole.DestructiveRole)
        no = box.addButton(QMessageBox.StandardButton.Cancel)
        yes.setAutoDefault(False)
        box.setDefaultButton(no)
        box.setEscapeButton(no)
        no.setFocus()
        self.confirm_box = box
        try:
            box.exec()
        finally:
            self.confirm_box = None
            box.deleteLater()
        return box.clickedButton() is yes

    def _lab_request(self, action: str, arg: str, text: str) -> None:
        lab = self.lab()
        if lab is None:
            self._lab_msg = (f"{'Cannot start' if action == 'start' else 'Cannot stop'}: no lab simulator service "
                             f"answers", theme.BAD)
            self._say(*self._lab_msg)
            return
        if self.opening is not None and self.opening.state == FAILED:
            self.opening = None
        token = next(_tokens)
        self._lab_pending[token] = (action, arg)
        self._lab_msg = (text, theme.INFO)
        relay = lab_relay()

        def run() -> None:
            try:
                result: object = lab.start(arg) if action == "start" else lab.stop(arg)
            except labsim.LabSimError as err:
                result = err
            except Exception as err:   # the session closed under it (the dialog went), or Zenoh failed
                result = labsim.LabSimError(f"the lab server could not be asked: {type(err).__name__}: {err}")
            relay.done.emit(token, result)

        threading.Thread(target=run, name=f"labsim-{action}", daemon=True).start()
        self._say(*self._lab_msg)
        self._update_buttons()

    def _lab_done(self, token: int, result: object) -> None:
        req = self._lab_pending.pop(token, None)
        if req is None or self._finished:
            return
        action, _arg = req
        if isinstance(result, Exception):
            self._lab_msg = (str(result), theme.BAD)          # the service's words, for the operator
        elif action == "stop":
            self._lab_msg = (f"{result.id} stopped on the lab server ({result.host})", theme.OK)
        else:
            robot = next((r for r in self.known if r.id == result.robot_id and r.present), None)
            if robot is None:
                self._lab_msg = (f"{result.id} runs on the lab server ({result.host}), but no console opens on it "
                                 f"here: '{result.robot_id}' has no description in robots.json", theme.WARN)
            else:
                self._lab_msg = None
                self.refresh()
                self._select(f"lab:{result.id}")
                self._spawn(lab_launch(result, robot, self.base_env))
                return
        self.refresh()
        self._say(*self._lab_msg)

    def _context_menu(self, pos) -> None:
        item = self.tree.itemAt(pos)
        e = self.entries.get(item.data(0, Qt.ItemDataRole.UserRole)) if item is not None else None
        if e is None or e.lab_sim is None:
            return
        self.tree.setCurrentItem(item)
        menu = QMenu(self)
        act = menu.addAction(f"Stop {e.lab_sim.id} on {e.lab_sim.host}")
        act.setEnabled(self.stop_sim_btn.isEnabled())
        act.triggered.connect(self.stop_lab_selected)
        menu.exec(self.tree.viewport().mapToGlobal(pos))

    # -- keys and closing --------------------------------------------------------------------------
    def eventFilter(self, obj: QObject, ev: QEvent) -> bool:
        if ev.type() != QEvent.Type.KeyPress or not isinstance(obj, QWidget) or self._stop is None \
                or ev.isAutoRepeat():
            return False
        box = self.confirm_box
        if box is not None and obj.window() is box:
            if ev.key() == Qt.Key.Key_Escape:
                self._stop("Esc key (Stop simulator question)")
                box.escapeButton().click()          # Cancel
                return True
            if ev.key() == Qt.Key.Key_Space \
                    and not ev.modifiers() & (Qt.KeyboardModifier.ControlModifier | Qt.KeyboardModifier.MetaModifier):
                self._stop("Space key (Stop simulator question)")
                return True
            return False
        if obj.window() is self:
            if ev.key() == Qt.Key.Key_Escape:
                self._stop("Esc key (New Connection dialog)")
                self.reject()
                return True
            if ev.key() == Qt.Key.Key_Space and not isinstance(QApplication.focusWidget(), QLineEdit) \
                    and not ev.modifiers() & (Qt.KeyboardModifier.ControlModifier | Qt.KeyboardModifier.MetaModifier):
                self._stop("Space key (New Connection dialog)")
                return True
        return False

    def done(self, result: int) -> None:
        if not self._finished:
            self._finished = True
            self._timer.stop()
            try:
                lab_relay().done.disconnect(self._lab_done)
            except TypeError:
                pass
            self._lab_pending.clear()     # a start in flight goes on on the lab server; nothing here waits for it
            self.sources.close()
            app = QApplication.instance()
            if app is not None and self._stop is not None:
                app.removeEventFilter(self)
            o = self.opening
            if o is not None and o.state == STARTING:
                o.setParent(None)
                self.handoff.emit(o)
        super().done(result)
