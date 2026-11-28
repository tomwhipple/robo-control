"""New Connection: everything this machine could attach a console window to, and opening it.

A console window is one connection for its whole life. Choosing what to connect to happens here, and the
choice opens in a new window in a new process; the window the dialog was opened from keeps its robot.

What is listed, refreshed while the dialog is open:

- robots on the network: a listen-only Zenoh session with multicast scouting on, subscribed to
  `*/robot/*/info`, separate from the session the window drives with. It never publishes;
- running simulators: the launcher's records (robo/registry.py);
- new simulators: robots in robots.json whose description has a `launch.sim` recipe;
- other: a host typed by hand, and the hosts opened that way before.
"""
from __future__ import annotations

import datetime as dt
import json
import os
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
                             QHeaderView, QLabel, QLineEdit, QPushButton, QTreeWidget, QTreeWidgetItem,
                             QVBoxLayout, QWidget)

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import launch, registry
from robo.console import theme
from robo.console.settings import config_dir
from robo.endpoints import ROBO_DEFAULT_PORT, robot_endpoint
from robo.robots import KnownRobot, known_robots

ROBOTS, SIMS, NEW_SIM, OTHER = "robots", "sims", "new_sim", "other"
GROUPS = {ROBOTS: "ROBOTS ON THE NETWORK", SIMS: "RUNNING SIMULATORS", NEW_SIM: "NEW SIMULATOR", OTHER: "OTHER"}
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


def child_env(base: Mapping[str, str], namespace: str, **robo: str) -> dict[str, str]:
    """`base` with its bus settings replaced: ROBO_NS and the ROBO_ZENOH_* given, nothing else of the bus
    inherited. Other variables (ROBO_CONFIG_DIR, ROBO_ROBOT_PATH_*, the display) pass through."""
    env = {k: v for k, v in base.items() if not k.startswith("ROBO_ZENOH_") and k != "ROBO_NS"}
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
                                    ROBO_ZENOH_LISTEN="tcp/127.0.0.1:0"))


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
                  this_pid: int | None = None) -> list[Entry]:
    """Every entry of the dialog, group by group."""
    this_pid = os.getpid() if this_pid is None else this_pid
    consoles = list(consoles)
    by_id = {r.id: r for r in known}
    out: list[Entry] = []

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


# -- discovery -----------------------------------------------------------------------------------------
class Discovery:
    """Robots on the network, from their Info. Its own Zenoh session: peer mode, multicast scouting on,
    listening on nothing, subscribed to `*/robot/*/info` in every namespace. It never declares a publisher.

    The session opens on a thread (zenoh.open blocks for about half a second) and closes on one.
    ROBO_DISCOVERY=0 turns it off (the tests do: they reach fake adapters by `connect` instead of multicast).
    """

    KEY = "*/robot/*/info"

    def __init__(self, *, connect: Sequence[str] = (), scouting: bool = True, enabled: bool | None = None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._connect, self._scouting, self._clock = list(connect), scouting, clock
        self.enabled = os.environ.get("ROBO_DISCOVERY", "1") != "0" if enabled is None else enabled
        self._lock = threading.Lock()
        self._seen: dict[tuple[str, str, str], tuple[float, Discovered]] = {}
        self._session = None
        self._closed = False
        self.started_at: float | None = None
        self.error = "" if self.enabled else "multicast discovery is off (ROBO_DISCOVERY=0)"

    def start(self) -> "Discovery":
        self.started_at = self._clock()
        if not self.enabled:
            return self
        threading.Thread(target=self._open, name="discovery-open", daemon=True).start()
        return self

    def _config(self):
        import zenoh
        cfg = zenoh.Config()
        cfg.insert_json5("mode", '"peer"')
        cfg.insert_json5("listen/endpoints", "[]")
        if self._connect:
            cfg.insert_json5("connect/endpoints", json.dumps(self._connect))
        cfg.insert_json5("scouting/multicast/enabled", "true" if self._scouting else "false")
        return cfg

    def _open(self) -> None:
        import zenoh
        try:
            session = zenoh.open(self._config())
            session.declare_subscriber(self.KEY, self._on_sample)
        except Exception as err:
            self.error = f"discovery failed: {type(err).__name__}: {err}"
            return
        with self._lock:
            closed = self._closed
            if not closed:
                self._session = session
        if closed:
            _close_quietly(session)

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
            session, self._session = self._session, None
        if session is not None:
            threading.Thread(target=_close_quietly, args=(session,), name="discovery-close", daemon=True).start()


def _close_quietly(session) -> None:
    try:
        session.close()
    except Exception:
        pass


@dataclass
class Snapshot:
    found: list[Discovered] = field(default_factory=list)
    sims: list[registry.SimRecord] = field(default_factory=list)
    consoles: list[registry.ConsoleRecord] = field(default_factory=list)
    searching: bool = True
    discovery_error: str = ""


class Sources:
    """Discovery and the registry, read on a thread once a second so the GUI thread never waits on them."""

    def __init__(self, discovery: Discovery | None = None, *, config_base: Path | None = None,
                 period_s: float = 1.0) -> None:
        self.discovery = discovery if discovery is not None else Discovery()
        self.config_base = config_base
        self._period = period_s
        self._snap = Snapshot()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="new-connection-sources", daemon=True)

    def start(self) -> "Sources":
        self.discovery.start()
        self._thread.start()
        return self

    def refresh(self) -> Snapshot:
        self._snap = Snapshot(self.discovery.robots(), registry.running_sims(self.config_base),
                              registry.open_consoles(self.config_base), self.discovery.searching,
                              self.discovery.error)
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
        self._stop.set()
        self.discovery.close()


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
    closes without stopping. Opened alone (no window yet), Esc cancels."""

    opened = pyqtSignal(object)      # the Opening, once its window is up
    handoff = pyqtSignal(object)     # an Opening still in progress when the dialog closed

    def __init__(self, parent: QWidget | None = None, *, sources: Sources | None = None,
                 spawner: Callable[[Launch], Child] = spawn, known: Sequence[KnownRobot] | None = None,
                 namespace: str | None = None, stop: Callable[[str], None] | None = None, robot_name: str = "",
                 base_env: Mapping[str, str] | None = None, launcher_extra: Sequence[str] = (),
                 config_base: Path | None = None, this_pid: int | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("New Connection")
        self.setModal(False)
        self.setWindowModality(Qt.WindowModality.NonModal)
        self.sources = (sources or Sources(config_base=config_base)).start()
        self.spawner = spawner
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
        self.tree.currentItemChanged.connect(lambda *_: self._selection_changed())
        self.tree.itemDoubleClicked.connect(lambda item, _c: self._open_item(item))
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
        self.robot_pick.currentIndexChanged.connect(lambda _i: self._update_buttons())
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
        self.cancel_btn = QPushButton("Cancel")
        self.open_btn = QPushButton("Open")
        self.open_btn.setObjectName("take")       # the theme's blue: the default action
        self.open_btn.setDefault(True)
        self.open_btn.setAutoDefault(True)
        self.cancel_btn.setAutoDefault(False)
        self.cancel_btn.clicked.connect(self.reject)
        self.open_btn.clicked.connect(self.open_selected)
        buttons.addWidget(self.cancel_btn)
        buttons.addWidget(self.open_btn)
        lay.addLayout(buttons)
        QShortcut(QKeySequence(QKeySequence.StandardKey.Close), self, activated=self.reject)

        self.resize(900, 520)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.refresh)
        self._timer.start(500)
        if stop is not None:
            QApplication.instance().installEventFilter(self)
        self.refresh()
        self._select_first()

    # -- entries -----------------------------------------------------------------------------------
    def refresh(self) -> None:
        snap = self.sources.snapshot()
        entries = build_entries(found=snap.found, sims=snap.sims, consoles=snap.consoles, known=self.known,
                                namespace=self.namespace, recent=recent_hosts(self.config_base),
                                base_env=self.base_env, launcher_extra=self.launcher_extra, this_pid=self.this_pid)
        self.entries = {e.key: e for e in entries}
        placeholders = {
            ROBOTS: (snap.discovery_error if snap.discovery_error
                     else "searching the local network (multicast)…" if snap.searching
                     else "none found on the local network (multicast)"),
            SIMS: "none running on this machine",
            NEW_SIM: "no robot in robots.json has a simulator (launch.sim)",
        }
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
        self._update_buttons()

    def _show(self, item: QTreeWidgetItem, e: Entry) -> None:
        texts = (e.title, e.where, e.why_short or e.why_not or e.note)
        for col, text in enumerate(texts):
            if item.text(col) != text:
                item.setText(col, text)
            item.setToolTip(col, f"Not attachable: {e.why_not}" if e.why_not else e.note)
        item.setForeground(0, theme.qc(theme.DIM if e.why_not else theme.INFO if e.group == NEW_SIM else theme.TEXT))
        item.setForeground(1, theme.qc(theme.MUTED))
        colour = theme.WARN if e.why_not else theme.SIM if e.note.startswith("simulated") else theme.MUTED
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
    def _update_buttons(self) -> None:
        e = self.selected()
        busy = self.opening is not None and self.opening.state == STARTING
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
            ok, why = e.launch is not None and not e.why_not, e.why_not
        self.open_btn.setEnabled(ok and not busy)
        if busy:
            return
        if self.opening is not None and self.opening.state == FAILED:
            return
        self._say(f"Not attachable: {why}" if why and e is not None and e.key != OTHER_KEY
                  else why if self.host.text().strip() else "", theme.WARN)

    def _say(self, text: str, colour: str) -> None:
        self.status.setText(text)
        self.status.setStyleSheet(f"color:{colour};")

    def _open_item(self, item: QTreeWidgetItem) -> None:
        if item.data(0, Qt.ItemDataRole.UserRole) in self.entries:
            self.tree.setCurrentItem(item)
            self.open_selected()

    def open_selected(self) -> None:
        if self.opening is not None and self.opening.state == STARTING:
            return
        e = self.selected()
        if e is None:
            return
        if e.key == OTHER_KEY:
            job, why = self._other_launch()
            if job is None:
                self._say(why, theme.BAD)
                return
            remember_host(self.host.text().strip(), self.robot_pick.currentData(), self.config_base)
        elif e.launch is None or e.why_not:
            self._say(f"Not attachable: {e.why_not}", theme.WARN)
            return
        else:
            job = e.launch
            if e.group == OTHER:
                remember_host(e.host, e.robot_id, self.config_base)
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

    # -- keys and closing --------------------------------------------------------------------------
    def eventFilter(self, obj: QObject, ev: QEvent) -> bool:
        if ev.type() == QEvent.Type.KeyPress and isinstance(obj, QWidget) and obj.window() is self \
                and self._stop is not None and not ev.isAutoRepeat():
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
            self.sources.close()
            app = QApplication.instance()
            if app is not None and self._stop is not None:
                app.removeEventFilter(self)
            o = self.opening
            if o is not None and o.state == STARTING:
                o.setParent(None)
                self.handoff.emit(o)
        super().done(result)
