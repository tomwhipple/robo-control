"""History tab: recording status, recorded sessions (this machine's and the lab server's), and launchers for the
Rerun viewer.

This machine's sessions are read from the sessions directory at each refresh. The lab server's
(docs/interfaces.md §8) are asked for on a worker thread at each refresh: on this window's bus, or, when a lab
server endpoint is set (ROBO_LAB_SERVER, else this machine's saved Lab server: new_connection.lab_server_setting),
on a listen-free query session connected there (new_connection.QuerySession). Opening one of the lab server's
sessions copies it into the local cache on a worker thread (labsessions.Client.fetch), then opens the copy as a
local session is opened. Workers never touch a widget: what they find comes back through `_relay()`, a QObject
of the process that is never deleted, so a worker that ends after its tab closed emits into nothing.
"""
from __future__ import annotations

import datetime as dt
import itertools
import os
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

from PyQt6.QtCore import QObject, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QColor
from PyQt6.QtWidgets import (QAbstractItemView, QHBoxLayout, QHeaderView, QLabel, QProgressBar, QPushButton,
                             QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import labsessions
from robo.console import theme
from robo.console.new_connection import LabServerSetting, QuerySession, lab_requester, lab_server_setting
from robo.labsessions import RemoteSession, human_size
from robo.logger import reader
from robo.logger.recorder import default_sessions_dir

LOGGER_ABSENT_S = 3.0
REFRESH_MS = 5000
LATER_WAIT_S = 1.0          # once a route was asked: how long a later list waits for the service
PROGRESS_EVERY_S = 0.1      # a fetch's progress reaches the GUI at most this often
HEADERS = ["Start", "Duration", "Messages", "Where", "Size", "Video", "Status", "Label"]
LABEL_COL = HEADERS.index("Label")
RIGHT_COLS = {HEADERS.index(h) for h in ("Duration", "Messages", "Size", "Video")}
THIS_MACHINE = "this Mac" if sys.platform == "darwin" else "this machine"


# -- what a worker hands back ------------------------------------------------------------------------------
class _Relay(QObject):
    """Carries the workers' results to the GUI thread (queued signals), each with the token of its request."""
    listed = pyqtSignal(int, object)        # LabList
    progress = pyqtSignal(int, object)      # labsessions.Progress, a copy
    fetched = pyqtSignal(int, object)       # FetchResult


_relay_obj: _Relay | None = None
_tokens = itertools.count(1)


def _relay() -> _Relay:
    """Created on first use, which is on the GUI thread (a tab's constructor)."""
    global _relay_obj
    if _relay_obj is None:
        _relay_obj = _Relay()
    return _relay_obj


@dataclass
class LabList:
    sessions: list[RemoteSession] | None     # None: no session service answered
    host: str = ""
    sessions_dir: str = ""
    via: str = ""                            # where it was asked, for the operator
    error: str = ""                          # the service answered but failed the request
    setting_error: str = ""                  # the lab server setting is not valid (and was not used)


@dataclass
class FetchResult:
    path: Path | None = None
    error: str = ""
    cancelled: bool = False


# -- where the lab server's sessions are asked for ------------------------------------------------------
class _Route:
    """One bus to ask on, counted while a worker uses it: a query session replaced (the setting changed) or
    closed (the tab closed) is closed once its last worker is done with it."""

    def __init__(self, bus: Any, setting: LabServerSetting, query: QuerySession | None = None,
                 window_namespace: str = "") -> None:
        self.bus, self.setting, self.query = bus, setting, query
        self.users = 0
        self.retired = False
        self.asked = False
        self.namespace = window_namespace

    def via(self) -> str:
        if self.query is None:
            return f"on this window's bus in namespace {self.namespace}"
        eps = ", ".join(self.setting.endpoints)
        linked = self.query.links()
        how = f"at {eps} ({self.setting.short_source})" + (" and by multicast" if self.query.scouting else "")
        if linked and len(linked) < len(self.setting.endpoints):
            how += f"; linked to {', '.join(linked)}"
        return how + f", in namespace {self.namespace}"

    def close(self) -> None:
        if self.query is not None:
            self.query.close()


class LabSessionsSource:
    """The route to the lab server's session service: this window's bus, or with a lab server endpoint set a
    QuerySession connected there (scouting as ROBO_DISCOVERY_SCOUTING, default on). The setting is read again at
    each acquire (on a worker thread); a changed one replaces the route. Every method but close() may block."""

    def __init__(self, bus: Any, *, env: Mapping[str, str] | None = None, config_base: Path | None = None) -> None:
        self._bus = bus
        self._env = env
        self._config_base = config_base
        self._lock = threading.Lock()
        self._route: _Route | None = None
        self._closed = False

    def setting(self) -> LabServerSetting:
        return lab_server_setting(self._env, self._config_base)

    def scouting(self) -> bool:
        env = os.environ if self._env is None else self._env
        return env.get("ROBO_DISCOVERY_SCOUTING", "1") != "0"

    def acquire(self) -> _Route:
        setting = self.setting()
        with self._lock:
            if self._closed:
                raise labsessions.LabSessionsError("the History tab is closed")
            route = self._route
            if route is not None and route.setting == setting:
                route.users += 1
                return route
        if setting.endpoints:
            query = QuerySession(setting.endpoints, self.scouting()).open()
            new = _Route(query.bus, setting, query, robo_bus.namespace())
        else:
            new = _Route(self._bus, setting, None, robo_bus.namespace())
        to_close: list[_Route] = []
        with self._lock:
            cur = self._route
            if self._closed:
                to_close.append(new)
                route = None
            elif cur is not None and cur.setting == setting:      # another worker replaced it meanwhile
                to_close.append(new)
                cur.users += 1
                route = cur
            else:
                self._route, route = new, new
                new.users += 1
                if cur is not None:
                    cur.retired = True
                    if cur.users == 0:
                        to_close.append(cur)
        for r in to_close:
            r.close()
        if route is None:
            raise labsessions.LabSessionsError("the History tab is closed")
        return route

    def release(self, route: _Route) -> None:
        with self._lock:
            route.users -= 1
            done = route.retired and route.users == 0
        if done:
            route.close()

    def close(self) -> None:
        """Returns at once: a query session closes on a thread of its own, after its last worker."""
        with self._lock:
            self._closed = True
            route, self._route = self._route, None
            if route is not None:
                route.retired = True
            done = route is not None and route.users == 0
        if done:
            route.close()


def _list_worker(source: LabSessionsSource, cache_dir: Path | None, robot: str, token: int) -> None:
    relay = _relay()
    try:
        route = source.acquire()
    except Exception as err:
        relay.listed.emit(token, LabList(None, error=_error_text(err)))
        return
    try:
        client = labsessions.Client(route.bus, cache_dir=cache_dir, requester=lab_requester())
        wait = LATER_WAIT_S if route.asked else labsessions.DEFAULT_WAIT_S
        try:
            result = LabList(client.list(robot=robot, wait_s=wait), client.host, client.sessions_dir)
        except labsessions.NoService:
            result = LabList(None)
        except Exception as err:
            result = LabList(None, error=_error_text(err))
        route.asked = True
        result.via, result.setting_error = route.via(), route.setting.error
    finally:
        source.release(route)
    relay.listed.emit(token, result)


def _fetch_worker(source: LabSessionsSource, cache_dir: Path | None, session_id: str, video: bool,
                  cancel: threading.Event, token: int) -> None:
    relay = _relay()
    last = [-1.0]

    def progress(p: labsessions.Progress) -> None:
        now = time.monotonic()
        if p.finished or now - last[0] >= PROGRESS_EVERY_S:
            last[0] = now
            relay.progress.emit(token, labsessions.Progress(p.session_id, p.done, p.total, p.file, p.finished))

    try:
        route = source.acquire()
    except Exception as err:
        relay.fetched.emit(token, FetchResult(error=_error_text(err)))
        return
    try:
        client = labsessions.Client(route.bus, cache_dir=cache_dir, requester=lab_requester())
        result = FetchResult(path=client.fetch(session_id, video=video, progress=progress, cancel=cancel))
    except labsessions.FetchCancelled:
        result = FetchResult(cancelled=True)
    except Exception as err:
        result = FetchResult(error=_error_text(err))
    finally:
        source.release(route)
    relay.fetched.emit(token, result)


def _error_text(err: Exception) -> str:
    return str(err) if isinstance(err, labsessions.LabSessionsError) else f"{type(err).__name__}: {err}"


# -- the table's rows ------------------------------------------------------------------------------------
@dataclass
class Row:
    session_id: str
    start_ns: int
    duration_s: float
    messages: int
    label: str
    where: str
    bytes: int
    video_bytes: int
    recording: bool = False
    local: reader.SessionInfo | None = None
    remote: RemoteSession | None = None     # the lab server's entry (for a local row: the same id there)

    @property
    def cached(self) -> bool:
        return self.local is None and self.remote is not None and self.remote.path is not None

    @property
    def key(self) -> tuple[bool, str]:
        return self.local is not None, self.session_id


def _disk_bytes(d: Path) -> tuple[int, int]:
    """(every file, those under video/) of a session directory."""
    total = video = 0
    for root, _dirs, files in os.walk(d):
        in_video = Path(root).relative_to(d).parts[:1] == ("video",)
        for f in files:
            try:
                n = os.stat(os.path.join(root, f)).st_size
            except OSError:
                continue
            total += n
            video += n if in_video else 0
    return total, video


def _start_text(start_ns: int, session_id: str) -> str:
    return dt.datetime.fromtimestamp(start_ns / 1e9).strftime("%Y-%m-%d %H:%M:%S") if start_ns else session_id


@dataclass
class _Fetch:
    token: int
    session: RemoteSession
    video: bool
    cancel: threading.Event
    last: labsessions.Progress | None = None


class HistoryTab(QWidget):
    session_state = pyqtSignal(object)

    def __init__(self, description: Any, bus: robo_bus.Bus, parent: QWidget | None = None,
                 sessions_dir: str | Path | None = None, *, config_base: Path | None = None,
                 lab_env: Mapping[str, str] | None = None, lab_cache_dir: str | Path | None = None) -> None:
        super().__init__(parent)
        self.description = description
        self.sessions_dir = Path(sessions_dir or default_sessions_dir()).expanduser()
        self.lab_cache_dir = Path(lab_cache_dir).expanduser() if lab_cache_dir else labsessions.default_cache_dir()
        self._local: list[reader.SessionInfo] = []
        self._lab: LabList | None = None
        self._rows: list[Row] = []
        self._last_state: pb.SessionState | None = None
        self._last_state_at = 0.0
        self._procs: list[tuple[subprocess.Popen, str]] = []
        self._live: subprocess.Popen | None = None
        self._source = LabSessionsSource(bus, env=lab_env, config_base=config_base)
        self._listing: int | None = None        # the token of the list in flight
        self._fetch: _Fetch | None = None       # the one fetch in flight
        self._closed = False

        self.status = QLabel()
        self.path_label = QLabel(f"Sessions directory: {self.sessions_dir}")
        self.path_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.lab_label = QLabel()
        self.lab_label.setWordWrap(True)
        self.lab_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.error = QLabel()
        self.error.setStyleSheet("color: #e5484d")
        self.error.setWordWrap(True)
        self.error.hide()
        self.table = QTableWidget(0, len(HEADERS))
        self.table.setHorizontalHeaderLabels(HEADERS)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        for col in range(len(HEADERS)):
            if col not in (0, LABEL_COL):
                header.setSectionResizeMode(col, QHeaderView.ResizeMode.ResizeToContents)
        self.table.itemSelectionChanged.connect(self._update_buttons)
        self.table.itemDoubleClicked.connect(self._on_open_clicked)

        self.refresh_btn = QPushButton("Refresh")
        self.open_btn = QPushButton("Open selected session in Rerun")
        self.video_btn = QPushButton("Open with video")
        self.live_btn = QPushButton("Open live view in Rerun")
        self.refresh_btn.clicked.connect(self.refresh)
        self.open_btn.clicked.connect(self._on_open_clicked)
        self.video_btn.clicked.connect(self._on_open_video_clicked)
        self.live_btn.clicked.connect(self.open_live)
        self.video_btn.hide()
        buttons = QHBoxLayout()
        for b in (self.refresh_btn, self.open_btn, self.video_btn, self.live_btn):
            buttons.addWidget(b)
        buttons.addStretch(1)

        self.progress = QProgressBar()
        self.progress.setRange(0, 1000)
        self.progress.setTextVisible(True)
        self.cancel_btn = QPushButton("Cancel")
        self.cancel_btn.clicked.connect(self.cancel_fetch)
        self.fetch_label = QLabel()
        self.fetch_label.setStyleSheet(f"color: {theme.MUTED}")
        self.fetch_row = QWidget()
        fr = QHBoxLayout(self.fetch_row)
        fr.setContentsMargins(0, 0, 0, 0)
        fr.addWidget(self.progress, 1)
        fr.addWidget(self.cancel_btn)
        self.fetch_box = QWidget()
        fb = QVBoxLayout(self.fetch_box)
        fb.setContentsMargins(0, 0, 0, 0)
        fb.addWidget(self.fetch_label)
        fb.addWidget(self.fetch_row)
        self._show_fetching(False)

        lay = QVBoxLayout(self)
        for w in (self.status, self.table):
            lay.addWidget(w)
        lay.addLayout(buttons)
        lay.addWidget(self.fetch_box)
        lay.addWidget(self.error)
        lay.addWidget(self.lab_label)
        lay.addWidget(self.path_label)

        relay = _relay()
        relay.listed.connect(self._on_listed)
        relay.progress.connect(self._on_progress)
        relay.fetched.connect(self._on_fetched)
        self.session_state.connect(self._on_state)
        bus.subscribe(robo_bus.session_key("state"), lambda _k, m: self.session_state.emit(m), pb.SessionState)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(1000)
        self._refresh_timer = QTimer(self)
        self._refresh_timer.timeout.connect(self.refresh)
        self._refresh_timer.start(REFRESH_MS)
        self._render_status()
        self._render_lab()
        self.refresh()

    # recording status
    def _on_state(self, msg: pb.SessionState) -> None:
        self._last_state, self._last_state_at = msg, time.monotonic()
        self._render_status()

    def _fresh_state(self) -> pb.SessionState | None:
        s = self._last_state
        return None if s is None or time.monotonic() - self._last_state_at > LOGGER_ABSENT_S else s

    def _render_status(self) -> None:
        s = self._fresh_state()
        if s is None:
            text, color = "No logger: nothing is being recorded", "#e5484d"
        else:
            # A logger on another machine (the lab server's service) writes its sessions there, not in this
            # machine's directory; the lab server's session service lists them below.
            where = f" on {s.host}" if s.host and s.host != socket.gethostname() else ""
            if s.recording:
                text, color = (f"Recording {s.session_id}{where}: {s.messages} messages, {s.bytes / 1024:.0f} KiB",
                               "#1b5e20")
            else:
                text, color = (f"Logger{where} idle (last activity {s.idle_s:.0f} s ago): not recording until the "
                               "next command", "#e65100")
        self.status.setText(text)
        self.status.setStyleSheet(f"font-weight: bold; color: {color}")

    def _tick(self) -> None:
        self._render_status()
        self._poll_procs()

    # sessions
    def refresh(self) -> None:
        """Read this machine's sessions now and ask the lab server for its sessions on a worker."""
        if self._closed:
            return
        self._local = reader.list_sessions(self.sessions_dir, robot=self.description.id)
        self._render_rows()
        if self._listing is None:
            self._listing = next(_tokens)
            threading.Thread(target=_list_worker, name="history-lab-list", daemon=True,
                             args=(self._source, self.lab_cache_dir, self.description.id, self._listing)).start()

    def _on_listed(self, token: int, result: LabList) -> None:
        if self._closed or token != self._listing:
            return
        self._listing = None
        self._lab = result
        self._render_lab()
        self._render_rows()

    def _render_lab(self) -> None:
        lab = self._lab
        colour = theme.MUTED
        if lab is None:
            text = "Lab server: looking for its session service…"
        elif lab.error:
            text, colour = f"Lab server: {lab.error} (asked {lab.via})", theme.WARN
        elif lab.sessions is None:
            text = f"No lab session service answers {lab.via}: this machine's sessions only."
        else:
            text = (f"Lab server {lab.host}: {len(lab.sessions)} sessions in {lab.sessions_dir}, asked {lab.via}. "
                    f"Opening one copies it into {self.lab_cache_dir / robo_bus.namespace()}.")
        if lab is not None and lab.setting_error:
            text, colour = f"{lab.setting_error} {text}", theme.WARN
        self.lab_label.setText(text)
        self.lab_label.setStyleSheet(f"color: {colour}")

    def _build_rows(self) -> list[Row]:
        state = self._fresh_state()
        recording_here = (state.session_id if state is not None and state.recording
                          and (not state.host or state.host == socket.gethostname()) else "")
        remote = {s.id: s for s in (self._lab.sessions or [])} if self._lab is not None else {}
        rows = []
        for s in self._local:
            size, video = _disk_bytes(s.path)
            rows.append(Row(s.session_id, s.start_ns, s.duration_s, s.messages, s.label, THIS_MACHINE, size, video,
                            recording=s.session_id == recording_here, local=s, remote=remote.pop(s.session_id, None)))
        for s in remote.values():
            rows.append(Row(s.id, s.start_ns, s.duration_s, s.messages, s.label, s.host or "lab server", s.bytes,
                            s.video_bytes, recording=s.recording, remote=s))
        rows.sort(key=lambda r: (r.start_ns, r.session_id), reverse=True)
        return rows

    def _render_rows(self) -> None:
        selected = self.selected_row()
        self._rows = self._build_rows()
        self.table.setRowCount(len(self._rows))
        for row, r in enumerate(self._rows):
            dur = f"{int(r.duration_s // 60)}:{int(r.duration_s % 60):02d}"
            status = " · ".join(t for t, on in (("recording", r.recording), ("cached", r.cached)) if on)
            texts = (_start_text(r.start_ns, r.session_id), dur, str(r.messages), r.where, human_size(r.bytes),
                     human_size(r.video_bytes) if r.video_bytes else "—", status, r.label)
            tip = self._row_tip(r)
            for col, text in enumerate(texts):
                item = QTableWidgetItem(text)
                if col in RIGHT_COLS:
                    item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
                if col == HEADERS.index("Status") and r.recording:
                    item.setForeground(QColor(theme.OK))
                item.setToolTip(tip)
                self.table.setItem(row, col, item)
            if selected is not None and r.key == selected.key:
                self.table.selectRow(row)
        self._update_buttons()

    def _row_tip(self, r: Row) -> str:
        if r.local is not None:
            also = f"; also on {r.remote.host or 'the lab server'}" if r.remote is not None else ""
            return f"{r.session_id}: {r.local.path}{also}"
        s = r.remote
        assert s is not None
        head = f"{s.id} on {s.host or 'the lab server'}" + (", still recording" if s.recording else "")
        if s.path is not None:
            return f"{head}. A copy is in {s.path}; opening brings it up to date."
        return (f"{head}. Opening copies its manifest and bus.mcap ({human_size(s.bytes - s.video_bytes)}) into "
                f"{self.lab_cache_dir / robo_bus.namespace()}" + (", and its video with Open with video." if s.has_video
                                                                  else "."))

    def selected_row(self) -> Row | None:
        rows = self.table.selectionModel().selectedRows() if self.table.selectionModel() else []
        return self._rows[rows[0].row()] if rows and rows[0].row() < len(self._rows) else None

    def selected_session(self) -> reader.SessionInfo | RemoteSession | None:
        r = self.selected_row()
        return None if r is None else (r.local or r.remote)

    def _update_buttons(self) -> None:
        r = self.selected_row()
        idle = self._fetch is None
        self.open_btn.setEnabled(r is not None and idle)
        with_video = r is not None and r.local is None and r.remote is not None and r.remote.has_video
        if with_video:
            self.video_btn.setText(f"Open with video ({human_size(r.remote.video_bytes)})")
        self.video_btn.setVisible(with_video)
        self.video_btn.setEnabled(with_video and idle)
        self.live_btn.setEnabled(self._live is None)

    # viewer launchers
    def _command(self, *args: str) -> list[str]:
        return [sys.executable, "-m", "robo.logger.to_rerun", *args]

    def _show_error(self, text: str) -> None:
        self.error.setText(text)
        self.error.setVisible(bool(text))

    def _spawn(self, *args: str) -> subprocess.Popen | None:
        try:
            return subprocess.Popen(self._command(*args), stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        except OSError as exc:
            self._show_error(f"Could not start the Rerun launcher: {exc}")
            return None

    def _open_path(self, path: Path, session_id: str) -> None:
        p = self._spawn("--session", str(path))
        if p is not None:
            self._procs.append((p, f"session {session_id}"))

    def _on_open_clicked(self, *_args) -> None:
        self.open_selected()

    def _on_open_video_clicked(self, *_args) -> None:
        self.open_selected(video=True)

    def open_selected(self, video: bool = False) -> None:
        """Open the selected session: this machine's at once; the lab server's once a worker has copied it into
        the cache (with its video files when `video`)."""
        r = self.selected_row()
        if r is None or self._fetch is not None:
            return
        self._show_error("")
        if r.local is not None:
            self._open_path(r.local.path, r.session_id)
        elif r.remote is not None:
            self._start_fetch(r.remote, video)

    def _start_fetch(self, s: RemoteSession, video: bool) -> None:
        f = _Fetch(next(_tokens), s, video and s.has_video, threading.Event())
        self._fetch = f
        self.progress.setValue(0)
        self.progress.setFormat("")
        self.fetch_label.setText(f"Copying {s.id} from {s.host or 'the lab server'}"
                                 + (" with its video" if f.video else "") + "…")
        self._show_fetching(True)
        self._update_buttons()
        threading.Thread(target=_fetch_worker, name="history-lab-fetch", daemon=True,
                         args=(self._source, self.lab_cache_dir, s.id, f.video, f.cancel, f.token)).start()

    def cancel_fetch(self) -> None:
        """Stop the fetch in flight; what it copied stays in the cache, and the next Open resumes from there."""
        if self._fetch is not None:
            self._fetch.cancel.set()
            self.cancel_btn.setEnabled(False)
            self.fetch_label.setText(f"Cancelling the copy of {self._fetch.session.id}…")

    def _show_fetching(self, on: bool) -> None:
        self.fetch_row.setVisible(on)
        self.cancel_btn.setEnabled(on)
        self.fetch_box.setVisible(on or bool(self.fetch_label.text()))

    def _on_progress(self, token: int, p: labsessions.Progress) -> None:
        f = self._fetch
        if self._closed or f is None or token != f.token:
            return
        f.last = p
        self.progress.setValue(int(round(p.fraction * 1000)))
        self.progress.setFormat(f"{human_size(p.done)} of {human_size(p.total)}")
        if not f.cancel.is_set():
            self.fetch_label.setText(f"Copying {p.session_id} from {f.session.host or 'the lab server'}"
                                     + (f": {p.file}" if p.file else "…"))

    def _on_fetched(self, token: int, result: FetchResult) -> None:
        f = self._fetch
        if self._closed or f is None or token != f.token:
            return
        self._fetch = None
        if result.path is not None:
            self.fetch_label.setText("")
            self._open_path(result.path, f.session.id)
        elif result.cancelled:
            have = (f" ({human_size(f.last.done)} of {human_size(f.last.total)} copied)" if f.last is not None
                    else "")
            self.fetch_label.setText(f"Copy of {f.session.id} cancelled{have}: Open resumes it.")
        else:
            self.fetch_label.setText("")
            self._show_error(result.error)
        self._show_fetching(False)
        self.refresh()             # the next list marks a fetched session cached

    def open_live(self) -> None:
        if self._live is not None and self._live.poll() is None:
            return
        self._show_error("")
        self._live = self._spawn("--live")
        self._update_buttons()

    def _poll_procs(self) -> None:
        still = []
        for p, what in self._procs:
            if p.poll() is None:
                still.append((p, what))
            elif p.returncode != 0:
                self._show_error(f"Opening {what} failed (exit {p.returncode}): {(p.stderr.read() if p.stderr else '').strip()[-600:]}")
        self._procs = still
        if self._live is not None and self._live.poll() is not None:
            if self._live.returncode != 0:
                self._show_error(f"Live view exited ({self._live.returncode}): "
                                 f"{(self._live.stderr.read() if self._live.stderr else '').strip()[-600:]}")
            self._live = None
            self._update_buttons()

    def closeEvent(self, event: Any) -> None:
        self.shutdown()
        super().closeEvent(event)

    def shutdown(self) -> None:
        """Stop the timers, a fetch in flight (what it copied stays for the next one), the live stream (the viewer
        window it opened is closed by the user) and the lab query session. Returns at once."""
        if self._closed:
            return
        self._closed = True
        self._timer.stop()
        self._refresh_timer.stop()
        if self._fetch is not None:
            self._fetch.cancel.set()
        relay = _relay()
        for signal, slot in ((relay.listed, self._on_listed), (relay.progress, self._on_progress),
                             (relay.fetched, self._on_fetched)):
            try:
                signal.disconnect(slot)
            except TypeError:
                pass
        self._source.close()
        if self._live is not None and self._live.poll() is None:
            self._live.terminate()
