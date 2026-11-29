"""History tab: recording status, recorded sessions, and launchers for the Rerun viewer."""
from __future__ import annotations

import datetime as dt
import socket
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

from PyQt6.QtCore import Qt, QTimer, pyqtSignal
from PyQt6.QtWidgets import (QAbstractItemView, QHBoxLayout, QHeaderView, QLabel, QPushButton, QTableWidget,
                             QTableWidgetItem, QVBoxLayout, QWidget)

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo.logger import reader
from robo.logger.recorder import default_sessions_dir

LOGGER_ABSENT_S = 3.0
REFRESH_MS = 5000
HEADERS = ["Start", "Duration", "Messages", "Label"]


class HistoryTab(QWidget):
    session_state = pyqtSignal(object)

    def __init__(self, description: Any, bus: robo_bus.Bus, parent: QWidget | None = None,
                 sessions_dir: str | Path | None = None) -> None:
        super().__init__(parent)
        self.description = description
        self.sessions_dir = Path(sessions_dir or default_sessions_dir()).expanduser()
        self._sessions: list[reader.SessionInfo] = []
        self._last_state: pb.SessionState | None = None
        self._last_state_at = 0.0
        self._procs: list[tuple[subprocess.Popen, str]] = []
        self._live: subprocess.Popen | None = None

        self.status = QLabel()
        self.path_label = QLabel(f"Sessions directory: {self.sessions_dir}")
        self.path_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.error = QLabel()
        self.error.setStyleSheet("color: #e5484d")
        self.error.setWordWrap(True)
        self.error.hide()
        self.table = QTableWidget(0, len(HEADERS))
        self.table.setHorizontalHeaderLabels(HEADERS)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.itemSelectionChanged.connect(self._update_buttons)
        self.table.itemDoubleClicked.connect(lambda *_: self.open_selected())

        self.refresh_btn = QPushButton("Refresh")
        self.open_btn = QPushButton("Open selected session in Rerun")
        self.live_btn = QPushButton("Open live view in Rerun")
        self.refresh_btn.clicked.connect(self.refresh)
        self.open_btn.clicked.connect(self.open_selected)
        self.live_btn.clicked.connect(self.open_live)
        buttons = QHBoxLayout()
        for b in (self.refresh_btn, self.open_btn, self.live_btn):
            buttons.addWidget(b)
        buttons.addStretch(1)
        lay = QVBoxLayout(self)
        for w in (self.status, self.table):
            lay.addWidget(w)
        lay.addLayout(buttons)
        lay.addWidget(self.error)
        lay.addWidget(self.path_label)

        self.session_state.connect(self._on_state)
        bus.subscribe(robo_bus.session_key("state"), lambda _k, m: self.session_state.emit(m), pb.SessionState)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(1000)
        self._refresh_timer = QTimer(self)
        self._refresh_timer.timeout.connect(self.refresh)
        self._refresh_timer.start(REFRESH_MS)
        self._render_status()
        self.refresh()

    # recording status
    def _on_state(self, msg: pb.SessionState) -> None:
        self._last_state, self._last_state_at = msg, time.monotonic()
        self._render_status()

    def _render_status(self) -> None:
        s = self._last_state
        if s is None or time.monotonic() - self._last_state_at > LOGGER_ABSENT_S:
            text, color = "No logger: nothing is being recorded", "#e5484d"
        else:
            # A logger on another machine (the lab server's service) writes its sessions there, not in the list below.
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
        selected = self.selected_session()
        self._sessions = reader.list_sessions(self.sessions_dir, robot=self.description.id)
        self.table.setRowCount(len(self._sessions))
        for row, s in enumerate(self._sessions):
            start = dt.datetime.fromtimestamp(s.start_ns / 1e9).strftime("%Y-%m-%d %H:%M:%S") if s.start_ns else s.session_id
            dur = f"{int(s.duration_s // 60)}:{int(s.duration_s % 60):02d}"
            for col, text in enumerate((start, dur, str(s.messages), s.label)):
                item = QTableWidgetItem(text)
                if col in (1, 2):
                    item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
                self.table.setItem(row, col, item)
            if selected is not None and s.path == selected.path:
                self.table.selectRow(row)
        self._update_buttons()

    def selected_session(self) -> reader.SessionInfo | None:
        rows = self.table.selectionModel().selectedRows() if self.table.selectionModel() else []
        return self._sessions[rows[0].row()] if rows and rows[0].row() < len(self._sessions) else None

    def _update_buttons(self) -> None:
        self.open_btn.setEnabled(self.selected_session() is not None)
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

    def open_selected(self) -> None:
        s = self.selected_session()
        if s is None:
            return
        self._show_error("")
        p = self._spawn("--session", str(s.path))
        if p is not None:
            self._procs.append((p, f"session {s.session_id}"))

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
        """Stop the timers and the live stream (the viewer window it opened is closed by the user)."""
        self._timer.stop()
        self._refresh_timer.stop()
        if self._live is not None and self._live.poll() is None:
            self._live.terminate()
