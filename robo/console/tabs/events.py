"""Events tab: the robot's Events, control changes, Stops and session Notes, newest last, filterable."""
from __future__ import annotations

import datetime as dt

from PyQt6.QtCore import QSortFilterProxyModel, Qt, pyqtSignal
from PyQt6.QtGui import QStandardItem, QStandardItemModel
from PyQt6.QtWidgets import (QAbstractItemView, QCheckBox, QComboBox, QHBoxLayout, QHeaderView, QLabel, QLineEdit,
                             QPushButton, QTableView, QVBoxLayout, QWidget)

import robo_v1_pb2 as pb
from robo.console import theme

MAX_ROWS = 5000
SEVERITY = {pb.SEVERITY_UNSPECIFIED: ("info", 1), pb.SEVERITY_INFO: ("info", 1),
            pb.SEVERITY_WARNING: ("warning", 2), pb.SEVERITY_ERROR: ("error", 3)}
SEV_COLOUR = {1: theme.MUTED, 2: theme.WARN, 3: theme.BAD}
LEVEL_ROLE = Qt.ItemDataRole.UserRole + 1
# An adapter's report that the robot's own controller restarted (the rover's roverd: the cause is in the text).
# The wheels stopped and the pan went to centre, whatever was commanded, so it is shown as an error however
# the adapter graded it.
FIRMWARE_RESTART = "FIRMWARE_RESTART"


def _time(header: pb.Header) -> str:
    ns = header.source_time_ns
    if not ns:
        return "—"
    t = dt.datetime.fromtimestamp(ns / 1e9)
    return t.strftime("%H:%M:%S.") + f"{t.microsecond // 1000:03d}" + ("" if header.synced else " *")


class _Filter(QSortFilterProxyModel):
    def __init__(self) -> None:
        super().__init__()
        self.min_level = 1
        self.text = ""

    def set(self, min_level: int, text: str) -> None:
        self.min_level, self.text = min_level, text.lower()
        self.invalidateFilter()

    def filterAcceptsRow(self, row: int, parent) -> bool:
        m = self.sourceModel()
        if (m.index(row, 0, parent).data(LEVEL_ROLE) or 1) < self.min_level:
            return False
        if not self.text:
            return True
        return any(self.text in (m.index(row, c, parent).data() or "").lower() for c in range(m.columnCount()))


class EventsTab(QWidget):
    note_requested = pyqtSignal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(8)
        bar = QHBoxLayout()
        bar.addWidget(QLabel("Show"))
        self.severity = QComboBox()
        self.severity.addItems(["all", "warnings and errors", "errors"])
        self.severity.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        bar.addWidget(self.severity)
        self.filter = QLineEdit()
        self.filter.setPlaceholderText("Filter by code or text…")
        self.filter.setClearButtonEnabled(True)
        self.filter.setMinimumWidth(260)
        bar.addWidget(self.filter)
        self.follow = QCheckBox("Follow newest")
        self.follow.setChecked(True)
        self.follow.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        bar.addWidget(self.follow)
        bar.addStretch(1)
        self.count = QLabel()
        self.count.setStyleSheet(f"color:{theme.MUTED};")
        bar.addWidget(self.count)
        clear = QPushButton("Clear")
        clear.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        clear.clicked.connect(self.clear)
        bar.addWidget(clear)
        lay.addLayout(bar)

        self.model = QStandardItemModel(0, 5)
        self.model.setHorizontalHeaderLabels(["Source time", "Severity", "From", "Code", "Text"])
        self.proxy = _Filter()
        self.proxy.setSourceModel(self.model)
        self.view = QTableView()
        self.view.setModel(self.proxy)
        self.view.verticalHeader().hide()
        self.view.verticalHeader().setDefaultSectionSize(24)
        self.view.setShowGrid(False)
        self.view.setAlternatingRowColors(True)
        self.view.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.view.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.view.setWordWrap(False)
        hh = self.view.horizontalHeader()
        for c, w in enumerate((120, 80, 110, 170)):
            hh.resizeSection(c, w)
        hh.setStretchLastSection(True)
        hh.setSectionResizeMode(4, QHeaderView.ResizeMode.Stretch)
        lay.addWidget(self.view, 1)
        hint = QLabel("Times are where the message originated; * marks a source whose clock is not known to be "
                      "synchronised.")
        hint.setStyleSheet(f"color:{theme.DIM}; font-size:11px;")
        lay.addWidget(hint)

        note = QHBoxLayout()
        self.note = QLineEdit()
        self.note.setPlaceholderText("Add a note to the session (Enter to send)…")
        self.note.returnPressed.connect(self._send_note)
        note.addWidget(self.note, 1)
        send = QPushButton("Add note")
        send.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        send.clicked.connect(self._send_note)
        note.addWidget(send)
        lay.addLayout(note)

        self.severity.currentIndexChanged.connect(self._refilter)
        self.filter.textChanged.connect(self._refilter)
        self._update_count()

    def _refilter(self) -> None:
        self.proxy.set(self.severity.currentIndex() + 1, self.filter.text())
        self._update_count()

    def _update_count(self) -> None:
        shown, total = self.proxy.rowCount(), self.model.rowCount()
        self.count.setText(f"{total} entries" if shown == total else f"{shown} of {total} entries")

    def _send_note(self) -> None:
        text = self.note.text().strip()
        if text:
            self.note_requested.emit(text)
            self.note.clear()

    def clear(self) -> None:
        self.model.removeRows(0, self.model.rowCount())
        self._update_count()

    def add(self, header: pb.Header, level: int, source: str, code: str, text: str) -> None:
        name = {1: "info", 2: "warning", 3: "error"}[level]
        items = [QStandardItem(_time(header)), QStandardItem(name), QStandardItem(source), QStandardItem(code),
                 QStandardItem(text)]
        colour = theme.qc(SEV_COLOUR[level])
        items[0].setData(level, LEVEL_ROLE)
        items[0].setData(header.source_time_ns, Qt.ItemDataRole.UserRole)
        items[1].setForeground(colour)
        items[3].setForeground(theme.qc(theme.TEXT if level == 1 else SEV_COLOUR[level]))
        for it in items:
            it.setToolTip(text)
        # newest last, ordered by source time
        ns = header.source_time_ns
        row = self.model.rowCount()
        while row > 0 and (self.model.item(row - 1, 0).data(Qt.ItemDataRole.UserRole) or 0) > ns:
            row -= 1
        self.model.insertRow(row, items)
        if self.model.rowCount() > MAX_ROWS:
            self.model.removeRows(0, self.model.rowCount() - MAX_ROWS)
        self._update_count()
        if self.follow.isChecked():
            self.view.scrollToBottom()

    # -- typed entry points ------------------------------------------------------------------------
    def add_event(self, ev: pb.Event) -> None:
        level = 3 if ev.code == FIRMWARE_RESTART else SEVERITY.get(ev.severity, ("info", 1))[1]
        self.add(ev.header, level, "robot", ev.code, ev.text)

    def add_stop(self, stop: pb.Stop, mine: bool) -> None:
        who = "this console" if mine else stop.sender_id
        self.add(stop.header, 2, who, "STOP SENT", stop.reason or "")

    def add_control(self, cs: pb.ControlState, text: str, level: int = 1) -> None:
        self.add(cs.header, level, "control", "CONTROL", text)

    def add_note(self, note: pb.Note) -> None:
        self.add(note.header, 1, note.author or "note", "NOTE", note.text)
