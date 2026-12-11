"""The Setup tab's "Robot connection" box: what this window is attached to, read-only, and this machine's lab
server endpoint for New Connection and the History tab.

A window is one connection for its whole life: its bus session comes from the environment it was started
with (docs/interfaces.md §1). Another robot or a simulator opens in a new window (New Connection…).
"""
from __future__ import annotations

import os
from pathlib import Path
from typing import Mapping

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QPushButton, QVBoxLayout,
                             QWidget)

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.console import theme
from robo.console.new_connection import (LAB_SERVER_ENV, LAB_SERVER_EXAMPLE, LAB_SERVER_KEY, lab_server_setting,
                                         parse_lab_server)
from robo.console.settings import Settings

NOT_ATTACHED_S = 3.0
NOT_USED = " It is not used: New Connection looks by multicast only, History on this window's bus."


def _mono(lab: QLabel) -> QLabel:
    lab.setFont(theme.mono_font(11))
    lab.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
    lab.setWordWrap(True)
    return lab


class RobotConnectionBox(QGroupBox):
    """Where the robot is and how this window reached it; New Connection… opens another window. Its Lab server
    field is this machine's (Settings.machine(config_base)), for every window: where New Connection also looks
    for the lab server's simulator service and the History tab for its session service. ROBO_LAB_SERVER in `env`
    (default: the process's) wins over it."""

    new_connection_requested = pyqtSignal()

    def __init__(self, robot_id: str, controller_id: str, label: str, parent: QWidget | None = None, *,
                 config_base: Path | None = None, env: Mapping[str, str] | None = None) -> None:
        super().__init__("ROBOT CONNECTION", parent)
        self.robot_id = robot_id
        self._config_base = config_base
        self._env = os.environ if env is None else env
        # A grid, with plain vertical boxes inside it, not form layouts: a form layout under-measures a row
        # whose text wraps, and in a narrow column the lines were then drawn over each other.
        grid = QGridLayout(self)
        grid.setVerticalSpacing(6)
        grid.setHorizontalSpacing(8)
        grid.setColumnStretch(1, 1)

        def add_row(name: str, field) -> None:
            r = grid.rowCount()
            if name:
                grid.addWidget(QLabel(name), r, 0, Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignTop)
            if isinstance(field, QWidget):
                grid.addWidget(field, r, 1)
            else:
                grid.addLayout(field, r, 1)

        self.attached = QLabel()
        self.attached.setWordWrap(True)
        self.attached.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.attached.setMinimumHeight(36)
        self.via = QLabel()
        self.via.setWordWrap(True)
        self.via.setStyleSheet(f"color:{theme.MUTED};")
        attached = QWidget()
        al = QVBoxLayout(attached)
        al.setContentsMargins(0, 0, 0, 0)
        al.setSpacing(2)
        al.addWidget(self.attached)
        al.addWidget(self.via)
        add_row("Attached to", attached)
        for k, v in (("Namespace", busmod.namespace()), ("Robot id", robot_id), ("Controller id", controller_id),
                     ("Label", label)):
            add_row(k, _mono(QLabel(v)))
        self.lab_server = QLineEdit(str(Settings.machine(config_base).get(LAB_SERVER_KEY) or ""))
        self.lab_server.setPlaceholderText(f"{LAB_SERVER_EXAMPLE}  (empty: multicast only)")
        self.lab_server.setClearButtonEnabled(True)
        self.lab_server.setToolTip("Where New Connection also looks for the lab server's simulators (port 7449) "
                                   "and History for its sessions (port 7450), besides multicast: tcp/host:port, "
                                   "comma-separated, both ports. Saved for this machine, every window. "
                                   f"{LAB_SERVER_ENV} in a console's environment wins over it.")
        self.lab_server.editingFinished.connect(self.save_lab_server)
        self.lab_server.textEdited.connect(self._on_lab_edited)
        self.lab_server_note = QLabel()
        self.lab_server_note.setWordWrap(True)
        lab = QWidget()
        ll = QVBoxLayout(lab)
        ll.setContentsMargins(0, 0, 0, 0)
        ll.setSpacing(2)
        ll.addWidget(self.lab_server)
        ll.addWidget(self.lab_server_note)
        add_row("Lab server", lab)
        self._lab_note(*self._lab_state())
        row = QHBoxLayout()
        self.new_btn = QPushButton("New Connection…")
        self.new_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.new_btn.setToolTip("Open another robot or a simulator in a new window (⌘N / Ctrl+N). "
                                "This window stays on its robot.")
        self.new_btn.clicked.connect(self.new_connection_requested)
        row.addWidget(self.new_btn)
        row.addStretch(1)
        add_row("", row)

    # -- the lab server ----------------------------------------------------------------------------
    def _lab_state(self) -> tuple[str, str]:
        """(text, colour) for the field as saved, the environment's value first."""
        if LAB_SERVER_ENV in self._env:
            ls = lab_server_setting(self._env, self._config_base)
            if ls.error:
                return ls.error + NOT_USED, theme.BAD
            what = ", ".join(ls.endpoints) if ls.endpoints else "empty: multicast only"
            return (f"{LAB_SERVER_ENV} ({what}) in this window's environment wins over the saved value."), theme.WARN
        ls = lab_server_setting({}, self._config_base)
        if ls.error:
            return ls.error + NOT_USED, theme.BAD
        if ls.endpoints:
            return (f"Saved for this machine: New Connection and History also look for the lab server at "
                    f"{', '.join(ls.endpoints)}."), theme.MUTED
        return "Empty: New Connection looks for the lab server by multicast, History on this window's bus.", theme.MUTED

    def _on_lab_edited(self, _text: str = "") -> None:
        self._lab_note(*self._lab_state(), edited=True)

    def _lab_note(self, text: str, colour: str, edited: bool = False) -> None:
        if edited:
            text, colour = "Enter saves it.", theme.MUTED
        self.lab_server_note.setText(text)
        self.lab_server_note.setStyleSheet(f"color:{colour}; font-size:11px;")

    def save_lab_server(self) -> bool:
        """Save the field for this machine if it is valid; a value that is not stays unsaved and says why."""
        text = self.lab_server.text().strip()
        try:
            endpoints = parse_lab_server(text)
        except ValueError as err:
            self._lab_note(f"Not saved: {err}. Give tcp/host:port, comma-separated ({LAB_SERVER_EXAMPLE}).",
                           theme.BAD)
            return False
        value = ",".join(endpoints) or None
        settings = Settings.machine(self._config_base)
        if settings.get(LAB_SERVER_KEY) != value:
            settings.set(LAB_SERVER_KEY, value)
        if self.lab_server.text() != (value or ""):
            self.lab_server.setText(value or "")
        self._lab_note(*self._lab_state())
        return True

    def show_attachment(self, info: pb.Info | None, data_age_s: float | None, since_start_s: float,
                        connect: list[str], scouting: bool) -> None:
        """data_age_s: since the last Info or State from the robot (None: none yet)."""
        target = ", ".join(connect)
        attached = data_age_s is not None and data_age_s < NOT_ATTACHED_S
        if attached:
            if info is not None and (info.hostname or info.endpoints):
                where = info.hostname or "unknown host"
                if info.endpoints:
                    where += "\n" + ", ".join(info.endpoints)
            elif info is not None:
                where = f"{self.robot_id} (its adapter does not say which host it is on)"
            else:
                where = f"{self.robot_id} (waiting for its Info)"
            if info is not None and info.simulated:
                where = "SIMULATOR · " + where
            self.attached.setText(where)
            self.attached.setStyleSheet(f"color:{theme.OK};")
        elif since_start_s < NOT_ATTACHED_S and data_age_s is None:
            self.attached.setText(f"waiting for {self.robot_id}…")
            self.attached.setStyleSheet(f"color:{theme.MUTED};")
        else:
            self.attached.setText(f"not attached — no data from {self.robot_id}")
            self.attached.setStyleSheet(f"color:{theme.WARN};")
        if target:
            if attached or since_start_s < NOT_ATTACHED_S:
                self.via.setText(f"direct: {target}")
                self.via.setStyleSheet(f"color:{theme.MUTED};")
            else:
                self.via.setText(f"no robot answered at {target}")
                self.via.setStyleSheet(f"color:{theme.WARN};")
        elif scouting:
            self.via.setText("found on the local network (multicast)" if attached
                             else "searching the local network (multicast)")
            self.via.setStyleSheet(f"color:{theme.MUTED};")
        else:
            self.via.setText("no robot endpoint and multicast off")
            self.via.setStyleSheet(f"color:{theme.WARN};")
