"""The Setup tab's "Robot connection" box: what this window is attached to, read-only.

A window is one connection for its whole life: its bus session comes from the environment it was started
with (docs/interfaces.md §1). Another robot or a simulator opens in a new window (New Connection…).
"""
from __future__ import annotations

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import QFormLayout, QGroupBox, QHBoxLayout, QLabel, QPushButton, QWidget

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.console import theme

NOT_ATTACHED_S = 3.0


def _mono(lab: QLabel) -> QLabel:
    lab.setFont(theme.mono_font(11))
    lab.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
    lab.setWordWrap(True)
    return lab


class RobotConnectionBox(QGroupBox):
    """Where the robot is and how this window reached it; New Connection… opens another window."""

    new_connection_requested = pyqtSignal()

    def __init__(self, robot_id: str, controller_id: str, label: str, parent: QWidget | None = None) -> None:
        super().__init__("ROBOT CONNECTION", parent)
        self.robot_id = robot_id
        form = QFormLayout(self)
        form.setVerticalSpacing(6)
        form.setLabelAlignment(Qt.AlignmentFlag.AlignRight)

        self.attached = QLabel()
        self.attached.setWordWrap(True)
        self.attached.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.attached.setMinimumHeight(36)
        self.via = QLabel()
        self.via.setWordWrap(True)
        self.via.setStyleSheet(f"color:{theme.MUTED};")
        attached = QWidget()
        al = QFormLayout(attached)
        al.setContentsMargins(0, 0, 0, 0)
        al.setVerticalSpacing(2)
        al.addRow(self.attached)
        al.addRow(self.via)
        form.addRow("Attached to", attached)
        for k, v in (("Namespace", busmod.namespace()), ("Robot id", robot_id), ("Controller id", controller_id),
                     ("Label", label)):
            form.addRow(k, _mono(QLabel(v)))
        row = QHBoxLayout()
        self.new_btn = QPushButton("New Connection…")
        self.new_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.new_btn.setToolTip("Open another robot or a simulator in a new window (⌘N / Ctrl+N). "
                                "This window stays on its robot.")
        self.new_btn.clicked.connect(self.new_connection_requested)
        row.addWidget(self.new_btn)
        row.addStretch(1)
        form.addRow("", row)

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
