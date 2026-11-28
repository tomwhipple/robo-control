"""Which robot host the console's bus leads to: the startup rule and the Setup tab's "Robot connection" box.

At startup ROBO_ZENOH_CONNECT (set by the launcher for a simulated run) wins; otherwise the host saved per
robot (`robot_host`); otherwise multicast scouting finds the robot on the local network.
"""
from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Mapping

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import QFormLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QPushButton, QWidget

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.console import theme
from robo.console.settings import Settings
from robo.endpoints import ROBO_DEFAULT_PORT, robot_endpoint

HOST_KEY = "robot_host"
NOT_ATTACHED_S = 3.0
SIM_CONNECT, SIM_STARTING, SIM_CONNECTED = "Connect simulator", "Starting simulator…", "Simulator connected"

LAUNCHER, SAVED, LOCAL = "launcher", "saved", "local"


@dataclass
class StartupConnection:
    connect: list[str] | None   # for Bus(); None = from the environment
    scouting: bool | None
    source: str                 # LAUNCHER, SAVED or LOCAL
    text: str                   # what the Robot host field shows
    note: str = ""              # e.g. why a saved host was not used


def startup_connection(settings: Settings, env: Mapping[str, str] | None = None) -> StartupConnection:
    env = os.environ if env is None else env
    launcher = env.get("ROBO_ZENOH_CONNECT", "")
    if launcher:
        return StartupConnection(None, None, LAUNCHER, launcher)
    saved = str(settings.get(HOST_KEY) or "")
    if saved:
        try:
            endpoint = robot_endpoint(saved)
        except ValueError as err:
            return StartupConnection(None, None, LOCAL, "", f"saved robot host '{saved}' ignored: {err}")
        if endpoint:
            return StartupConnection([endpoint], False, SAVED, saved)
    return StartupConnection(None, None, LOCAL, "")


def describe_bus(bus: busmod.Bus) -> StartupConnection:
    """The StartupConnection an already-open bus corresponds to."""
    env_connect = busmod.env_connect()
    if bus.connect and bus.connect == env_connect:
        return StartupConnection(None, None, LAUNCHER, ",".join(env_connect))
    if bus.connect:
        return StartupConnection(None, None, SAVED, ",".join(bus.connect))
    return StartupConnection(None, None, LOCAL, "")


def _mono(lab: QLabel) -> QLabel:
    lab.setFont(theme.mono_font(11))
    lab.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
    lab.setWordWrap(True)
    return lab


class RobotConnectionBox(QGroupBox):
    """Where the robot is, and the field to point the console at another host.

    Emits apply_requested(text) with the field's (valid) text; "" means the local network. The window
    does the reconnect and reports back through set_busy() / set_failed() / show_attachment().
    """

    apply_requested = pyqtSignal(str)
    simulator_requested = pyqtSignal()

    def __init__(self, robot_id: str, controller_id: str, label: str, *, text: str = "",
                 launcher_set: bool = False, note: str = "", parent: QWidget | None = None) -> None:
        super().__init__("ROBOT CONNECTION", parent)
        self.robot_id = robot_id
        self._launcher_set = launcher_set
        self._busy = False
        self._starting_sim = False
        self._sim_attached = False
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

        self.field = QLineEdit(text)
        self.field.setPlaceholderText(f"empty: local network · rover.local, 192.168.2.31, host:{ROBO_DEFAULT_PORT}")
        self.field.setClearButtonEnabled(True)
        self.field.textEdited.connect(self._edited)
        self.field.returnPressed.connect(self._apply)
        form.addRow("Robot host", self.field)
        row = QHBoxLayout()
        self.connect_btn = QPushButton("Connect")
        self.local_btn = QPushButton("Use local network")
        self.sim_btn = QPushButton(SIM_CONNECT)
        self.sim_btn.setToolTip("Start the simulated robot (if it is not running) and attach to it. "
                                "Control is released first; it is not carried over.")
        for b in (self.connect_btn, self.local_btn):
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            row.addWidget(b)
        row.addStretch(1)
        self.connect_btn.clicked.connect(self._apply)
        self.local_btn.clicked.connect(self._clear)
        self.sim_btn.clicked.connect(self._connect_simulator)
        form.addRow("", row)
        self.sim_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        sim_row = QHBoxLayout()
        sim_row.addWidget(self.sim_btn)
        sim_row.addStretch(1)
        form.addRow("Simulator", sim_row)
        self.message = QLabel()
        self.message.setWordWrap(True)
        form.addRow("", self.message)
        if note:
            self._say(note, theme.WARN)
        elif launcher_set:
            self._say("(set by the launcher for this run)", theme.MUTED)

        for k, v in (("Namespace", busmod.namespace()), ("Robot id", robot_id), ("Controller id", controller_id),
                     ("Label", label)):
            form.addRow(k, _mono(QLabel(v)))

    # -- input -------------------------------------------------------------------------------------
    def _say(self, text: str, colour: str) -> None:
        self.message.setText(text)
        self.message.setStyleSheet(f"color:{colour};")

    def _edited(self, _text: str) -> None:
        self._say("", theme.MUTED)

    def _apply(self) -> None:
        if self._busy:
            return
        text = self.field.text().strip()
        try:
            endpoint = robot_endpoint(text)
        except ValueError as err:
            self._say(str(err), theme.BAD)
            return
        self._launcher_set = False
        self._say(f"connecting to {endpoint}…" if endpoint else "searching the local network…", theme.INFO)
        self.apply_requested.emit(text)

    def _clear(self) -> None:
        if self._busy:
            return
        self.field.clear()
        self._apply()

    def _connect_simulator(self) -> None:
        if self._busy or self._sim_attached:
            return
        self._launcher_set = False
        self._say("starting the simulator…", theme.INFO)
        self.simulator_requested.emit()

    # -- from the window ---------------------------------------------------------------------------
    def set_busy(self, busy: bool, *, starting_simulator: bool = False) -> None:
        self._busy = busy
        self._starting_sim = busy and starting_simulator
        self.connect_btn.setEnabled(not busy)
        self.local_btn.setEnabled(not busy)
        self._show_sim_button()

    def _show_sim_button(self) -> None:
        if self._sim_attached:
            self.sim_btn.setText(SIM_CONNECTED)
        else:
            self.sim_btn.setText(SIM_STARTING if self._starting_sim else SIM_CONNECT)
        self.sim_btn.setEnabled(not self._busy and not self._sim_attached)

    def set_failed(self, error: str) -> None:
        self._say(f"could not open the bus: {error}", theme.BAD)

    def set_failed_simulator(self, error: str) -> None:
        self._say(f"could not start the simulator: {error}", theme.BAD)

    def show_attachment(self, info: pb.Info | None, data_age_s: float | None, since_apply_s: float,
                        connect: list[str], scouting: bool) -> None:
        """data_age_s: since the last Info or State from the robot (None: none since attaching)."""
        target = ", ".join(connect)
        attached_now = data_age_s is not None and data_age_s < NOT_ATTACHED_S
        self._sim_attached = bool(attached_now and info is not None and info.simulated)
        self._show_sim_button()
        if self._busy:
            self.attached.setText(f"connecting to {target}…" if target else "switching to the local network…")
            self.attached.setStyleSheet(f"color:{theme.INFO};")
        elif data_age_s is not None and data_age_s < NOT_ATTACHED_S:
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
        elif since_apply_s < NOT_ATTACHED_S and data_age_s is None:
            self.attached.setText(f"waiting for {self.robot_id}…")
            self.attached.setStyleSheet(f"color:{theme.MUTED};")
        else:
            self.attached.setText(f"not attached — no data from {self.robot_id}")
            self.attached.setStyleSheet(f"color:{theme.WARN};")
        attached = data_age_s is not None and data_age_s < NOT_ATTACHED_S
        if target:
            if attached or self._busy or since_apply_s < NOT_ATTACHED_S:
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
            self.via.setText("no robot host and multicast off")
            self.via.setStyleSheet(f"color:{theme.WARN};")
        if self.message.text().startswith(("connecting to", "searching the local", "starting the simulator")) and not self._busy \
                and (attached or since_apply_s >= NOT_ATTACHED_S):
            self._say("", theme.MUTED)
