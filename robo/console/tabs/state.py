"""Current-state tab: the schematic and the actuator/sensor tables on the left, Perception on the right."""
from __future__ import annotations

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import (QAbstractItemView, QHBoxLayout, QHeaderView, QLabel, QSplitter, QTableWidget,
                             QTableWidgetItem, QVBoxLayout, QWidget)

import robo_v1_pb2 as pb
from robo.console import schematic, theme, tof
from robo.console.perception import PerceptionPane
from robo.console.seen import SensorsSeen
from robo.controller import RobotDescription

DASH = "—"
_WIDEST = ("no reading", "-0000.00", DASH)
ROWS_SHOWN = 7


def _table(headers: list[str], rows: int, names: list[str] = ()) -> QTableWidget:
    t = QTableWidget(rows, len(headers))
    t.setHorizontalHeaderLabels(headers)
    t.verticalHeader().hide()
    t.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    t.setSelectionMode(QAbstractItemView.SelectionMode.NoSelection)
    t.setFocusPolicy(Qt.FocusPolicy.NoFocus)
    t.setShowGrid(False)
    t.setAlternatingRowColors(True)
    t.verticalHeader().setDefaultSectionSize(26)
    hh = t.horizontalHeader()
    hh.setSectionResizeMode(QHeaderView.ResizeMode.Fixed)
    hh.setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
    hh.setMinimumSectionSize(40)
    # Value columns are sized once for their widest content, so a reading flipping between a number and
    # "no reading" never moves the column headers.
    fm = t.fontMetrics()
    widest = max(fm.horizontalAdvance(s) for s in _WIDEST)
    total = 0
    for c in range(1, len(headers)):
        w = max(widest, hh.fontMetrics().horizontalAdvance(headers[c])) + 20
        t.setColumnWidth(c, w)
        total += w
    # The name column never elides the longest name: the table is never narrower than that plus the rest.
    name_w = max([fm.horizontalAdvance(n) for n in [headers[0], *names]]) + 24
    t.setMinimumWidth(total + name_w + 2 * t.frameWidth())
    for r in range(rows):
        for c in range(len(headers)):
            item = QTableWidgetItem(DASH)
            item.setTextAlignment((Qt.AlignmentFlag.AlignLeft if c == 0 else Qt.AlignmentFlag.AlignRight)
                                  | Qt.AlignmentFlag.AlignVCenter)
            t.setItem(r, c, item)
    # A long table (the biped's 17 joints) shows ROWS_SHOWN rows and scrolls, so the schematic keeps its room.
    if rows > ROWS_SHOWN:
        t.setMinimumWidth(t.minimumWidth() + t.verticalScrollBar().sizeHint().width())
    _fit(t)
    return t


def _fit(t: QTableWidget) -> None:
    """The table is as tall as the rows it shows (a hidden row takes no room), up to ROWS_SHOWN; beyond that it scrolls."""
    rows = sum(1 for r in range(t.rowCount()) if not t.isRowHidden(r))
    t.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOn if rows > ROWS_SHOWN
                                 else Qt.ScrollBarPolicy.ScrollBarAsNeeded)
    t.setFixedHeight(30 + 26 * min(rows, ROWS_SHOWN) + 4)


def _set(t: QTableWidget, r: int, c: int, text: str, colour: str | None = None) -> None:
    item = t.item(r, c)
    if item.text() != text:
        item.setText(text)
    if colour is not None and item.data(Qt.ItemDataRole.UserRole) != colour:
        item.setData(Qt.ItemDataRole.UserRole, colour)
        item.setForeground(theme.qc(colour))


def _fmt(v: float, unit: str) -> str:
    return f"{v:.2f}" if unit == "V" else f"{v:.0f}" if abs(v) >= 10 or unit in ("pwm", "deg", "cm") else f"{v:.2f}"


class StateTab(QWidget):
    def __init__(self, description: RobotDescription, layout_mode: str = "inset",
                 parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.d = description
        split = QSplitter(Qt.Orientation.Horizontal)
        split.setChildrenCollapsible(False)
        split.setHandleWidth(12)

        left = QWidget()
        ll = QVBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)
        ll.setSpacing(10)
        self.schematic = schematic.create(description)
        # A schematic may say its robot reports joint positions only, `active` false being a fault
        # (the biped's): the table then leaves commanded and applied as dashes and marks faults red.
        self.measured_only = bool(getattr(self.schematic, "measured_only", False))
        ll.addWidget(self.schematic, 1)

        tables = QHBoxLayout()
        tables.setSpacing(10)
        self.act_rows = {a.name: i for i, a in enumerate(description.actuators)}
        self.actuators = _table(["Actuator", "Commanded", "Applied", "Measured", "Unit"], len(description.actuators),
                               [a.name for a in description.actuators])
        if self.measured_only:
            for col in (1, 2):        # Commanded, Applied: nothing to show
                self.actuators.setMinimumWidth(self.actuators.minimumWidth() - self.actuators.columnWidth(col))
                self.actuators.setColumnHidden(col, True)
        for a, i in self.act_rows.items():
            _set(self.actuators, i, 0, a)
            _set(self.actuators, i, 4, self.d.actuator(a).unit or "")
        self.sensor_rows = {s.name: i for i, s in enumerate(description.sensors)}
        extra = ["loop time", "deadline misses", "firmware link", "console tick", "console tick, worst"]
        self.sensors = _table(["Sensor", "Value", "Unit"], len(description.sensors) + len(extra),
                              [s.name for s in description.sensors] + extra)
        for s, i in self.sensor_rows.items():
            _set(self.sensors, i, 0, s)
            _set(self.sensors, i, 2, self.d.sensor(s).unit or "")
        # A sensor's row is there once the sensor has given a real reading (seen.py): the description alone is no proof
        self.seen = SensorsSeen(description.geometry)
        self.schematic.seen = self.seen
        for i in self.sensor_rows.values():
            self.sensors.setRowHidden(i, True)
        _fit(self.sensors)
        self.extra_rows = {name: len(description.sensors) + k for k, name in enumerate(extra)}
        for name, i in self.extra_rows.items():
            _set(self.sensors, i, 0, name, theme.MUTED)
            _set(self.sensors, i, 2, "" if name == "deadline misses" else "ms")
        tables.addWidget(self.actuators, 3, Qt.AlignmentFlag.AlignTop)
        tables.addWidget(self.sensors, 2, Qt.AlignmentFlag.AlignTop)
        ll.addLayout(tables)
        # The time-of-flight range sensor in one line (tof.status_line); shown once a frame has been heard from it
        self.tof_row = QWidget()
        tl = QHBoxLayout(self.tof_row)
        tl.setContentsMargins(0, 0, 0, 0)
        tl.setSpacing(10)
        caption = QLabel("TIME OF FLIGHT")
        caption.setObjectName("caption")
        self.tof_text = QLabel(DASH)
        self.tof_tip = ("the range sensor on the pan head: its frame size, the rate the robot takes frames at, the nearest "
                        "range the sensor vouches for, and how many zones have one")
        self.tof_text.setToolTip(self.tof_tip)
        tl.addWidget(caption)
        tl.addWidget(self.tof_text, 1)
        self.tof_row.hide()
        ll.addWidget(self.tof_row)

        self.perception = PerceptionPane(layout_mode=layout_mode)
        split.addWidget(left)
        split.addWidget(self.perception)
        split.setStretchFactor(0, 11)
        split.setStretchFactor(1, 10)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.addWidget(split)

    def show_tick(self, tick, nominal_ms: float) -> None:
        """The console's own command tick over the last few seconds (a TickSummary): its mean and worst
        interval. Amber when ticks run late, red when one took as long as three."""
        if not tick.count:
            return
        colour = theme.BAD if tick.worst_ms >= 3 * nominal_ms else theme.WARN if tick.late else theme.TEXT
        _set(self.sensors, self.extra_rows["console tick"], 1, f"{tick.mean_ms:.1f}",
             theme.WARN if abs(tick.mean_ms - nominal_ms) > 0.2 * nominal_ms else theme.TEXT)
        _set(self.sensors, self.extra_rows["console tick, worst"], 1, f"{tick.worst_ms:.0f}", colour)

    def forget(self) -> None:
        """Another robot answers: which sensors are there is to be shown again by its own readings."""
        self.seen.reset()
        for i in self.sensor_rows.values():
            self.sensors.setRowHidden(i, True)
            _set(self.sensors, i, 1, DASH, theme.TEXT)
        _fit(self.sensors)
        self.perception.set_overlay("", theme.TEXT)
        forget = getattr(self.schematic, "forget", None)    # optional on a schematic
        if forget is not None:
            forget()

    def set_tof_state(self, state) -> None:
        """Share the range sensor's switch and store (tof.TofState) with the videos and the schematic."""
        self.perception.set_tof_state(state)
        share = getattr(self.schematic, "set_tof_state", None)    # optional on a schematic
        if share is not None:
            share(state)

    def show_tof(self, status: tof.TofStatus, present: bool, basis: str = "") -> None:
        """The range sensor's line: hidden until a frame has been heard from it. `basis`: what its zones are placed with."""
        self.tof_row.setVisible(present)
        if not present:
            return
        tip = self.tof_tip + ("\n" + basis if basis else "")
        if tip != self.tof_text.toolTip():
            self.tof_text.setToolTip(tip)
        text, how = tof.status_line(status)
        colour = {"ok": theme.TEXT, "warn": theme.WARN, "bad": theme.BAD, "muted": theme.MUTED}[how]
        if text != self.tof_text.text():
            self.tof_text.setText(text)
        if self.tof_text.property("how") != how:
            self.tof_text.setProperty("how", how)
            self.tof_text.setStyleSheet(f"color:{colour};")

    def show_info(self, info: pb.Info | None) -> None:
        show = getattr(self.schematic, "show_info", None)    # optional on a schematic
        if show is not None:
            show(info)

    def show_state(self, st: pb.State | None) -> None:
        new = self.seen.note(st)
        self.schematic.show_state(st)
        if st is None:
            return
        if new:
            for name in new & self.sensor_rows.keys():
                self.sensors.setRowHidden(self.sensor_rows[name], False)
            _fit(self.sensors)
        for a in st.actuators:
            i = self.act_rows.get(a.name)
            if i is None:
                continue
            unit = self.d.actuator(a.name).unit
            _set(self.actuators, i, 0, a.name, theme.TEXT if a.active else theme.MUTED)
            if self.measured_only:
                # The adapter reports positions only (bipedd: the link carries no joint commands); there
                # an inactive joint is a faulted one.
                _set(self.actuators, i, 0, a.name, theme.TEXT if a.active else theme.BAD)
                _set(self.actuators, i, 3, _fmt(a.measured, unit) if a.has_measured else DASH,
                     theme.TEXT if a.active else theme.BAD)
                continue
            _set(self.actuators, i, 1, _fmt(a.commanded, unit), theme.COMMANDED)
            _set(self.actuators, i, 2, _fmt(a.applied, unit), theme.APPLIED if a.active else theme.TEXT)
            _set(self.actuators, i, 3, _fmt(a.measured, unit) if a.has_measured else DASH)
        for s in st.sensors:
            i = self.sensor_rows.get(s.name)
            if i is None:
                continue
            spec = self.d.sensor(s.name)
            colour = theme.TEXT
            if not s.valid:
                colour = theme.MUTED
            elif spec.warn_below is not None and s.value < spec.warn_below:
                colour = theme.WARN
            elif spec.warn_above is not None and s.value > spec.warn_above:
                colour = theme.WARN
            _set(self.sensors, i, 1, _fmt(s.value, spec.unit) if s.valid else "no reading", colour)
        _set(self.sensors, self.extra_rows["loop time"], 1, f"{st.loop_time_ms:.2f}")
        _set(self.sensors, self.extra_rows["deadline misses"], 1, str(st.deadline_misses),
             theme.BAD if st.deadline_misses else theme.TEXT)
        _set(self.sensors, self.extra_rows["firmware link"], 1, f"{st.firmware_link_age_ms:.0f}",
             theme.WARN if st.firmware_link_age_ms > 200 else theme.TEXT)
        rng = next((s for s in st.sensors if s.name == "range"), None)
        if rng is not None and "range" in self.seen:
            spec = self.d.sensor("range")
            slowed = "SLOWED" in st.flags
            if not rng.valid:
                self.perception.set_overlay("RANGE  no echo", theme.MUTED)
            else:
                warn = spec and spec.warn_below is not None and rng.value < spec.warn_below
                colour = theme.WARN if (slowed or warn) else theme.TEXT
                self.perception.set_overlay(f"RANGE  {rng.value:.0f} cm" + ("  ·  SLOWED" if slowed else ""),
                                            colour)
