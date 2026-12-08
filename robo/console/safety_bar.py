"""The always-visible bar: robot, state, control, link, pack, flags, game controller, recording, ARM (a robot
that is armed), HOME, STOP."""
from __future__ import annotations

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (QFrame, QHBoxLayout, QLabel, QPushButton, QScrollArea, QSizePolicy, QVBoxLayout,
                             QWidget)

from robo.console import theme
from robo.console.widgets import Cell, ElidedLabel, LevelBar, Pill, set_css


def _value_label(size: int = 15, bold: bool = True, elide: bool = False) -> QLabel:
    lab = ElidedLabel() if elide else QLabel()
    lab.setStyleSheet(f"font-size:{size}px; font-weight:{700 if bold else 500};")
    return lab


class SafetyBar(QFrame):
    stop_clicked = pyqtSignal()
    home_clicked = pyqtSignal()
    take_clicked = pyqtSignal()
    release_clicked = pyqtSignal()
    arm_clicked = pyqtSignal()

    def __init__(self, robot_name: str, robot_id: str, kind: str, parent: QWidget | None = None, *,
                 arm: bool = False) -> None:
        super().__init__(parent)
        self.setObjectName("safetybar")
        outer = QHBoxLayout(self)
        outer.setContentsMargins(6, 8, 10, 8)
        outer.setSpacing(0)
        # The cells live in a strip that is cut off at its right edge when the window cannot hold them
        # all at their smallest: a cell may then be out of sight, but nothing is ever drawn over another
        # control, and HOME and STOP, outside the strip, keep their place.
        self.cells = QWidget()
        lay = QHBoxLayout(self.cells)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        strip = QScrollArea()
        strip.setWidgetResizable(True)
        strip.setFrameShape(QFrame.Shape.NoFrame)
        strip.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        strip.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        strip.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        strip.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        strip.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }")
        strip.setWidget(self.cells)
        self.strip = strip
        outer.addWidget(strip, 1)

        ident = Cell("Robot", first=True)
        col = QVBoxLayout()
        col.setSpacing(2)
        row = QHBoxLayout()
        row.setSpacing(8)
        self.name = QLabel(robot_name)
        set_css(self.name, "font-size:22px; font-weight:800;")
        self.sim = Pill("SIM", theme.SIM)
        self.sim.hide()
        row.addWidget(self.name)
        row.addWidget(self.sim)
        row.addStretch(1)
        col.addLayout(row)
        sub = ElidedLabel(f"{robot_id} · {kind}")
        sub.setStyleSheet(f"color:{theme.MUTED}; font-size:11px;")
        col.addWidget(sub)
        ident.body.addLayout(col)
        lay.addWidget(ident)

        state = Cell("State")
        self.mode = Pill("NO DATA", theme.BAD, size=14, floor=96)
        scol = QVBoxLayout()
        scol.setSpacing(3)
        scol.addWidget(self.mode)
        self.at_home = Pill("AT HOME", theme.HOME, size=10)
        self.at_home.setToolTip("The robot is in its home state")
        keep = self.at_home.sizePolicy()
        keep.setRetainSizeWhenHidden(True)
        self.at_home.setSizePolicy(keep)
        self.at_home.hide()
        scol.addWidget(self.at_home, 0, Qt.AlignmentFlag.AlignLeft)
        state.body.addLayout(scol)
        lay.addWidget(state)

        # Text that says who and what gives way first in a narrow window (shortened with an ellipsis,
        # the whole of it in the tooltip); pills and buttons keep their full width.
        control = Cell("Control", floor=200)
        ccol = QVBoxLayout()
        ccol.setSpacing(2)
        self.holder = _value_label(15, elide=True)
        self.holder_sub = ElidedLabel()
        set_css(self.holder_sub, f"color:{theme.MUTED}; font-size:11px;")
        ccol.addWidget(self.holder)
        ccol.addWidget(self.holder_sub)
        control.body.addLayout(ccol, 1)
        self.take = QPushButton("TAKE CONTROL")
        self.take.setObjectName("take")
        self.take.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.take.setMinimumWidth(130)
        self.take.clicked.connect(self._take_or_release)
        control.body.addWidget(self.take)
        lay.addWidget(control)

        link = Cell("Link")
        self.link = _value_label(15)
        self.link.setMinimumWidth(64)
        link.body.addWidget(self.link)
        lay.addWidget(link)

        pack = Cell("Pack")
        pcol = QVBoxLayout()
        pcol.setSpacing(4)
        self.pack = _value_label(15)
        self.pack_bar = LevelBar()
        pcol.addWidget(self.pack)
        pcol.addWidget(self.pack_bar)
        pack.body.addLayout(pcol)
        lay.addWidget(pack)

        flags = Cell("Flags", floor=108)
        self.flags_row = QHBoxLayout()
        self.flags_row.setSpacing(4)
        flags.body.addLayout(self.flags_row)
        self._flags: tuple[str, ...] | None = None
        self.flags_cell = flags
        lay.addWidget(flags)

        pad = Cell("Game controller")
        pcol2 = QVBoxLayout()
        pcol2.setSpacing(2)
        self.pad = _value_label(13, elide=True)
        self.pad_sub = ElidedLabel()
        set_css(self.pad_sub, f"color:{theme.MUTED}; font-size:11px;")
        pcol2.addWidget(self.pad)
        pcol2.addWidget(self.pad_sub)
        pad.body.addLayout(pcol2)
        lay.addWidget(pad)

        rec = Cell("Recording")
        self.rec = Pill("NO LOGGER", theme.WARN, elide_to=9)
        rec.body.addWidget(self.rec)
        lay.addWidget(rec)

        lay.addStretch(1)
        lay = outer
        # ARM / DISARM, for a robot with an `arm` channel: apart from the cells, like HOME and STOP, so it
        # is never cut off. The pill above it is the robot's own word (State.flags ARMED), not the setpoint.
        self.arm: QPushButton | None = None
        self.arm_state: Pill | None = None
        if arm:
            acol = QVBoxLayout()
            acol.setSpacing(3)
            acol.setContentsMargins(0, 0, 0, 0)
            self.arm_state = Pill("NO DATA", theme.BAD, size=10, floor=86)
            acol.addWidget(self.arm_state, 0, Qt.AlignmentFlag.AlignHCenter)
            self.arm = QPushButton("ARM")
            self.arm.setObjectName("arm")
            self.arm.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            self.arm.setMinimumSize(96, 36)
            self.arm.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
            self.arm.clicked.connect(self.arm_clicked)
            self.arm.setEnabled(False)
            acol.addWidget(self.arm, 0, Qt.AlignmentFlag.AlignHCenter)
            lay.addLayout(acol)
            lay.addSpacing(12)
        self.home = QPushButton("HOME")
        self.home.setObjectName("home")
        self.home.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.home.setMinimumSize(78, 44)
        self.home.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
        self.home.clicked.connect(self.home_clicked)
        self.home.setEnabled(False)
        lay.addWidget(self.home, 0, Qt.AlignmentFlag.AlignVCenter)
        lay.addSpacing(14)
        self.stop = QPushButton("STOP")
        self.stop.setObjectName("stop")
        self.stop.setToolTip("Stop the robot (Space or Esc). Works without holding control.")
        self.stop.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.stop.setMinimumSize(144, 64)
        self.stop.clicked.connect(self.stop_clicked)
        lay.addWidget(self.stop)
        self._holding = False
        self._fit_strip()

    def _fit_strip(self) -> None:
        self.strip.setFixedHeight(self.cells.sizeHint().height())

    def _take_or_release(self) -> None:
        (self.release_clicked if self._holding else self.take_clicked).emit()

    # -- setters -----------------------------------------------------------------------------------
    def set_simulated(self, sim: bool) -> None:
        self.sim.setVisible(sim)

    def set_mode(self, mode: str | None) -> None:
        if mode is None:
            self.mode.set("NO DATA", theme.BAD, filled=False)
            self.mode.setToolTip("no State from the robot for a second")
        else:
            self.mode.set(mode, theme.MODE_COLOURS.get(mode, theme.INFO))
            self.mode.setToolTip(theme.MODE_TEXT.get(mode, ""))

    def set_arm(self, enabled: bool, arm_next: bool, state: str, colour: str, filled: bool, tooltip: str) -> None:
        """The robot's arm state (`state`, in `colour`), and the button: ARM when `arm_next`, else DISARM."""
        if self.arm is None or self.arm_state is None:
            return
        self.arm_state.set(state, colour, filled)
        text = "ARM" if arm_next else "DISARM"
        if self.arm.text() != text:
            self.arm.setText(text)
        if self.arm.isEnabled() != enabled:
            self.arm.setEnabled(enabled)
        if self.arm.toolTip() != tooltip:
            self.arm.setToolTip(tooltip)
            self.arm_state.setToolTip(tooltip)

    def set_control(self, text: str, sub: str, colour: str, holding: bool) -> None:
        self.holder.setText(text)
        set_css(self.holder, f"font-size:15px; font-weight:700; color:{colour};")
        self.holder_sub.setText(sub)
        if holding != self._holding or not self.take.text():
            self._holding = holding
            self.take.setText("RELEASE" if holding else "TAKE CONTROL")
            self.take.setObjectName("" if holding else "take")
            self.take.style().unpolish(self.take)
            self.take.style().polish(self.take)

    def set_home(self, enabled: bool, tooltip: str, at_home: bool) -> None:
        if self.home.isEnabled() != enabled:
            self.home.setEnabled(enabled)
        if self.home.toolTip() != tooltip:
            self.home.setToolTip(tooltip)
        if self.at_home.isHidden() == at_home:
            self.at_home.setVisible(at_home)

    def set_link(self, age_s: float | None) -> None:
        if age_s is None:
            self.link.setText("—")
            colour = theme.BAD
        else:
            ms = age_s * 1000
            self.link.setText(f"{ms:.0f} ms" if ms < 10000 else f"{age_s:.0f} s")
            colour = theme.OK if ms < 250 else theme.WARN if ms < 1000 else theme.BAD
        set_css(self.link, f"font-size:15px; font-weight:700; color:{colour};")

    def set_pack(self, volts: float | None, lo: float, hi: float, nominal: float | None) -> None:
        if volts is None:
            self.pack.setText("—")
            self.pack_bar.set(0, theme.DIM)
            set_css(self.pack, f"font-size:15px; font-weight:700; color:{theme.MUTED};")
            return
        warn_at = lo + 0.15 * (hi - lo)
        colour = theme.BAD if volts < lo else theme.WARN if volts < warn_at else theme.OK
        self.pack.setText(f"{volts:.2f} V")
        set_css(self.pack, f"font-size:15px; font-weight:700; color:{colour};")
        self.pack_bar.set((volts - lo) / (hi - lo) if hi > lo else 0, colour)
        self.pack_bar.setToolTip(f"{lo:.1f} V … {hi:.1f} V" + (f", nominal {nominal:.1f} V" if nominal else ""))

    def set_flags(self, flags: list[str]) -> None:
        # MOVING is the state badge's job, ARMED the arm control's; this cell is for limits and faults.
        flags = [f for f in flags if theme.flag_colour(f) is not None]
        key = tuple(flags)
        if key == self._flags:
            return
        self._flags = key
        while self.flags_row.count():
            w = self.flags_row.takeAt(0).widget()
            if w:
                w.deleteLater()
        if not flags:
            none = QLabel("none")
            none.setStyleSheet(f"color:{theme.MUTED}; font-size:13px;")
            self.flags_row.addWidget(none)
        for f in flags:
            # SLOWED is a limit acting (the firmware caps forward speed by range), not a fault: amber.
            self.flags_row.addWidget(Pill(f, theme.flag_colour(f) or theme.DIM))

    def set_pad(self, text: str, sub: str, colour: str) -> None:
        self.pad.setText(text)
        set_css(self.pad, f"font-size:13px; font-weight:700; color:{colour};")
        self.pad_sub.setText(sub)

    def set_recording(self, text: str, colour: str, filled: bool) -> None:
        self.rec.set(text, colour, filled)
