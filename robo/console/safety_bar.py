"""The always-visible bar: robot, state, control, link, pack, flags, game controller, recording, ARM (a robot
that is armed), HOME, STOP."""
from __future__ import annotations

from PyQt6.QtCore import QEvent, QSize, Qt, pyqtSignal
from PyQt6.QtWidgets import (QFrame, QHBoxLayout, QLabel, QPushButton, QScrollArea, QSizePolicy, QVBoxLayout,
                             QWidget)

from robo.console import theme
from robo.console.widgets import Cell, ElidedLabel, LevelBar, Pill, set_css

_SEVERITY = {theme.BAD: 0, theme.WARN: 1}


def flags_by_severity(flags: list[str]) -> list[str]:
    """The flags the bar shows, worst first (faults, then limits, then the rest), each group in order."""
    shown = [f for f in flags if theme.flag_colour(f) is not None]
    return sorted(shown, key=lambda f: _SEVERITY.get(theme.flag_colour(f), 2))


class FlagPills(QWidget):
    """The Flags cell's pills, worst first, as many as fit; the rest counted in a "+n" pill, with every
    flag in the tooltip. It asks for no more than its first pill and the count, so of the bar's cells it
    is the one that gives way; with room it grows to show them all (never wider than that)."""

    GAP = 4

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
        self.none = QLabel("none", self)
        self.none.setStyleSheet(f"color:{theme.MUTED}; font-size:13px;")
        self.more = Pill("+0", theme.DIM, self)
        self.more.hide()
        self._measure = Pill("+0", theme.DIM, self)
        self._measure.hide()
        self.pills: list[Pill] = []
        self.flags: list[str] = []

    def set_flags(self, flags: list[str]) -> None:
        for p in self.pills:
            p.hide()
            p.deleteLater()
        self.flags = list(flags)
        self.pills = [Pill(f, theme.flag_colour(f) or theme.DIM, self) for f in self.flags]
        self.setToolTip("\n".join(self.flags))
        self.setMaximumWidth(max(self.minimumSizeHint().width(), self.full_width()))
        self.updateGeometry()
        self._place()

    def _more_width(self, n: int) -> int:
        """The width of a "+n" pill, measured on a hidden one (the shown one keeps its text)."""
        self._measure.set(f"+{n}", theme.DIM, filled=False)
        return self._measure.sizeHint().width()

    def full_width(self) -> int:
        if not self.pills:
            return self.none.sizeHint().width()
        return sum(p.sizeHint().width() for p in self.pills) + self.GAP * (len(self.pills) - 1)

    def _height(self) -> int:
        return max([self.none.sizeHint().height(), self.more.sizeHint().height()]
                   + [p.sizeHint().height() for p in self.pills])

    def minimumSizeHint(self) -> QSize:
        if not self.pills:
            return QSize(self.none.sizeHint().width(), self._height())
        if len(self.pills) == 1:
            return QSize(self.pills[0].sizeHint().width(), self._height())
        return QSize(self._more_width(len(self.pills)), self._height())   # at the least, "+n" for them all

    def sizeHint(self) -> QSize:
        return self.minimumSizeHint()

    def resizeEvent(self, ev) -> None:
        super().resizeEvent(ev)
        self._place()

    def shown(self) -> list[str]:
        return [f for f, p in zip(self.flags, self.pills) if not p.isHidden()]

    def _place(self) -> None:
        h = self.height()
        self.none.setVisible(not self.pills)
        if not self.pills:
            self.more.hide()
            sz = self.none.sizeHint()
            self.none.setGeometry(0, (h - sz.height()) // 2, sz.width(), sz.height())
            return
        n = len(self.pills)
        k = n
        if self.full_width() > self.width():
            k = 0
            for i in range(n - 1, 0, -1):
                need = (sum(p.sizeHint().width() for p in self.pills[:i]) + self.GAP * i
                        + self._more_width(n - i))
                if need <= self.width():
                    k = i
                    break
        x = 0
        for i, p in enumerate(self.pills):
            if i < k:
                sz = p.sizeHint()
                p.setGeometry(x, (h - sz.height()) // 2, sz.width(), sz.height())
                p.show()
                x += sz.width() + self.GAP
            else:
                p.hide()
        if k < n:
            # In the colour of the worst flag it stands for (the list is worst first): a fault never hides.
            self.more.set(f"+{n - k}", theme.flag_colour(self.flags[k]) or theme.DIM, filled=False)
            sz = self.more.sizeHint()
            self.more.setGeometry(x, (h - sz.height()) // 2, sz.width(), sz.height())
            self.more.setToolTip("Not shown here: " + ", ".join(self.flags[k:])
                                 + "\n(every flag: the Flags cell's tooltip, and the Current state tab)")
            self.more.show()
            self.more.raise_()
        else:
            self.more.hide()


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
        # the whole of it in the tooltip); pills and buttons keep their full width. The holder's name and
        # the pad's name `yield`: they grow to their whole text only from room the Flags cell leaves.
        control = Cell("Control", floor=200, yields=True)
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
        lay.addWidget(control, 3)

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

        # The flags give way first: the cell asks for one pill and a "+n" count, and takes whatever room
        # the others leave, up to all its pills (stretch, capped by its maximum width).
        flags = Cell("Flags", floor=64)
        self.flag_pills = FlagPills()
        flags.body.addWidget(self.flag_pills, 1)
        self._flags: tuple[str, ...] | None = None
        self.flags_cell = flags
        lay.addWidget(flags, 100)       # spare room goes here first (up to its maximum), then the stretch

        # Never "GAME…": the short word when even the caption does not fit.
        pad = Cell("Gamepad", short="Pad", yields=True)
        pcol2 = QVBoxLayout()
        pcol2.setSpacing(2)
        self.pad = _value_label(13, elide=True)
        self.pad_sub = ElidedLabel()
        set_css(self.pad_sub, f"color:{theme.MUTED}; font-size:11px;")
        pcol2.addWidget(self.pad)
        pcol2.addWidget(self.pad_sub)
        pad.body.addLayout(pcol2)
        lay.addWidget(pad, 1)
        self.pad_cell = pad

        rec = Cell("Recording", yields=True)     # its pill never below its 9-character minimum
        self.rec = Pill("NO LOGGER", theme.WARN, elide_to=9)
        rec.body.addWidget(self.rec)
        lay.addWidget(rec, 1)
        # Room to spare goes by stretch, each cell up to its natural width: the flags first (100), then the
        # holder's name (3), then the pad's and the recording's (1); what is left over stays at the right.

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
        self.cells.installEventFilter(self)

    def _beside_strip(self) -> int:
        """What the bar takes beside the strip: ARM, HOME, STOP and the margins, all at their size hint
        (the strip takes the give)."""
        return self.layout().sizeHint().width() - self.strip.sizeHint().width()

    def _cells_least(self) -> int:
        """The cells at their smallest, the pad's caption at its short word."""
        pad = self.pad_cell
        short = pad.minimumSizeHint().width()
        return self.cells.minimumSizeHint().width() - max(pad.minimumWidth(), short) + short

    def needed_width(self) -> int:
        """The width at which every cell is whole at its smallest beside ARM, HOME and STOP: the window
        never goes below it (its text shortened, its flags down to a "+n", nothing cut off)."""
        return self._beside_strip() + self._cells_least()

    def _fit_pad_caption(self) -> None:
        """The pad's whole caption ("GAMEPAD") is held open whenever the cells have room for it at
        their smallest; only below that does it become its short word ("PAD"). Then the flags take the
        room that is left, before the pad's and the holder's names."""
        pad = self.pad_cell
        short = pad.minimumSizeHint().width()
        whole = pad.caption_width()
        room = self.width() - self._beside_strip()
        want = whole if room >= self._cells_least() - short + whole else 0
        if pad.minimumWidth() != want:
            pad.setMinimumWidth(want)

    def resizeEvent(self, ev) -> None:
        super().resizeEvent(ev)
        self._fit_pad_caption()

    def eventFilter(self, obj, ev) -> bool:
        # The cells' sizes settle after the bar's own resize (fonts and styles applied when shown, text
        # set): fit the pad's caption again whenever they ask for a new layout.
        if obj is self.cells and ev.type() == QEvent.Type.LayoutRequest:
            self._fit_pad_caption()
        return False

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
        self._fit_pad_caption()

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
        # MOVING is the state badge's job, ARMED the arm control's; this cell is for limits and faults,
        # worst first. SLOWED is a limit acting (the firmware caps forward speed by range), not a fault: amber.
        flags = flags_by_severity(flags)
        key = tuple(flags)
        if key == self._flags:
            return
        self._flags = key
        self.flag_pills.set_flags(flags)
        m = self.flags_cell.layout().contentsMargins()
        self.flags_cell.setMaximumWidth(max(self.flags_cell.minimumSizeHint().width(),
                                            self.flags_cell.sizeHint().width(),
                                            self.flag_pills.full_width() + m.left() + m.right()))
        self.flags_cell.setToolTip("\n".join(flags))
        self._fit_pad_caption()

    def set_pad(self, text: str, sub: str, colour: str) -> None:
        self.pad.setText(text)
        set_css(self.pad, f"font-size:13px; font-weight:700; color:{colour};")
        self.pad_sub.setText(sub)

    def set_recording(self, text: str, colour: str, filled: bool) -> None:
        self.rec.set(text, colour, filled)
