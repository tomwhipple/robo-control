"""The safety bar lays out without one control drawn over another, at any width."""
from __future__ import annotations

import pytest
from PyQt6.QtCore import QPoint, QRect
from PyQt6.QtWidgets import QHBoxLayout, QLabel, QPushButton, QWidget

from robo.console import theme
from robo.console.safety_bar import SafetyBar
from robo.console.widgets import ElidedLabel, Pill
from robo.console.window import ConsoleWindow

WINDOW_MARGINS = 20      # the central widget's left and right margins round the bar

TYPICAL = dict(mode="LOW_PACK", holder=("Free", "nobody holds control"), flags=["LOW_PACK"],
               pad=("none bound", "keyboard only · Setup tab"), rec="idle — not recording")
CROWDED = dict(mode="LOW_PACK", holder=("console tw@Toms-MacBook-Pro-26", "human · since 12:41:07"),
               flags=["LOW_PACK", "SLOWED", "CMD_TIMEOUT"],
               pad=("Xbox One Wireless Controller", "bound · dead-man RB"), rec="Recording 20261129-194733Z-rover")


def make_bar(qtbot, width: int, content: dict, arm: bool = False) -> SafetyBar:
    """arm: the biped's bar, with its ARM control (armed, so the button says DISARM, the wider word)."""
    host = QWidget()
    qtbot.addWidget(host)
    lay = QHBoxLayout(host)
    lay.setContentsMargins(0, 0, 0, 0)
    bar = SafetyBar(*(("Biped", "biped", "biped") if arm else ("Rover", "rover", "diff_drive")), arm=arm)
    lay.addWidget(bar)
    bar.host = host      # the test owns the window through the bar it gets back
    bar.set_simulated(True)      # the SIM pill, the widest the robot cell gets
    if arm:
        bar.set_arm(True, False, "ARMED", theme.OK, True, "Disarm")
    bar.set_mode(content["mode"])
    bar.set_home(False, "", True)
    bar.set_control(*content["holder"], theme.MUTED, False)
    bar.set_link(0.036)
    bar.set_pack(5.73, 10.5, 12.6, 11.1)
    bar.set_flags(content["flags"])
    bar.set_pad(*content["pad"], theme.MUTED)
    bar.set_recording(content["rec"], theme.DIM, False)
    host.setFixedSize(width, 140)
    host.show()
    qtbot.waitExposed(host)
    qtbot.wait(50)
    return bar


def shown(bar: SafetyBar) -> list[tuple[QWidget, QRect]]:
    """Each label and button with the part of it that is actually on screen, in the bar's coordinates."""
    out = []
    for w in bar.findChildren(QWidget):
        if isinstance(w, (QLabel, QPushButton)) and w.isVisible():
            part = w.visibleRegion().boundingRect()
            if not part.isEmpty():
                out.append((w, QRect(w.mapTo(bar, part.topLeft()), part.size())))
    return out


def overlaps(bar: SafetyBar) -> list[str]:
    rects = shown(bar)
    return [f"{a.text()!r} over {b.text()!r}" for i, (a, ra) in enumerate(rects) for b, rb in rects[i + 1:]
            if ra.intersects(rb)]


def whole(bar: SafetyBar, w: QWidget) -> bool:
    return w.visibleRegion().boundingRect().size() == w.size() and w.mapTo(bar, QPoint(0, 0)).x() + w.width() <= bar.width()


@pytest.mark.parametrize("content", [TYPICAL, CROWDED], ids=["typical", "crowded"])
@pytest.mark.parametrize("width", [800, 1000, ConsoleWindow.MIN_WIDTH - WINDOW_MARGINS, 1440 - WINDOW_MARGINS, 1900])
def test_nothing_is_drawn_over_anything_else(qtbot, width, content):
    bar = make_bar(qtbot, width, content)
    assert overlaps(bar) == []
    assert whole(bar, bar.stop) and whole(bar, bar.home), "STOP and HOME keep their place at any width"
    for w, _ in shown(bar):
        if isinstance(w, QPushButton) or (isinstance(w, Pill) and whole(bar, w)):
            assert w.width() >= w.minimumSizeHint().width(), f"{w.text()!r} is squeezed"


BIPED = dict(mode="STAND", holder=("console tw@Toms-MacBook-Pro-26", "human · since 12:41:07"),
             flags=["RUN", "PWR_LITE", "PWR_SERVO_EN", "ARMED", "BATT_WARN", "SERVO_ERR"],
             pad=("Xbox One Wireless Controller", "bound · dead-man RB"), rec="idle — not recording")


FALLEN = dict(BIPED, mode="BENCH", flags=["CAL_OK", "DISARMED_FALL", "PWR_LITE", "BATT_WARN", "SERVO_ERR"],
              rec="NO LOGGER")


@pytest.mark.parametrize("content", [BIPED, FALLEN], ids=["armed", "fallen"])
@pytest.mark.parametrize("width", [ConsoleWindow.MIN_WIDTH - WINDOW_MARGINS, 1440 - WINDOW_MARGINS, 1900])
def test_the_arm_control_has_its_own_place_and_nothing_overlaps(qtbot, width, content):
    bar = make_bar(qtbot, width, content, arm=True)
    assert overlaps(bar) == []
    for w in (bar.stop, bar.home, bar.arm, bar.arm_state):
        assert whole(bar, w), f"{w.text()!r} is cut off"
    assert bar.arm.text() == "DISARM" and bar.arm_state.text() == "ARMED"
    assert bar.arm.width() >= bar.arm.minimumSizeHint().width()
    # ARM is outside the cells strip, apart from STOP and HOME, never inside a cell that can be squeezed.
    assert not bar.cells.isAncestorOf(bar.arm)
    assert bar.arm.mapTo(bar, QPoint(0, 0)).x() + bar.arm.width() < bar.home.mapTo(bar, QPoint(0, 0)).x()


def test_the_biped_flags_shown_are_the_ones_that_matter(qtbot):
    bar = make_bar(qtbot, 1900, BIPED, arm=True)
    pills = {p.text(): p for p in bar.cells.findChildren(Pill) if p.isVisible() and p is not bar.rec}
    assert "ARMED" not in pills and "RUN" not in pills and "PWR_LITE" not in pills, "shown elsewhere or routine"
    assert f"background:{theme.WARN}" in pills["BATT_WARN"].styleSheet()
    assert f"background:{theme.BAD}" in pills["SERVO_ERR"].styleSheet()


@pytest.mark.parametrize("mode,colour", [("BENCH", None), ("LIVE", theme.OK), ("STAND", theme.INFO),
                                         ("RELAX", theme.WARN), ("VLAND", theme.WARN), ("ESTOP", theme.BAD),
                                         ("VSAFE", theme.BAD), ("FALLEN", theme.BAD), ("IDLE", None),
                                         ("MOVING", None), ("LOW_PACK", None)])
def test_every_mode_has_a_colour_and_words(qtbot, mode, colour):
    assert mode in theme.MODE_COLOURS and theme.MODE_TEXT.get(mode)
    if colour is not None:
        assert theme.MODE_COLOURS[mode] == colour
    bar = make_bar(qtbot, 1440 - WINDOW_MARGINS, dict(TYPICAL, mode=mode), arm=True)
    assert bar.mode.text() == mode and bar.mode.toolTip() == theme.MODE_TEXT[mode]


def test_the_rovers_bar_has_no_arm_control(qtbot):
    bar = make_bar(qtbot, 1000, TYPICAL)
    assert bar.arm is None and bar.arm_state is None
    bar.set_arm(True, True, "ARMED", theme.OK, True, "")      # harmless on a robot without arming


def test_slowed_is_a_limit_in_amber_not_a_fault_in_red(qtbot):
    """SLOWED is the firmware capping forward speed by range, not a fault: an amber pill, and a MOVING badge."""
    bar = make_bar(qtbot, 1000, dict(TYPICAL, mode="MOVING", flags=["MOVING", "SLOWED"]))
    [pill] = [w for w in bar.findChildren(Pill) if w.text() == "SLOWED"]
    assert f"background:{theme.WARN}" in pill.styleSheet()
    assert theme.BAD not in pill.styleSheet()
    assert bar.mode.text() == "MOVING"


def test_the_minimum_window_shows_every_cell(qtbot):
    """At the console's minimum width the usual content fits: nothing is cut off at the strip's edge, the
    pills that carry a state are whole, and only descriptive text is shortened."""
    bar = make_bar(qtbot, ConsoleWindow.MIN_WIDTH - WINDOW_MARGINS, TYPICAL)
    for w in bar.findChildren(QWidget):
        if isinstance(w, (QLabel, QPushButton)) and w.isVisible():
            assert whole(bar, w), f"{w.text()!r} is cut off"
    assert whole(bar, bar.take)
    assert bar.mode.text() == "LOW_PACK"
    assert [p.text() for p in bar.cells.findChildren(Pill) if p.isVisible() and p is not bar.rec] == [
        "SIM", "LOW_PACK", "AT HOME", "LOW_PACK"]


def test_with_room_nothing_is_shortened(qtbot):
    """How much room that takes depends on the platform's font: on macOS the usual content is whole at
    the default 1440 px window; the offscreen platform's font is a little wider."""
    bar = make_bar(qtbot, 1900, TYPICAL)
    cut = [w.fullText() for w in bar.findChildren(QWidget)
           if isinstance(w, (ElidedLabel, Pill)) and w.isVisible() and w.text() != w.fullText()]
    assert cut == []


def test_a_short_pill_does_not_shorten_its_cells_caption(qtbot):
    bar = make_bar(qtbot, 1900, dict(TYPICAL, rec="REC"))
    captions = [w for w in bar.findChildren(ElidedLabel) if w.objectName() == "caption"]
    assert "RECORDING" in [w.fullText() for w in captions]
    assert [w.fullText() for w in captions if w.text() != w.fullText()] == []


def test_shortened_text_keeps_the_whole_of_it_in_the_tooltip(qtbot):
    bar = make_bar(qtbot, 1000, CROWDED)
    assert bar.holder.text() != bar.holder.fullText() and bar.holder.text().endswith("…")
    assert bar.holder.toolTip() == "console tw@Toms-MacBook-Pro-26"
    assert bar.rec.text().endswith("…") and bar.rec.toolTip() == "Recording 20261129-194733Z-rover"
