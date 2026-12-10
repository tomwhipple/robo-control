"""Colours and the dark theme. Green = OK, amber = warning, red = stop or fault."""
from __future__ import annotations

from PyQt6.QtGui import QColor, QFont, QPalette
from PyQt6.QtWidgets import QApplication

BG = "#16181d"
PANEL = "#1e2128"
PANEL_2 = "#252932"
BORDER = "#323743"
TEXT = "#e6e8ee"
MUTED = "#8b93a5"
DIM = "#5d6577"
OK = "#3ec46d"
WARN = "#f0b429"
BAD = "#ef4444"
INFO = "#4ea1ff"
COMMANDED = "#5ad1ff"   # commanded values: outline / ghost
APPLIED = "#3ec46d"     # applied values: filled
IDLE_FILL = "#4b5263"
SIM = "#a78bfa"
HOME = "#2dd4bf"        # the HOME command and the at-home indicator

ARM = "#f59e0b"         # the ARM / DISARM control: making a robot live is not a STOP and not a HOME

# State.mode: the rover's (roverd) and the biped's link states (bipedd). Green = driving, grey = at rest,
# blue = armed and holding, amber = a limit or a wind-down, red = stopped hard, fallen, no link.
MODE_COLOURS = {"IDLE": "#64748b", "MOVING": OK, "LOW_PACK": BAD, "NO_LINK": BAD,
                "NO DATA": BAD,
                "BENCH": "#64748b", "LIVE": OK, "STAND": INFO, "RELAX": WARN, "VLAND": WARN,
                "ESTOP": BAD, "VSAFE": BAD, "FALLEN": BAD}
# What each mode means, for the State pill's tooltip.
MODE_TEXT = {
    "IDLE": "stopped, ready to drive",
    "MOVING": "driving",
    "LOW_PACK": "the pack is below its minimum: nothing drives",
    "NO_LINK": "the adapter hears nothing from the robot's control board",
    "BENCH": "benched: not armed, the link commands nothing (ARM to walk)",
    "LIVE": "armed and walking on the commands",
    "STAND": "armed, standing: no command for 250 ms, or none yet since arming",
    "RELAX": "armed, relaxing: no command for 5 s, the servos let go",
    "ESTOP": "E-stopped: torque released (take control again, then ARM)",
    "VLAND": "battery guard: landing, the robot is lowering itself",
    "VSAFE": "battery guard: safe, the robot has stopped on a flat pack",
    "FALLEN": "fallen: torque off, the run is over",
}


def flag_colour(flag: str) -> str | None:
    """A State flag's pill colour, or None for a flag the bar does not show (what another cell already
    says, or a state that is fine). Red: a fault or a refusal; amber: a limit acting; grey: the rest."""
    if flag in HIDDEN_FLAGS:
        return None
    if flag in BAD_FLAGS or "FAULT" in flag or flag.startswith("REFUSED_"):
        return BAD
    if flag in WARN_FLAGS:
        return WARN
    return DIM


# MOVING is the state badge's, ARMED the arm control's; RUN, CAL_OK, ACCEPTED and the power board's
# normal bits (bipedd) say that all is well.
HIDDEN_FLAGS = frozenset({"MOVING", "ARMED", "RUN", "CAL_OK", "ACCEPTED", "NONE", "PWR_LITE", "PWR_SERVO_EN",
                          "PWR_RAIL_VALID"})
BAD_FLAGS = frozenset({"LOW_PACK", "ESTOP", "PWR_ESTOP", "PWR_ESTOP_LATCHED", "SERVO_ERR", "NO_BOARD", "NO_CAL",
                       "BATT_SAFE", "DISARMED_FALL", "DISARMED_FLAIL", "RAIL_DOWN", "HOME_NO_CAL",
                       "HOME_LOW_BATT", "HOME_BUS_FAILED", "HOME_NOT_REACHED"})
# SLOWED: the rover's firmware capping forward speed by range, a limit, not a fault.
WARN_FLAGS = frozenset({"SLOWED", "BATT_WARN", "BATT_LANDING", "STOPPED", "HOMING", "HOME_PENDING"})


def qc(hex_colour: str, alpha: int = 255) -> QColor:
    c = QColor(hex_colour)
    c.setAlpha(alpha)
    return c


STYLE = f"""
QWidget {{ background: {BG}; color: {TEXT}; font-size: 13px; }}
QToolTip {{ background: {PANEL_2}; color: {TEXT}; border: 1px solid {BORDER}; }}
QTabWidget::pane {{ border: 1px solid {BORDER}; border-radius: 6px; top: -1px; background: {BG}; }}
QTabBar::tab {{ background: transparent; color: {MUTED}; padding: 8px 18px; border: none;
               border-bottom: 2px solid transparent; font-weight: 600; }}
QTabBar::tab:selected {{ color: {TEXT}; border-bottom: 2px solid {INFO}; }}
QTabBar::tab:hover {{ color: {TEXT}; }}
QPushButton {{ background: {PANEL_2}; border: 1px solid {BORDER}; border-radius: 6px; padding: 6px 14px;
              color: {TEXT}; font-weight: 600; }}
QPushButton:hover {{ background: #2e3340; }}
QPushButton:pressed {{ background: #363c4b; }}
QPushButton:disabled {{ color: {DIM}; }}
QPushButton:checked {{ background: #24364f; border-color: {INFO}; }}
QFrame#safetybar QPushButton#take, QPushButton#take {{ background: #1f4f8f; border-color: #2e6fc4; }}
QFrame#safetybar QPushButton#take:hover {{ background: #2862ad; }}
QFrame#safetybar QPushButton#stop {{ background: #c81e1e; border: 2px solid #ff6b6b; border-radius: 10px; color: white;
                   font-size: 22px; font-weight: 800; letter-spacing: 2px; }}
QFrame#safetybar QPushButton#stop:hover {{ background: #e02424; }}
QFrame#safetybar QPushButton#stop:pressed {{ background: #9b1c1c; }}
QFrame#safetybar QPushButton#home {{ background: #16302d; border: 2px solid {HOME}; border-radius: 8px; color: {HOME};
                   font-size: 15px; font-weight: 800; letter-spacing: 1px; padding: 4px 10px; }}
QFrame#safetybar QPushButton#home:hover {{ background: #1c3f3a; }}
QFrame#safetybar QPushButton#home:pressed {{ background: #0f2421; }}
QFrame#safetybar QPushButton#home:disabled {{ background: {PANEL_2}; border-color: {BORDER}; color: {DIM}; }}
QFrame#safetybar QPushButton#arm {{ background: #33270b; border: 2px solid {ARM}; border-radius: 8px; color: {ARM};
                   font-size: 15px; font-weight: 800; letter-spacing: 1px; padding: 4px 10px; }}
QFrame#safetybar QPushButton#arm:hover {{ background: #45340f; }}
QFrame#safetybar QPushButton#arm:pressed {{ background: #241b08; }}
QFrame#safetybar QPushButton#arm:disabled {{ background: {PANEL_2}; border-color: {BORDER}; color: {DIM}; }}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox {{ background: {PANEL_2}; border: 1px solid {BORDER};
              border-radius: 5px; padding: 5px 8px; selection-background-color: {INFO}; }}
QLineEdit:focus, QComboBox:focus {{ border-color: {INFO}; }}
QComboBox QAbstractItemView {{ background: {PANEL_2}; border: 1px solid {BORDER}; }}
QTableView, QTableWidget, QListWidget {{ background: {PANEL}; alternate-background-color: #1b1e24;
              border: 1px solid {BORDER}; border-radius: 6px; gridline-color: {BORDER}; }}
QTableView::item, QListWidget::item {{ padding: 2px 6px; }}
QListWidget::item:selected, QTableView::item:selected {{ background: #24364f; color: {TEXT}; }}
QHeaderView::section {{ background: {PANEL}; color: {MUTED}; border: none; border-bottom: 1px solid {BORDER};
              padding: 5px 8px; font-weight: 600; font-size: 11px; text-transform: uppercase; }}
QGroupBox {{ border: 1px solid {BORDER}; border-radius: 8px; margin-top: 14px; padding: 12px 10px 10px 10px;
            background: {PANEL}; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 12px; padding: 0 6px; color: {MUTED};
                   font-weight: 700; font-size: 11px; }}
QGroupBox QWidget {{ background: transparent; }}
QGroupBox QLineEdit, QGroupBox QComboBox {{ background: {PANEL_2}; }}
QCheckBox::indicator {{ width: 14px; height: 14px; border: 1px solid {MUTED}; border-radius: 4px; background: {PANEL_2}; }}
QCheckBox::indicator:checked {{ background: {INFO}; border-color: {INFO}; }}
QCheckBox::indicator:disabled {{ border-color: {BORDER}; background: {PANEL}; }}
QCheckBox::indicator:checked:disabled {{ background: {DIM}; border-color: {DIM}; }}
QCheckBox:disabled {{ color: {DIM}; }}
QSlider::groove:horizontal {{ height: 6px; background: {PANEL_2}; border-radius: 3px; }}
QSlider::sub-page:horizontal {{ background: {INFO}; border-radius: 3px; }}
QSlider::handle:horizontal {{ background: {TEXT}; width: 14px; margin: -5px 0; border-radius: 7px; }}
QSplitter::handle {{ background: {BG}; }}
QScrollBar:vertical {{ background: {BG}; width: 10px; }}
QScrollBar::handle:vertical {{ background: {BORDER}; border-radius: 4px; min-height: 24px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height: 0; }}
QLabel#caption {{ color: {MUTED}; font-size: 10px; font-weight: 700; letter-spacing: 1px; background: transparent; }}
QFrame#safetybar {{ background: {PANEL}; border: 1px solid {BORDER}; border-radius: 8px; }}
QFrame#safetybar QLabel, QFrame#safetybar QFrame {{ background: transparent; }}
QFrame#safetybar QPushButton {{ background: {PANEL_2}; }}
QFrame#cell {{ border-left: 1px solid {BORDER}; }}
"""


def apply(app: QApplication) -> None:
    app.setStyle("Fusion")
    pal = QPalette()
    for role, colour in ((QPalette.ColorRole.Window, BG), (QPalette.ColorRole.WindowText, TEXT),
                         (QPalette.ColorRole.Base, PANEL), (QPalette.ColorRole.AlternateBase, PANEL_2),
                         (QPalette.ColorRole.Text, TEXT), (QPalette.ColorRole.Button, PANEL_2),
                         (QPalette.ColorRole.ButtonText, TEXT), (QPalette.ColorRole.Highlight, INFO),
                         (QPalette.ColorRole.HighlightedText, "#ffffff"), (QPalette.ColorRole.ToolTipBase, PANEL_2),
                         (QPalette.ColorRole.ToolTipText, TEXT), (QPalette.ColorRole.PlaceholderText, DIM)):
        pal.setColor(role, QColor(colour))
    app.setPalette(pal)
    app.setStyleSheet(STYLE)


def mono_font(size: int = 12) -> QFont:
    f = QFont("Menlo")
    f.setStyleHint(QFont.StyleHint.Monospace)
    f.setPointSize(size)
    return f
