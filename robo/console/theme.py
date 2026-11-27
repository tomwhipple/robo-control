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

MODE_COLOURS = {"IDLE": "#64748b", "MOVING": OK, "BLOCKED": WARN, "LOW_PACK": BAD, "NO_LINK": BAD,
                "NO DATA": BAD}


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
QCheckBox::indicator {{ width: 16px; height: 16px; }}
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
