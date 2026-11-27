"""Small shared widgets: badges, captioned cells, a level bar, notice strips."""
from __future__ import annotations

from PyQt6.QtCore import QRectF, Qt, pyqtSignal
from PyQt6.QtGui import QPainter
from PyQt6.QtWidgets import QFrame, QHBoxLayout, QLabel, QPushButton, QSizePolicy, QVBoxLayout, QWidget

from robo.console import theme


def set_css(w: QWidget, css: str) -> None:
    """setStyleSheet only on change: restyling is not free and the bar refreshes at 10 Hz."""
    if w.property("_css") != css:
        w.setProperty("_css", css)
        w.setStyleSheet(css)


class Pill(QLabel):
    def __init__(self, text: str = "", colour: str = theme.DIM, parent: QWidget | None = None,
                 size: int = 11) -> None:
        super().__init__(text, parent)
        self._size = size
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setSizePolicy(QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Fixed)
        self._key: tuple | None = None
        self.set(text, colour)

    def set(self, text: str, colour: str, filled: bool = True) -> None:
        key = (text, colour, filled)
        if key == self._key:
            return
        self._key = key
        self.setText(text)
        if filled:
            fg = "#101216" if colour in (theme.WARN, theme.OK, theme.COMMANDED) else "#ffffff"
            css = f"background:{colour}; color:{fg}; border:1px solid {colour};"
        else:
            css = f"background:transparent; color:{colour}; border:1px solid {colour};"
        self.setStyleSheet(f"QLabel {{ {css} border-radius:9px; padding:2px 9px; font-weight:800; "
                           f"font-size:{self._size}px; letter-spacing:0.5px; }}")


class Cell(QFrame):
    """A captioned block of the safety bar."""

    def __init__(self, caption: str, parent: QWidget | None = None, first: bool = False) -> None:
        super().__init__(parent)
        if not first:
            self.setObjectName("cell")
        outer = QVBoxLayout(self)
        outer.setContentsMargins(14, 4, 14, 4)
        outer.setSpacing(4)
        cap = QLabel(caption.upper())
        cap.setObjectName("caption")
        outer.addWidget(cap)
        self.body = QHBoxLayout()
        self.body.setSpacing(8)
        self.body.setContentsMargins(0, 0, 0, 0)
        outer.addLayout(self.body)
        outer.addStretch(1)


class LevelBar(QWidget):
    """A thin horizontal bar of value within [lo, hi]."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setFixedHeight(6)
        self.setMinimumWidth(70)
        self._frac, self._colour = 0.0, theme.DIM

    def set(self, frac: float, colour: str) -> None:
        frac = max(0.0, min(1.0, frac))
        if (frac, colour) != (self._frac, self._colour):
            self._frac, self._colour = frac, colour
            self.update()

    def paintEvent(self, _ev) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = QRectF(self.rect())
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(theme.qc(theme.PANEL_2))
        p.drawRoundedRect(r, 3, 3)
        p.setBrush(theme.qc(self._colour))
        p.drawRoundedRect(QRectF(r.x(), r.y(), r.width() * self._frac, r.height()), 3, 3)


class Notice(QFrame):
    """A full-width coloured strip with a message and optional buttons."""

    action = pyqtSignal()
    dismissed = pyqtSignal()

    def __init__(self, colour: str, action_text: str = "", dismissable: bool = False,
                 parent: QWidget | None = None) -> None:
        super().__init__(parent)
        dark = colour in (theme.WARN,)
        fg = "#15171b" if dark else "#ffffff"
        self.setStyleSheet(f"QFrame {{ background:{colour}; border-radius:6px; }} "
                           f"QLabel {{ color:{fg}; background:transparent; font-weight:700; font-size:14px; }} "
                           f"QPushButton {{ background:rgba(0,0,0,0.25); color:{fg}; border:1px solid "
                           f"rgba(0,0,0,0.35); padding:4px 12px; }}")
        lay = QHBoxLayout(self)
        lay.setContentsMargins(14, 6, 8, 6)
        self.label = QLabel()
        self.label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        lay.addWidget(self.label, 1)
        if action_text:
            self.button = QPushButton(action_text)
            self.button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            self.button.clicked.connect(self.action)
            lay.addWidget(self.button)
        if dismissable:
            close = QPushButton("Dismiss")
            close.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            close.clicked.connect(self.dismissed)
            close.clicked.connect(self.hide)
            lay.addWidget(close)
        self.hide()

    def show_text(self, text: str) -> None:
        if self.label.text() != text:
            self.label.setText(text)
        if not self.isVisible():
            self.show()
