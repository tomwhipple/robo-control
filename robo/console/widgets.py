"""Small shared widgets: badges, captioned cells, a level bar, notice strips."""
from __future__ import annotations

from PyQt6.QtCore import QEvent, QRectF, QSize, Qt, pyqtSignal
from PyQt6.QtGui import QPainter
from PyQt6.QtWidgets import QFrame, QHBoxLayout, QLabel, QPushButton, QSizePolicy, QVBoxLayout, QWidget

from robo.console import theme


def set_css(w: QWidget, css: str) -> None:
    """setStyleSheet only on change: restyling is not free and the bar refreshes at 10 Hz."""
    if w.property("_css") != css:
        w.setProperty("_css", css)
        w.setStyleSheet(css)


class ElidedLabel(QLabel):
    """A label that shortens its text with an ellipsis when it has less room than the text needs, and
    then carries the whole text as its tooltip. It asks for the full width and gives way down to
    `min_chars` characters, so a row of them shares out a narrow window instead of overlapping."""

    def __init__(self, text: str = "", parent: QWidget | None = None, min_chars: int = 6, short: str = "") -> None:
        super().__init__(parent)
        # `short`: a whole word to show instead of an ellipsis when the text does not fit (a caption's
        # short form); it is then also the least the label asks for.
        self._full, self._min_chars, self._tip, self._short = "", min_chars, "", short
        self.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Preferred)
        self.setText(text)

    def setText(self, text: str) -> None:
        self._full = text
        self.updateGeometry()
        self._fit()

    def fullText(self) -> str:
        return self._full

    def setToolTip(self, tip: str) -> None:      # what to show when nothing is cut off
        self._tip = tip
        self._fit()

    def _fit(self) -> None:
        shown = self.fontMetrics().elidedText(self._full, Qt.TextElideMode.ElideRight, max(self.width(), 1))
        if shown != self._full and self._short:
            shown = self._short
        super().setText(shown)
        super().setToolTip(self._full if shown != self._full else self._tip)

    def resizeEvent(self, ev) -> None:
        super().resizeEvent(ev)
        self._fit()

    def changeEvent(self, ev) -> None:           # a style sheet changes the font after construction
        super().changeEvent(ev)
        if ev.type() in (QEvent.Type.FontChange, QEvent.Type.StyleChange):
            self.updateGeometry()
            self._fit()

    def sizeHint(self) -> QSize:
        fm = self.fontMetrics()
        return QSize(fm.horizontalAdvance(self._full) + 2, fm.height())

    def minimumSizeHint(self) -> QSize:
        fm = self.fontMetrics()
        if self._short:
            return QSize(fm.horizontalAdvance(self._short) + 2, fm.height())
        return QSize(min(self.sizeHint().width(), fm.horizontalAdvance("x" * self._min_chars)), fm.height())


class Pill(QLabel):
    def __init__(self, text: str = "", colour: str = theme.DIM, parent: QWidget | None = None,
                 size: int = 11, floor: int = 0, elide_to: int = 0) -> None:
        super().__init__(text, parent)
        self._size = size
        self._floor = floor      # never narrower than this, and never narrower than its text
        # A pill with free text (a session id) may instead give way down to this many characters,
        # ending in an ellipsis, with the whole text in its tooltip.
        self._elide_to = elide_to
        self._full, self._tip = text, ""
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setSizePolicy(QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Fixed)
        self._key: tuple | None = None
        self.set(text, colour)

    def set(self, text: str, colour: str, filled: bool = True) -> None:
        key = (text, colour, filled)
        if key == self._key:
            return
        self._key = key
        self._full = text
        self.setText(text)
        if filled:
            fg = "#101216" if colour in (theme.WARN, theme.OK, theme.COMMANDED) else "#ffffff"
            css = f"background:{colour}; color:{fg}; border:1px solid {colour};"
        else:
            css = f"background:transparent; color:{colour}; border:1px solid {colour};"
        self.setStyleSheet(f"QLabel {{ {css} border-radius:9px; padding:2px 9px; font-weight:800; "
                           f"font-size:{self._size}px; letter-spacing:0.5px; }}")
        self.updateGeometry()
        self._fit()

    def fullText(self) -> str:
        return self._full

    def setToolTip(self, tip: str) -> None:
        self._tip = tip
        if not self._elide_to:
            super().setToolTip(tip)
        self._fit()

    def _chrome(self) -> int:
        """The width of the padding and border round the text."""
        return 2 * (9 + 1)

    def _text_width(self, text: str) -> int:
        return self.fontMetrics().horizontalAdvance(text) + int(0.5 * len(text)) + 2    # letter-spacing 0.5

    def _fit(self) -> None:
        if not self._elide_to:
            return
        shown, room = self._full, self.width() - self._chrome()
        while len(shown) > 1 and self._text_width(shown + ("" if shown == self._full else "…")) > room:
            shown = shown[:-1]
        shown = self._full if shown == self._full else shown.rstrip() + "…"
        if shown != self.text():
            self.setText(shown)
        super().setToolTip(self._full if shown != self._full else self._tip)

    def resizeEvent(self, ev) -> None:
        super().resizeEvent(ev)
        self._fit()

    def sizeHint(self) -> QSize:
        height = super().sizeHint().height()
        return QSize(max(self._text_width(self._full) + self._chrome(), self._floor), height)

    def minimumSizeHint(self) -> QSize:      # a pill is not readable cut short, unless it was made to give way
        hint = self.sizeHint()
        if not self._elide_to or len(self._full) <= self._elide_to:
            return hint
        return QSize(self._text_width(self._full[:self._elide_to] + "…") + self._chrome(), hint.height())


class Cell(QFrame):
    """A captioned block of the safety bar."""

    def __init__(self, caption: str, parent: QWidget | None = None, first: bool = False, floor: int = 0,
                 short: str = "", yields: bool = False) -> None:
        super().__init__(parent)
        self._floor = floor      # at least this wide, so the cell does not jump about as its text changes
        # A cell whose text is only descriptive (who holds control, the pad's name) `yields`: it asks for
        # no more than its whole caption, and grows towards its natural width (never past it) only from
        # the room its row has spare (give it a stretch), after the cells that carry a state.
        self._yields = yields
        if not first:
            self.setObjectName("cell")
        outer = QVBoxLayout(self)
        outer.setContentsMargins(10, 4, 10, 4)
        outer.setSpacing(4)
        cap = ElidedLabel(caption.upper(), min_chars=4, short=short.upper())
        self._caption = cap
        cap.setObjectName("caption")
        outer.addWidget(cap)
        self.body = QHBoxLayout()
        self.body.setSpacing(8)
        self.body.setContentsMargins(0, 0, 0, 0)
        outer.addLayout(self.body)
        outer.addStretch(1)

    # A floor, unlike setMinimumWidth, cannot undercut what the contents need.
    def natural_size(self) -> QSize:
        hint = super().sizeHint()
        # The layout's own hint stops at what a short pill in the body can fill, and the caption, which
        # may shorten, does not hold it open: with room, the cell asks for its whole caption.
        m = self.layout().contentsMargins()
        caption = self._caption.sizeHint().width() + m.left() + m.right()
        return QSize(max(hint.width(), self._floor, caption), hint.height())

    def caption_width(self) -> int:
        """The cell's width with its whole caption."""
        m = self.layout().contentsMargins()
        return self._caption.sizeHint().width() + m.left() + m.right()

    def sizeHint(self) -> QSize:
        natural = self.natural_size()
        if not self._yields:
            return natural
        return QSize(max(self.minimumSizeHint().width(), self.caption_width()), natural.height())

    def event(self, ev) -> bool:
        handled = super().event(ev)
        if self._yields and ev.type() in (QEvent.Type.LayoutRequest, QEvent.Type.Polish):
            cap = max(self.natural_size().width(), self.minimumSizeHint().width())
            if self.maximumWidth() != cap:
                self.setMaximumWidth(cap)
        return handled

    def minimumSizeHint(self) -> QSize:
        hint = super().minimumSizeHint()
        return QSize(max(hint.width(), self._floor), hint.height())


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
