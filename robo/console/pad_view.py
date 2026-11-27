"""A live drawing of a game controller's sticks, triggers and buttons."""
from __future__ import annotations

from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QFont, QPainter, QPen
from PyQt6.QtWidgets import QSizePolicy, QWidget

from robo.console import theme
from robo.console.gamepad import PadSnapshot


class PadView(QWidget):
    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.snap: PadSnapshot | None = None
        self.highlight: dict[str, str] = {}   # control -> colour (mapped roles)
        self.setMinimumSize(360, 210)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def show_snapshot(self, snap: PadSnapshot | None) -> None:
        if snap is None and self.snap is None:
            return
        self.snap = snap
        self.update()

    def _b(self, name: str) -> bool:
        return bool(self.snap and self.snap.buttons.get(name))

    def _a(self, name: str) -> float:
        return self.snap.axes.get(name, 0.0) if self.snap else 0.0

    def paintEvent(self, _ev) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        s = min(w / 360, h / 210)
        p.translate((w - 360 * s) / 2, (h - 210 * s) / 2)
        p.scale(s, s)
        f = QFont()
        f.setPixelSize(9)
        f.setBold(True)
        p.setFont(f)
        p.setPen(QPen(theme.qc(theme.BORDER), 2))
        p.setBrush(theme.qc(theme.PANEL_2))
        p.drawRoundedRect(QRectF(20, 40, 320, 150), 60, 60)
        # triggers and shoulders
        for x, trig, sh in ((40, "lefttrigger", "leftshoulder"), (250, "righttrigger", "rightshoulder")):
            v = max(0.0, self._a(trig))
            p.setPen(QPen(theme.qc(theme.BORDER), 1))
            p.setBrush(theme.qc(theme.PANEL))
            p.drawRoundedRect(QRectF(x, 2, 70, 12), 4, 4)
            p.setBrush(theme.qc(theme.INFO))
            p.setPen(Qt.PenStyle.NoPen)
            p.drawRoundedRect(QRectF(x, 2, 70 * v, 12), 4, 4)
            self._button(p, QRectF(x, 18, 70, 16), sh, "LB" if x < 100 else "RB")
        # sticks
        for cx, ax, ay, click in ((105, "leftx", "lefty", "leftstick"), (225, "rightx", "righty", "rightstick")):
            cy = 140
            on = self._b(click)
            p.setPen(QPen(theme.qc(self.highlight.get(click, theme.BORDER) if on else theme.BORDER), 2))
            p.setBrush(theme.qc(theme.PANEL))
            p.drawEllipse(QPointF(cx, cy), 28, 28)
            dot = QPointF(cx + self._a(ax) * 22, cy + self._a(ay) * 22)
            p.setPen(Qt.PenStyle.NoPen)
            moved = abs(self._a(ax)) > 0.05 or abs(self._a(ay)) > 0.05
            p.setBrush(theme.qc(theme.INFO if moved else theme.MUTED))
            p.drawEllipse(dot, 9, 9)
        # d-pad
        cx, cy = 70, 92
        for name, dx, dy in (("dpup", 0, -1), ("dpdown", 0, 1), ("dpleft", -1, 0), ("dpright", 1, 0)):
            self._button(p, QRectF(cx + dx * 15 - 7, cy + dy * 15 - 7, 14, 14), name, "")
        # face buttons by position
        cx, cy = 290, 92
        for name, dx, dy, lab in (("y", 0, -1, "N"), ("a", 0, 1, "S"), ("x", -1, 0, "W"), ("b", 1, 0, "E")):
            self._button(p, QRectF(cx + dx * 17 - 8, cy + dy * 17 - 8, 16, 16), name, lab, round_=True)
        for name, x, lab in (("back", 140, "−"), ("guide", 172, "●"), ("start", 204, "+")):
            self._button(p, QRectF(x - 2, 84, 20, 14), name, lab)
        if self.snap is None:
            f.setPixelSize(12)
            p.setFont(f)
            p.setPen(theme.qc(theme.MUTED))
            p.drawText(QRectF(110, 4, 140, 26), Qt.AlignmentFlag.AlignCenter, "no pad bound")

    def _button(self, p: QPainter, r: QRectF, name: str, label: str, round_: bool = False) -> None:
        on = self._b(name)
        role_colour = self.highlight.get(name)
        p.setPen(QPen(theme.qc(role_colour or theme.BORDER), 1.5))
        p.setBrush(theme.qc((role_colour or theme.INFO) if on else theme.PANEL))
        if round_:
            p.drawEllipse(r)
        else:
            p.drawRoundedRect(r, 3, 3)
        if label:
            p.setPen(theme.qc("#101216" if on else theme.MUTED))
            p.drawText(r, Qt.AlignmentFlag.AlignCenter, label)
