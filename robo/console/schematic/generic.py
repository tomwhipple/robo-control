"""Fallback schematic for kinds without their own: one commanded/applied bar per actuator."""
from __future__ import annotations

from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QFont, QPainter, QPen
from PyQt6.QtWidgets import QSizePolicy, QWidget

import robo_v1_pb2 as pb
from robo.console import theme
from robo.controller import RobotDescription


def draw_bar(p: QPainter, r: QRectF, lo: float, hi: float, commanded: float | None, applied: float | None,
             active: bool, vertical: bool) -> None:
    """Applied value filled, commanded value as a dashed outline, both from zero (or lo if 0 is out of range)."""
    p.save()
    p.setPen(QPen(theme.qc(theme.BORDER), 1))
    p.setBrush(theme.qc(theme.PANEL_2))
    p.drawRoundedRect(r, 3, 3)
    span = hi - lo if hi != lo else 1.0
    base = 0.0 if lo <= 0.0 <= hi else lo

    def seg(v: float) -> QRectF:
        a = (min(max(base, lo), hi) - lo) / span
        b = (min(max(v, lo), hi) - lo) / span
        a, b = min(a, b), max(a, b)
        if vertical:
            return QRectF(r.x() + 2, r.bottom() - b * r.height(), r.width() - 4, max(1.0, (b - a) * r.height()))
        return QRectF(r.x() + a * r.width(), r.y() + 2, max(1.0, (b - a) * r.width()), r.height() - 4)

    if applied is not None:
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(theme.qc(theme.APPLIED if active else theme.IDLE_FILL))
        p.drawRect(seg(applied))
    if commanded is not None:
        pen = QPen(theme.qc(theme.COMMANDED), 2, Qt.PenStyle.DashLine)
        p.setPen(pen)
        p.setBrush(theme.qc(theme.COMMANDED, 40))
        p.drawRect(seg(commanded))
    if lo < 0 < hi:
        p.setPen(QPen(theme.qc(theme.MUTED), 1))
        z = (0 - lo) / span
        if vertical:
            y = r.bottom() - z * r.height()
            p.drawLine(QPointF(r.x() - 3, y), QPointF(r.right() + 3, y))
        else:
            x = r.x() + z * r.width()
            p.drawLine(QPointF(x, r.y() - 3), QPointF(x, r.bottom() + 3))
    p.restore()


def draw_legend(p: QPainter, x: float, y: float) -> None:
    p.save()
    f = QFont()
    f.setPixelSize(11)
    p.setFont(f)
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(theme.qc(theme.APPLIED))
    p.drawRect(QRectF(x, y, 14, 10))
    p.setPen(theme.qc(theme.MUTED))
    p.drawText(QPointF(x + 20, y + 10), "applied")
    p.setPen(QPen(theme.qc(theme.COMMANDED), 2, Qt.PenStyle.DashLine))
    p.setBrush(theme.qc(theme.COMMANDED, 40))
    p.drawRect(QRectF(x + 82, y, 14, 10))
    p.setPen(theme.qc(theme.MUTED))
    p.drawText(QPointF(x + 102, y + 10), "commanded")
    p.restore()


class GenericSchematic(QWidget):
    def __init__(self, description: RobotDescription, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.d = description
        self.state: pb.State | None = None
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(320, 220)

    def show_state(self, state: pb.State | None) -> None:
        self.state = state
        self.update()

    def paintEvent(self, _ev) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), theme.qc(theme.PANEL))
        draw_legend(p, 16, 14)
        acts = {a.name: a for a in self.state.actuators} if self.state else {}
        y = 44.0
        row = min(34.0, (self.height() - 60) / max(1, len(self.d.actuators)))
        f = QFont()
        f.setPixelSize(12)
        p.setFont(f)
        for spec in self.d.actuators:
            a = acts.get(spec.name)
            p.setPen(theme.qc(theme.TEXT if a and a.active else theme.MUTED))
            p.drawText(QRectF(16, y, 130, row - 8), Qt.AlignmentFlag.AlignVCenter, spec.name)
            draw_bar(p, QRectF(150, y + 4, self.width() - 260, row - 16), spec.min, spec.max,
                     a.commanded if a else None, a.applied if a else None, bool(a and a.active), False)
            if a:
                p.setPen(theme.qc(theme.TEXT))
                p.drawText(QRectF(self.width() - 100, y, 90, row - 8),
                           Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight,
                           f"{a.applied:.0f} {spec.unit}")
            y += row
