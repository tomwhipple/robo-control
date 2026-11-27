"""Top-down schematic of a differential-drive robot, drawn from the description's geometry.

Geometry keys (metres; x forward of the body centre; all optional): body_radius_m, wheel_radius_m,
wheel_width_m, track_m, wheel_x_m, caster_x_m, mast_x_m, mast_fov_deg, range_sensor_x_m, range_fov_deg,
range_max_cm, standoff_cm, pan_zero_deg (the pan angle that looks straight ahead), pan_positive
("left" or "right"). Wheels are the actuators left_wheel and right_wheel, the mast is `pan`, the range
sensor is `range` (docs/interfaces.md §5).
"""
from __future__ import annotations

import math

from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QFont, QPainter, QPainterPath, QPen
from PyQt6.QtWidgets import QSizePolicy, QWidget

import robo_v1_pb2 as pb
from robo.console import theme
from robo.console.schematic import register
from robo.console.schematic.generic import draw_bar, draw_legend
from robo.controller import RobotDescription


def _font(px: int, bold: bool = False) -> QFont:
    f = QFont()
    f.setPixelSize(px)
    f.setBold(bold)
    return f


@register("diff_drive")
class DiffDriveSchematic(QWidget):
    def __init__(self, description: RobotDescription, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.d = description
        g = description.geometry
        radius = float(g.get("body_radius_m", 0.1))
        self.diameter = 2 * radius
        wr, ww = float(g.get("wheel_radius_m", 0.033)), float(g.get("wheel_width_m", 0.025))
        track, wx = float(g.get("track_m", 1.7 * radius)), float(g.get("wheel_x_m", 0.0))
        self.wheels = [{"actuator": name, "x_m": wx, "y_m": side * track / 2, "diameter_m": 2 * wr, "width_m": ww}
                       for name, side in (("left_wheel", 1), ("right_wheel", -1)) if description.actuator(name)]
        self.casters = [{"x_m": float(g["caster_x_m"]), "y_m": 0.0, "diameter_m": 0.02}] if "caster_x_m" in g else []
        self.mast = ({"actuator": "pan", "x_m": float(g.get("mast_x_m", 0.0)), "y_m": 0.0,
                      "forward_deg": float(g.get("pan_zero_deg", 90)), "positive": g.get("pan_positive", "left"),
                      "fov_deg": float(g.get("mast_fov_deg", 60)), "diameter_m": 0.03}
                     if description.actuator("pan") else None)
        sensor = description.sensor("range")
        self.rs = ({"sensor": "range", "x_m": float(g.get("range_sensor_x_m", radius)), "y_m": 0.0,
                    "fov_deg": float(g.get("range_fov_deg", 15))} if sensor else None)
        self.range_max = float(g.get("range_max_cm") or (sensor.max if sensor else 400.0))
        self.warn_below = sensor.warn_below if sensor else None
        self.standoff = g.get("standoff_cm", self.warn_below)
        self.state: pb.State | None = None
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(420, 340)

    def show_state(self, state: pb.State | None) -> None:
        self.state = state
        self.update()

    # -- helpers -----------------------------------------------------------------------------------
    def _act(self, name: str) -> pb.Actuator | None:
        if self.state:
            for a in self.state.actuators:
                if a.name == name:
                    return a
        return None

    def _sensor(self, name: str) -> pb.Sensor | None:
        if self.state:
            for s in self.state.sensors:
                if s.name == name:
                    return s
        return None

    def paintEvent(self, _ev) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), theme.qc(theme.PANEL))
        draw_legend(p, 16, 14)

        d_px = max(90.0, min(w * 0.24, h * 0.30))
        ppm = d_px / self.diameter
        cx, cy = w / 2, h - 58 - d_px / 2

        def pt(x_m: float, y_m: float) -> QPointF:
            return QPointF(cx - y_m * ppm, cy - x_m * ppm)

        self._draw_range(p, pt, top=44.0)
        self._draw_chassis(p, pt, d_px, cx, cy)
        self._draw_pan(p, pt, d_px)
        self._draw_wheel_bars(p, ppm, d_px, cx, cy, w)
        if self.state is None:
            p.setPen(theme.qc(theme.BAD))
            p.setFont(_font(14, True))
            p.drawText(QRectF(0, 14, w - 16, 20), Qt.AlignmentFlag.AlignRight, "NO DATA")

    def _draw_chassis(self, p: QPainter, pt, d_px: float, cx: float, cy: float) -> None:
        blocked = bool(self.state and self.state.mode == "BLOCKED")
        p.setPen(QPen(theme.qc(theme.WARN if blocked else "#59627a"), 2))
        p.setBrush(theme.qc(theme.PANEL_2))
        p.drawEllipse(QPointF(cx, cy), d_px / 2, d_px / 2)
        # front notch
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(theme.qc(theme.MUTED))
        tip = QPointF(cx, cy - d_px / 2 + 6)
        path = QPainterPath(tip)
        path.lineTo(cx - 7, cy - d_px / 2 + 16)
        path.lineTo(cx + 7, cy - d_px / 2 + 16)
        path.closeSubpath()
        p.drawPath(path)
        for c in self.casters:
            r = c.get("diameter_m", 0.02) * self.d_ppm(d_px) / 2
            p.setPen(QPen(theme.qc(theme.MUTED), 1.5))
            p.setBrush(theme.qc(theme.PANEL))
            p.drawEllipse(pt(c.get("x_m", 0), c.get("y_m", 0)), r, r)
        ppm = self.d_ppm(d_px)
        for wd in self.wheels:
            a = self._act(wd.get("actuator", ""))
            length, width = wd.get("diameter_m", 0.065) * ppm, wd.get("width_m", 0.025) * ppm
            c = pt(wd.get("x_m", 0), wd.get("y_m", 0))
            rect = QRectF(c.x() - width / 2, c.y() - length / 2, width, length)
            active = bool(a and a.active)
            p.setPen(QPen(theme.qc("#0d0f12"), 1.5))
            p.setBrush(theme.qc(theme.APPLIED if active else "#3a404d"))
            p.drawRoundedRect(rect, 4, 4)
            if a and abs(a.applied) > 0.5:
                # direction chevron
                up = a.applied > 0
                p.setPen(QPen(theme.qc("#0d0f12"), 2))
                y0 = c.y() + (4 if up else -4)
                p.drawLine(QPointF(c.x() - width * 0.3, y0), QPointF(c.x(), y0 + (-6 if up else 6)))
                p.drawLine(QPointF(c.x() + width * 0.3, y0), QPointF(c.x(), y0 + (-6 if up else 6)))

    def d_ppm(self, d_px: float) -> float:
        return d_px / self.diameter

    def _pan_angle(self, deg: float) -> float:
        """Radians from straight ahead, positive to the left."""
        m = self.mast or {}
        sign = -1.0 if m.get("positive", "left") == "right" else 1.0
        return math.radians((deg - float(m.get("forward_deg", 90))) * sign)

    def _draw_pan(self, p: QPainter, pt, d_px: float) -> None:
        if not self.mast:
            return
        m = self.mast
        origin = pt(m.get("x_m", 0), m.get("y_m", 0))
        a = self._act(m.get("actuator", "pan"))
        radius = d_px * 0.95
        half = math.radians(float(m.get("fov_deg", 50)) / 2)

        def direction(angle: float, r: float) -> QPointF:
            return QPointF(origin.x() - math.sin(angle) * r, origin.y() - math.cos(angle) * r)

        if a is not None:
            ang = self._pan_angle(a.applied)
            path = QPainterPath(origin)
            path.lineTo(direction(ang - half, radius))
            # Qt arcs: degrees counter-clockwise from 3 o'clock
            start = math.degrees(math.pi / 2 + ang - half)
            path.arcTo(QRectF(origin.x() - radius, origin.y() - radius, 2 * radius, 2 * radius), start,
                       math.degrees(2 * half))
            path.closeSubpath()
            p.setPen(QPen(theme.qc(theme.APPLIED, 150), 1))
            p.setBrush(theme.qc(theme.APPLIED, 46 if not a.active else 70))
            p.drawPath(path)
            p.setPen(QPen(theme.qc(theme.APPLIED), 2))
            p.drawLine(origin, direction(ang, radius))
            cmd = self._pan_angle(a.commanded)
            end = direction(cmd, radius * 1.12)
            p.setPen(QPen(theme.qc(theme.COMMANDED), 2, Qt.PenStyle.DashLine))
            p.drawLine(origin, end)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(theme.qc(theme.COMMANDED))
            p.drawEllipse(end, 4, 4)
            p.setFont(_font(11))
            label = direction(ang, radius * 1.12 + 20)
            p.setPen(theme.qc(theme.APPLIED))
            p.drawText(QRectF(label.x() - 40, label.y() - 8, 80, 16), Qt.AlignmentFlag.AlignCenter,
                       f"pan {a.applied:.0f}°")
        p.setPen(QPen(theme.qc("#0d0f12"), 1.5))
        p.setBrush(theme.qc(theme.APPLIED if a is not None and a.active else "#8b93a5"))
        r = max(5.0, m.get("diameter_m", 0.03) * self.d_ppm(d_px) / 2)
        p.drawEllipse(origin, r, r)

    def _draw_range(self, p: QPainter, pt, top: float) -> None:
        if not self.rs:
            return
        origin = pt(self.rs.get("x_m", self.diameter / 2), self.rs.get("y_m", 0))
        length = origin.y() - top - 6
        if length < 40:
            return
        scale = length / self.range_max
        span = math.radians(28)
        half = math.radians(float(self.rs.get("fov_deg", 15)) / 2)
        p.setFont(_font(10))

        def arc(r: float, a0: float, a1: float) -> QPainterPath:
            path = QPainterPath()
            rect = QRectF(origin.x() - r, origin.y() - r, 2 * r, 2 * r)
            path.arcMoveTo(rect, math.degrees(math.pi / 2 + a0))
            path.arcTo(rect, math.degrees(math.pi / 2 + a0), math.degrees(a1 - a0))
            return path

        p.setBrush(Qt.BrushStyle.NoBrush)
        step = 100 if self.range_max <= 500 else 200
        for cm in range(step, int(self.range_max) + 1, step):
            p.setPen(QPen(theme.qc(theme.BORDER), 1))
            p.drawPath(arc(cm * scale, -span, span))
            p.setPen(theme.qc(theme.DIM))
            pos = QPointF(origin.x() + math.sin(span) * cm * scale + 4, origin.y() - math.cos(span) * cm * scale)
            p.drawText(pos, f"{cm / 100:g} m")
        # field of view, faint
        fov = QPainterPath(origin)
        fov.lineTo(QPointF(origin.x() - math.sin(half) * length, origin.y() - math.cos(half) * length))
        fov.lineTo(QPointF(origin.x() + math.sin(half) * length, origin.y() - math.cos(half) * length))
        fov.closeSubpath()
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(theme.qc(theme.INFO, 18))
        p.drawPath(fov)

        reading = self._sensor(self.rs.get("sensor", "range"))
        blocked = bool(self.state and self.state.mode == "BLOCKED") or bool(
            self.state and "BLOCKED" in self.state.flags)
        if self.standoff:
            r = float(self.standoff) * scale
            p.setPen(QPen(theme.qc(theme.BAD if blocked else theme.WARN), 1.5, Qt.PenStyle.DashLine))
            p.drawPath(arc(r, -span, span))
            p.setPen(theme.qc(theme.BAD if blocked else theme.WARN))
            p.drawText(QPointF(origin.x() - math.sin(span) * r - 84, origin.y() - math.cos(span) * r + 4),
                       f"stand-off {float(self.standoff):.0f} cm")
        if reading is not None and reading.valid:
            v = min(reading.value, self.range_max)
            r = v * scale
            colour = theme.BAD if blocked else (theme.WARN if self.warn_below and v < self.warn_below else theme.INFO)
            beam = QPainterPath(origin)
            beam.lineTo(QPointF(origin.x() - math.sin(half) * r, origin.y() - math.cos(half) * r))
            beam.lineTo(QPointF(origin.x() + math.sin(half) * r, origin.y() - math.cos(half) * r))
            beam.closeSubpath()
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(theme.qc(colour, 90))
            p.drawPath(beam)
            p.setPen(QPen(theme.qc(colour), 4, cap=Qt.PenCapStyle.RoundCap))
            p.drawPath(arc(r, -half * 1.8, half * 1.8))
            p.setFont(_font(13, True))
            p.setPen(theme.qc(colour))
            text = f"{reading.value:.0f} cm" + ("  BLOCKED" if blocked else "")
            p.drawText(QPointF(origin.x() + math.sin(half * 1.8) * r + 10, origin.y() - math.cos(half) * r + 5), text)
        elif reading is not None:
            p.setFont(_font(12, True))
            p.setPen(theme.qc(theme.MUTED))
            p.drawText(QPointF(origin.x() + 12, top + 18), "range: no echo")

    def _draw_wheel_bars(self, p: QPainter, ppm: float, d_px: float, cx: float, cy: float, w: float) -> None:
        bar_h = d_px * 1.15
        for wd in self.wheels:
            name = wd.get("actuator", "")
            spec = self.d.actuator(name)
            lo, hi = (spec.min, spec.max) if spec else (-1.0, 1.0)
            a = self._act(name)
            left_side = wd.get("y_m", 0) > 0
            x_edge = d_px / 2 + 46
            bx = cx - x_edge - 22 if left_side else cx + x_edge
            r = QRectF(bx, cy - bar_h / 2, 22, bar_h)
            draw_bar(p, r, lo, hi, a.commanded if a else None, a.applied if a else None, bool(a and a.active), True)
            p.setFont(_font(10))
            p.setPen(theme.qc(theme.DIM))
            align = Qt.AlignmentFlag.AlignRight if left_side else Qt.AlignmentFlag.AlignLeft
            tx = QRectF(bx - 48, 0, 42, 14) if left_side else QRectF(bx + 28, 0, 42, 14)
            p.drawText(tx.translated(0, r.top() - 2), align, f"{hi:+.0f}")
            p.drawText(tx.translated(0, r.bottom() - 12), align, f"{lo:+.0f}")
            label_w = 150
            lx = bx + 11 - label_w / 2
            p.setFont(_font(12, True))
            p.setPen(theme.qc(theme.TEXT if a and a.active else theme.MUTED))
            p.drawText(QRectF(lx, r.bottom() + 6, label_w, 16), Qt.AlignmentFlag.AlignCenter,
                       (spec.label if spec and spec.label else name.replace("_", " ")))
            if a:
                p.setFont(_font(11))
                p.setPen(theme.qc(theme.COMMANDED))
                p.drawText(QRectF(lx, r.bottom() + 22, label_w / 2 - 3, 16), Qt.AlignmentFlag.AlignRight,
                           f"cmd {a.commanded:.0f}")
                p.setPen(theme.qc(theme.APPLIED if a.active else theme.MUTED))
                p.drawText(QRectF(lx + label_w / 2 + 3, r.bottom() + 22, label_w / 2, 16),
                           Qt.AlignmentFlag.AlignLeft, f"app {a.applied:.0f}")
