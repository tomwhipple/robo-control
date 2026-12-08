"""The biped's schematic: its joints grouped as the body, attitude, power and arming, from the description.

Front view, so the robot's right side is on the viewer's left. Each joint (the description's actuators;
`R_` and `L_` name the side, the rest of the name the joint) is a gauge of its measured angle against its
limits; `active` false is a fault on that joint (bipedd: its servo reports an error), marked red. Attitude
is the torso's up vector, sensors `up_x`, `up_y`, `up_z`: a dot that leaves the centre as the robot tilts,
with the firmware's fall angle (45 degrees, `up_z` < 0.707) as a ring. Power is `pack`, `rail` and `vbat`
against the description's power range, and the battery guard's level `batt_level` (0 ok, 1 warn, 2
landing, 3 safe). The link state (State.mode) and ARMED (State.flags) head it.

Whatever the robot does not report is left out, or said to be absent; a joint the grouping does not
know joins its side's legs. With no State it draws the body empty and says NO DATA.
"""
from __future__ import annotations

import math

from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QFont, QPainter, QPen
from PyQt6.QtWidgets import QSizePolicy, QWidget

import robo_v1_pb2 as pb
from robo.console import theme
from robo.console.schematic import register
from robo.controller import ARMED_FLAG, ActuatorSpec, RobotDescription

FALL_DEG = 45.0                 # the firmware's fall latch: torso past 45 degrees (up_z < 0.707)
ARM_JOINTS = ("shoulder", "elbow", "wrist")
HEAD_JOINTS = ("neck", "head")
LEG_ORDER = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle", "ankle_roll")
ARM_ORDER = ("shoulder", "elbow", "wrist")
GUARD = ("OK", "WARN", "LANDING", "SAFE")


def _font(px: int, bold: bool = False) -> QFont:
    f = QFont()
    f.setPixelSize(px)
    f.setBold(bold)
    return f


def side_of(name: str) -> str:
    """"R", "L" or "" (the middle: the neck)."""
    if name[:2] in ("R_", "r_") or name.startswith("right_"):
        return "R"
    if name[:2] in ("L_", "l_") or name.startswith("left_"):
        return "L"
    return ""


def joint_of(name: str) -> str:
    for prefix in ("R_", "L_", "r_", "l_", "right_", "left_"):
        if name.startswith(prefix):
            return name[len(prefix):]
    return name


def group_of(name: str) -> str:
    j = joint_of(name).lower()
    if any(k in j for k in HEAD_JOINTS):
        return "head"
    if any(k in j for k in ARM_JOINTS):
        return "arm"
    return "leg"


def body_groups(actuators: list[ActuatorSpec]) -> dict[tuple[str, str], list[ActuatorSpec]]:
    """(side, group) -> the joints, in body order (hip down the leg, shoulder down the arm)."""
    out: dict[tuple[str, str], list[ActuatorSpec]] = {}
    for a in actuators:
        out.setdefault((side_of(a.name), group_of(a.name)), []).append(a)

    def rank(a: ActuatorSpec) -> tuple[int, str]:
        j = joint_of(a.name)
        order = ARM_ORDER if group_of(a.name) == "arm" else LEG_ORDER
        return (order.index(j) if j in order else len(order), j)

    return {k: sorted(v, key=rank) for k, v in out.items()}


def tilt_deg(up: tuple[float, float, float]) -> float:
    x, y, z = up
    n = math.sqrt(x * x + y * y + z * z) or 1.0
    return math.degrees(math.acos(max(-1.0, min(1.0, z / n))))


@register("biped")
class BipedSchematic(QWidget):
    measured_only = True       # bipedd reports joint positions only; `active` false is a servo fault

    def __init__(self, description: RobotDescription, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.d = description
        self.groups = body_groups(description.actuators)
        self.state: pb.State | None = None
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(420, 300)

    def show_state(self, state: pb.State | None) -> None:
        self.state = state
        self.update()

    # -- what the State says -----------------------------------------------------------------------
    def _act(self, name: str) -> pb.Actuator | None:
        if self.state:
            for a in self.state.actuators:
                if a.name == name:
                    return a
        return None

    def sensor(self, name: str) -> float | None:
        """The valid reading of a sensor the robot reports, else None."""
        if self.state:
            for s in self.state.sensors:
                if s.name == name:
                    return s.value if s.valid else None
        return None

    def attitude(self) -> tuple[float, float, float] | None:
        up = tuple(self.sensor(n) for n in ("up_x", "up_y", "up_z"))
        return None if any(v is None for v in up) else up   # type: ignore[return-value]

    def faults(self) -> list[str]:
        """The joints whose State says they are not active (a servo fault)."""
        return [a.name for a in self.state.actuators if not a.active] if self.state else []

    def armed(self) -> bool | None:
        return None if self.state is None else ARMED_FLAG in self.state.flags

    # -- painting ----------------------------------------------------------------------------------
    def paintEvent(self, _ev) -> None:
        p = QPainter(self)
        if not p.isActive():       # no backing store (a window being closed): nothing to draw on
            return
        try:
            self._draw(p)
        finally:
            p.end()

    def _draw(self, p: QPainter) -> None:
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = float(self.width()), float(self.height())
        p.fillRect(self.rect(), theme.qc(theme.PANEL))
        self._draw_header(p, w)
        panel_w = max(170.0, min(260.0, w * 0.32))
        body = QRectF(12, 44, w - panel_w - 30, h - 54)
        side = QRectF(w - panel_w - 10, 44, panel_w, h - 54)
        self._draw_body(p, body)
        y = self._draw_attitude(p, QRectF(side.x(), side.y(), side.width(), min(side.width(), side.height() * 0.5)))
        self._draw_power(p, QRectF(side.x(), y + 8, side.width(), side.bottom() - y - 8))

    def _draw_header(self, p: QPainter, w: float) -> None:
        p.setFont(_font(11))
        p.setPen(theme.qc(theme.MUTED))
        p.drawText(QRectF(16, 10, w * 0.5, 16), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                   "front view: the robot's right is on the left")
        p.setPen(Qt.PenStyle.NoPen)
        x = w - 16
        if self.state is None:
            p.setPen(theme.qc(theme.BAD))
            p.setFont(_font(14, True))
            p.drawText(QRectF(0, 8, w - 16, 22), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter,
                       "NO DATA")
            return
        armed = self.armed()
        for text, colour, filled in ((("ARMED", theme.OK, True) if armed else ("BENCHED", theme.MUTED, False)),
                                     (self.state.mode or "?", theme.MODE_COLOURS.get(self.state.mode, theme.INFO),
                                      True)):
            x = self._pill(p, x, 8, text, colour, filled)

    def _pill(self, p: QPainter, right: float, top: float, text: str, colour: str, filled: bool) -> float:
        """A pill ending at `right`; returns its left edge less a gap."""
        p.setFont(_font(13, True))
        tw = p.fontMetrics().horizontalAdvance(text)
        r = QRectF(right - tw - 22, top, tw + 22, 24)
        p.setPen(QPen(theme.qc(colour), 1.5))
        p.setBrush(theme.qc(colour) if filled else Qt.BrushStyle.NoBrush)
        p.drawRoundedRect(r, 11, 11)
        dark = colour in (theme.OK, theme.WARN, theme.COMMANDED)
        p.setPen(theme.qc("#101216" if filled and dark else "#ffffff" if filled else colour))
        p.drawText(r, Qt.AlignmentFlag.AlignCenter, text)
        return r.left() - 8

    def _draw_body(self, p: QPainter, r: QRectF) -> None:
        g = self.groups
        right_rows = len(g.get(("R", "arm"), [])) + len(g.get(("R", "leg"), [])) + len(g.get(("R", "head"), []))
        left_rows = len(g.get(("L", "arm"), [])) + len(g.get(("L", "leg"), [])) + len(g.get(("L", "head"), []))
        mid = [a for k, v in g.items() if k[0] == "" for a in v]
        rows = max(right_rows, left_rows) + 2 + (1 if mid else 0)      # two group captions, the neck row
        row_h = max(16.0, min(30.0, r.height() / max(rows, 1)))
        col_w = (r.width() - 16) / 2
        y = r.top()
        # The middle (neck, head) heads the body, centred.
        for a in mid:
            self._gauge(p, QRectF(r.left() + col_w / 2 + 8, y, col_w, row_h), a)
            y += row_h
        for group, caption in (("arm", "ARM"), ("leg", "LEG")):
            if not g.get(("R", group)) and not g.get(("L", group)):
                continue
            p.setFont(_font(10, True))
            p.setPen(theme.qc(theme.DIM))
            for i, side in enumerate(("RIGHT", "LEFT")):
                p.drawText(QRectF(r.left() + i * (col_w + 16), y, col_w, row_h * 0.8),
                           Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignBottom, f"{side} {caption}")
            y += row_h * 0.85
            n = max(len(g.get(("R", group), [])), len(g.get(("L", group), [])))
            for i, side in enumerate(("R", "L")):
                for k, a in enumerate(g.get((side, group), [])):
                    self._gauge(p, QRectF(r.left() + i * (col_w + 16), y + k * row_h, col_w, row_h), a)
            y += n * row_h + row_h * 0.15

    def _gauge(self, p: QPainter, r: QRectF, spec: ActuatorSpec) -> None:
        a = self._act(spec.name)
        label = joint_of(spec.name).replace("_", " ")
        fault = a is not None and not a.active
        label_w = min(92.0, r.width() * 0.36)
        value_w = 50.0
        p.setFont(_font(max(10, min(12, int(r.height() * 0.5)))))
        p.setPen(theme.qc(theme.BAD if fault else theme.TEXT if a is not None else theme.MUTED))
        p.drawText(QRectF(r.left(), r.top(), label_w - 4, r.height()),
                   Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                   p.fontMetrics().elidedText(label, Qt.TextElideMode.ElideRight, int(label_w - 6)))
        bar_h = max(6.0, min(10.0, r.height() * 0.38))
        bar = QRectF(r.left() + label_w, r.center().y() - bar_h / 2, max(20.0, r.width() - label_w - value_w - 4), bar_h)
        lo, hi = spec.min, spec.max
        span = (hi - lo) or 1.0
        p.setPen(QPen(theme.qc(theme.BAD if fault else theme.BORDER), 1.5 if fault else 1))
        p.setBrush(theme.qc(theme.PANEL_2))
        p.drawRoundedRect(bar, 3, 3)

        def x_of(v: float) -> float:
            return bar.left() + (min(max(v, lo), hi) - lo) / span * bar.width()

        if lo < 0 < hi:
            p.setPen(QPen(theme.qc(theme.MUTED), 1))
            p.drawLine(QPointF(x_of(0.0), bar.top() - 2), QPointF(x_of(0.0), bar.bottom() + 2))
        text = "—"
        if a is not None:
            v = a.measured if a.has_measured else a.applied
            near = min(v - lo, hi - v) < 0.02 * span     # at a stop (the knee's 5 degrees from straight is not)
            colour = theme.BAD if fault else theme.WARN if near else theme.APPLIED
            base = x_of(0.0 if lo <= 0.0 <= hi else lo)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(theme.qc(colour, 150))
            p.drawRect(QRectF(min(base, x_of(v)), bar.top() + 1, max(1.5, abs(x_of(v) - base)), bar.height() - 2))
            p.setBrush(theme.qc(colour))
            p.drawRect(QRectF(x_of(v) - 1.5, bar.top() - 3, 3, bar.height() + 6))
            text = "FAULT" if fault else (f"{math.degrees(v):+.0f}°" if spec.unit == "rad" else f"{v:+.2f}")
            p.setPen(theme.qc(theme.BAD if fault else theme.TEXT))
        else:
            p.setPen(theme.qc(theme.DIM))
        p.setFont(_font(11, fault))
        p.drawText(QRectF(r.right() - value_w, r.top(), value_w, r.height()),
                   Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, text)

    def _draw_attitude(self, p: QPainter, r: QRectF) -> float:
        """A tilt indicator in the top of the side panel; returns the y below it."""
        p.setFont(_font(10, True))
        p.setPen(theme.qc(theme.DIM))
        p.drawText(QRectF(r.left(), r.top(), r.width(), 14), Qt.AlignmentFlag.AlignLeft, "ATTITUDE")
        size = max(60.0, min(r.width(), r.height() - 40))
        c = QPointF(r.center().x(), r.top() + 18 + size / 2)
        rad = size / 2 - 4
        p.setPen(QPen(theme.qc(theme.BORDER), 1))
        p.setBrush(theme.qc(theme.PANEL_2))
        p.drawEllipse(c, rad, rad)
        # Rings every 15 degrees out to 60; the fall angle dashed.
        scale = rad / 60.0
        for deg in (15, 30):
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(c, deg * scale, deg * scale)
        p.setPen(QPen(theme.qc(theme.BAD, 180), 1.5, Qt.PenStyle.DashLine))
        p.drawEllipse(c, FALL_DEG * scale, FALL_DEG * scale)
        p.setPen(QPen(theme.qc(theme.BORDER), 1))
        p.drawLine(QPointF(c.x() - rad, c.y()), QPointF(c.x() + rad, c.y()))
        p.drawLine(QPointF(c.x(), c.y() - rad), QPointF(c.x(), c.y() + rad))
        up = self.attitude()
        below = c.y() + rad + 6
        p.setFont(_font(12, True))
        if up is None:
            p.setPen(theme.qc(theme.MUTED))
            p.drawText(QRectF(r.left(), below, r.width(), 18), Qt.AlignmentFlag.AlignCenter,
                       "no attitude" if self.state is not None else "")
            return below + 18
        tilt = tilt_deg(up)
        x, y, _z = up
        n = math.hypot(x, y)
        reach = min(tilt, 60.0) * scale
        # Front view: the robot's x (forward) is up the page, its y (left) to the viewer's right.
        dot = QPointF(c.x() + (y / n * reach if n else 0.0), c.y() - (x / n * reach if n else 0.0))
        colour = theme.BAD if tilt >= FALL_DEG else theme.WARN if tilt >= 20 else theme.OK
        p.setPen(QPen(theme.qc(colour), 2))
        p.drawLine(c, dot)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(theme.qc(colour))
        p.drawEllipse(dot, 6, 6)
        p.setPen(theme.qc(colour))
        p.drawText(QRectF(r.left(), below, r.width(), 18), Qt.AlignmentFlag.AlignCenter, f"tilt {tilt:.1f}°")
        return below + 18

    def _draw_power(self, p: QPainter, r: QRectF) -> None:
        lo = float(self.d.power.get("min_v", 0.0) or 0.0)
        hi = float(self.d.power.get("max_v", 0.0) or 0.0)
        y = r.top()
        p.setFont(_font(10, True))
        p.setPen(theme.qc(theme.DIM))
        p.drawText(QRectF(r.left(), y, r.width(), 14), Qt.AlignmentFlag.AlignLeft, "POWER")
        y += 16
        for name, label in (("pack", "pack"), ("rail", "rail"), ("vbat", "servo bus")):
            spec = self.d.sensor(name)
            if spec is None:
                continue
            v = self.sensor(name)
            p.setFont(_font(11))
            p.setPen(theme.qc(theme.MUTED))
            p.drawText(QRectF(r.left(), y, 70, 16), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, label)
            bar = QRectF(r.left() + 72, y + 5, max(20.0, r.width() - 72 - 58), 6)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(theme.qc(theme.PANEL_2))
            p.drawRoundedRect(bar, 3, 3)
            if v is not None:
                a, b = (lo, hi) if hi > lo else (spec.min, spec.max)
                low = v < a or (spec.warn_below is not None and v < spec.warn_below)
                colour = theme.BAD if v < a else theme.WARN if low else theme.OK
                frac = max(0.0, min(1.0, (v - a) / (b - a))) if b > a else 0.0
                p.setBrush(theme.qc(colour))
                p.drawRoundedRect(QRectF(bar.left(), bar.top(), bar.width() * frac, bar.height()), 3, 3)
                p.setPen(theme.qc(colour))
                text = f"{v:.2f} V"
            else:
                p.setPen(theme.qc(theme.DIM))
                text = "—"
            p.setFont(_font(11, True))
            p.drawText(QRectF(r.right() - 56, y, 56, 16), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter,
                       text)
            y += 20
        if self.d.sensor("batt_level") is not None:
            level = self.sensor("batt_level")
            p.setFont(_font(11))
            p.setPen(theme.qc(theme.MUTED))
            p.drawText(QRectF(r.left(), y, 70, 18), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, "guard")
            seg_w = max(20.0, (r.width() - 72) / 4 - 3)
            for i, name in enumerate(GUARD):
                cell = QRectF(r.left() + 72 + i * (seg_w + 3), y + 1, seg_w, 16)
                on = level is not None and round(level) == i
                colour = (theme.OK, theme.WARN, theme.WARN, theme.BAD)[i]
                p.setPen(QPen(theme.qc(colour if on else theme.BORDER), 1))
                p.setBrush(theme.qc(colour) if on else Qt.BrushStyle.NoBrush)
                p.drawRoundedRect(cell, 4, 4)
                p.setFont(_font(9, True))
                p.setPen(theme.qc("#101216" if on and colour != theme.BAD else "#ffffff" if on else theme.DIM))
                p.drawText(cell, Qt.AlignmentFlag.AlignCenter, name)
            y += 22
        faults = self.faults()
        if faults:
            p.setFont(_font(11, True))
            p.setPen(theme.qc(theme.BAD))
            text = p.fontMetrics().elidedText("servo fault: " + ", ".join(faults), Qt.TextElideMode.ElideRight,
                                              int(r.width()))
            p.drawText(QRectF(r.left(), y + 4, r.width(), 16), Qt.AlignmentFlag.AlignLeft, text)
