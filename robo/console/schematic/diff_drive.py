"""Top-down schematic of a differential-drive robot, drawn from the description's geometry.

Geometry keys (metres; x forward of the body centre; all optional): body_radius_m, wheel_radius_m,
wheel_width_m, track_m, wheel_x_m, caster_x_m, mast_x_m, mast_fov_deg, range_sensor_x_m, range_fov_deg,
range_max_cm, slow_cm, creep_cm (the firmware's slow zone: forward speed is capped inside slow_cm, down to
a creep at creep_cm; Info.limits says so too when the adapter does), pan_zero_deg (the pan angle that looks
straight ahead), pan_positive
("left" or "right"), range_on ("pan" when the range sensor rides on the mast and turns with it; then
range_sensor_x_m is how far its face is ahead of the pan axis). Wheels are the actuators left_wheel and
right_wheel, the mast is `pan`, the range sensor is `range` (docs/interfaces.md §5).

With the range sensor on the mast, the schematic keeps the last return seen at each pan angle and draws
them where they are in the robot's frame, so panning builds a picture of what is around the robot. A
return fades with age and is dropped after RETURN_KEEP_S; all of them go when a wheel turns, because
nothing here knows how far the robot then moved.

A time-of-flight sensor on the pan head (geometry keys tof_x_m, tof_y_m, tof_fov_deg, tof_height_m; robo/console/tof.py)
is drawn where it sits beside the pan axis, with its newest frame as a fan in the robot's frame: one ray a column, as
on the map, on rings of its own, or on the sonar's when that is drawn too.
"""
from __future__ import annotations

import math
import time

from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QFont, QPainter, QPainterPath, QPen
from PyQt6.QtWidgets import QSizePolicy, QWidget

import robo_v1_pb2 as pb
from robo.console import theme, tof
from robo.console.schematic import register
from robo.console.schematic.generic import draw_bar, draw_legend
from robo.controller import RobotDescription


RETURN_FADE_S = 60.0     # a return is at full strength when new and faintest from this age on
RETURN_KEEP_S = 300.0
VIEW_STEPS_CM = (50, 100, 200, 400, 800, 1600)   # the range the display zooms to, and its ring spacing
RING_STEP_CM = {50: 10, 100: 25, 200: 50, 400: 100, 800: 200, 1600: 400}
RANGE_TOP = 44.0         # the range drawings end this far below the widget's top, under the legend
TOF_SENSOR_M = 0.013     # the time-of-flight sensor's board, as wide as it is drawn


def _at(origin: QPointF, angle: float, r: float) -> QPointF:
    """A point r pixels from the origin, `angle` radians left of straight ahead."""
    return QPointF(origin.x() - math.sin(angle) * r, origin.y() - math.cos(angle) * r)


def _arc(origin: QPointF, r: float, a0: float, a1: float) -> QPainterPath:
    path = QPainterPath()
    rect = QRectF(origin.x() - r, origin.y() - r, 2 * r, 2 * r)
    path.arcMoveTo(rect, math.degrees(math.pi / 2 + a0))      # Qt arcs: degrees counter-clockwise from 3 o'clock
    path.arcTo(rect, math.degrees(math.pi / 2 + a0), math.degrees(a1 - a0))
    return path


def _font(px: int, bold: bool = False) -> QFont:
    f = QFont()
    f.setPixelSize(px)
    f.setBold(bold)
    return f


def _cm(v) -> float | None:
    """A distance in cm from a description or Info.limits (a number, or its string form); None when
    absent, not a number or not positive (a 0 is a limit nobody set), so nothing is drawn or said
    about a zone rather than \"inside 0 cm\"."""
    if v in (None, ""):
        return None
    try:
        cm = float(v)
    except (TypeError, ValueError):
        return None
    return cm if cm > 0 else None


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
                    "fov_deg": float(g.get("range_fov_deg", 15)),
                    "on_pan": g.get("range_on") == "pan" and self.mast is not None} if sensor else None)
        self.returns: dict[int, tuple[float, float]] = {}   # pan angle (whole degrees) -> (cm, time seen)
        self.tof_state: tof.TofState | None = None          # the time-of-flight sensor's switch and store, when shared
        self._range_px_per_cm: float | None = None          # the sonar's scale in the paint under way, when it is drawn
        self.seen = None      # the sensors that have given a real reading (seen.SensorsSeen); None: the description's
        self.clock = time.monotonic
        self.range_max = float(g.get("range_max_cm") or (sensor.max if sensor else 400.0))
        self.warn_below = sensor.warn_below if sensor else None
        # The firmware's slow zone: forward speed is capped inside slow_cm, down to a creep at creep_cm
        # (its Info.limits; else the description's geometry). Absent: no slow zone is drawn.
        self.slow_cm = _cm(g.get("slow_cm"))
        self.creep_cm = _cm(g.get("creep_cm"))
        self.state: pb.State | None = None
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(420, 340)

    def slow_zone_label(self) -> str:
        """What the dashed arc is: the edge of the firmware's slow zone, inside which it caps forward
        speed (down to a creep at creep_cm when it says where that is). Static text, so it neither
        flickers nor changes width. Empty when nothing says where the slow zone is."""
        if not self.slow_cm:
            return ""
        creep = f", creeps inside {self.creep_cm:.0f} cm" if self.creep_cm else ""
        return f"forward slows inside {self.slow_cm:.0f} cm" + creep

    def _slowed(self) -> bool:
        return bool(self.state and "SLOWED" in self.state.flags)

    def _draw_slow_zone_legend(self, p: QPainter, x: float, y: float) -> None:
        """A legend entry beside "applied"/"commanded": a dashed swatch like the arc, then its meaning."""
        if not (self.range_there() and self.slow_cm):
            return
        colour = theme.qc(theme.WARN)
        p.save()
        p.setFont(_font(11))
        p.setPen(QPen(colour, 1.5, Qt.PenStyle.DashLine))
        p.drawLine(QPointF(x, y + 5), QPointF(x + 14, y + 5))
        p.setPen(colour)
        p.drawText(QPointF(x + 20, y + 10), self.slow_zone_label())
        p.restore()

    def show_info(self, info: pb.Info | None) -> None:
        """Info.limits carries the firmware's slow zone (slow_cm, creep_cm) when the adapter says so;
        else the description's geometry stands."""
        limits = info.limits if info is not None else {}
        slow, creep = _cm(limits.get("slow_cm")), _cm(limits.get("creep_cm"))
        g = self.d.geometry
        zone = (slow if slow is not None else _cm(g.get("slow_cm")),
                creep if creep is not None else _cm(g.get("creep_cm")))
        if zone != (self.slow_cm, self.creep_cm):
            self.slow_cm, self.creep_cm = zone
            self.update()

    def range_there(self) -> bool:
        """The robot has the range sensor: its description lists it and, where the console keeps count (`seen`), it has
        given a real reading. Until then nothing of it is drawn: no beam, no rings, no slow zone, no "no echo"."""
        return bool(self.rs) and (self.seen is None or self.rs["sensor"] in self.seen)

    def forget(self) -> None:
        self.returns.clear()
        self.update()

    # -- the time-of-flight sensor -----------------------------------------------------------------
    def set_tof_state(self, state: tof.TofState) -> None:
        """Share the time-of-flight sensor's switch and store: its newest frame is drawn as a fan."""
        self.tof_state = state
        state.on_change(lambda _on: self.update())
        state.on_frames(self.update)

    def _pan_now(self) -> float:
        a = self._act(self.mast["actuator"]) if self.mast else None
        return self._pan_angle(a.applied) if a is not None else 0.0

    def tof_fan(self) -> tof.Fan | None:
        """The sensor's newest frame in the robot's frame (x forward, y left; a ray's `yaw` is radians left of straight
        ahead), turned with the pan. None without a pan head, the sensor, a fresh frame or the *Range zones* switch."""
        if self.tof_state is None or self.mast is None or not self.tof_state.present():
            return None
        return self.tof_state.fan(0.0, 0.0, 0.0, self._pan_now())

    def tof_layout(self, px_per_cm: float | None = None) -> tuple[QPointF, float, float, tof.Fan] | None:
        """Where the fan is drawn: the sensor in pixels, the pixels a cm of range takes, how far the drawing reaches in
        pixels, and the fan. None when there is no fan or no room. `px_per_cm`: the sonar's scale when its beam is
        drawn, so both read on the same rings; else the fan zooms to its own farthest ray, up to the sensor's reach."""
        fan = self.tof_fan()
        if fan is None:
            return None
        origin = self._pt(fan.x, fan.y)
        length = min(origin.y() - RANGE_TOP - 6, self.width() / 2 - 64)
        if length < 40:
            return None
        if px_per_cm is None:
            far = tof.FAR_M * 100.0
            need = max([50.0] + [100.0 * r.dist_m for r in fan.rays])
            px_per_cm = length / next((v for v in VIEW_STEPS_CM if need <= v <= far), far)
        return origin, px_per_cm, length, fan

    def tof_ends(self, px_per_cm: float | None = None) -> list[tuple[QPointF, tof.FanRay]]:
        """Where each ray that sees something ends in the widget, left to right."""
        lay = self.tof_layout(px_per_cm)
        if lay is None:
            return []
        origin, k, length, fan = lay
        return [(_at(origin, r.yaw, min(100.0 * r.dist_m * k, length)), r) for r in fan.rays if r.kind != tof.NOTHING]

    def _draw_tof_field(self, p: QPainter) -> None:
        """Under the robot: rings over the angles the head can turn the sensor to (unless the sonar drew its own) and
        the sensor's field, faint with dotted edges."""
        shared = self._range_px_per_cm
        lay = self.tof_layout(shared)
        if lay is None:
            return
        origin, k, length, fan = lay
        p.save()
        if shared is None:
            spec = self.d.actuator(self.mast["actuator"])
            ends = sorted(self._pan_angle(v) for v in ((spec.min, spec.max) if spec else (-90.0, 90.0)))
            lo = max(ends[0], -math.pi / 2) - fan.half_angle
            hi = min(ends[1], math.pi / 2) + fan.half_angle
            view = round(length / k)
            step = RING_STEP_CM.get(view, 100)
            p.setFont(_font(10))
            p.setBrush(Qt.BrushStyle.NoBrush)
            for cm in range(step, view + 1, step):
                p.setPen(QPen(theme.qc(theme.BORDER), 1))
                p.drawPath(_arc(origin, cm * k, lo, hi))
                p.setPen(theme.qc(theme.DIM))
                pos = _at(origin, lo, cm * k)
                p.drawText(QPointF(pos.x() + 4, pos.y() - 2), f"{cm} cm" if view <= 100 else f"{cm / 100:g} m")
        field = QPainterPath(origin)
        field.lineTo(_at(origin, fan.yaw - fan.half_angle, length))
        field.lineTo(_at(origin, fan.yaw + fan.half_angle, length))
        field.closeSubpath()
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(theme.qc(theme.INFO, 18))
        p.drawPath(field)
        p.setPen(QPen(theme.qc(tof.INVALID_COLOUR, 130), 1, Qt.PenStyle.DotLine))
        for side in (-1, 1):
            p.drawLine(origin, _at(origin, fan.yaw + side * fan.half_angle, length))
        p.restore()

    def _draw_tof_rays(self, p: QPainter) -> None:
        """Over the robot and the camera's cone, so a range keeps its colour: a ray a column as on the map, ending in a
        dot of its range's colour where something stands, in a ring where the return is from below the floor; a faint
        line as far as only floor was seen."""
        shared = self._range_px_per_cm
        lay = self.tof_layout(shared)
        if lay is None:
            return
        origin = lay[0]
        p.save()
        for end, r in self.tof_ends(shared):
            if r.kind == tof.FLOOR:
                p.setPen(QPen(theme.qc(theme.OK, 90), 1))
                p.drawLine(origin, end)
                continue
            colour = tof.DROP_COLOUR if r.kind == tof.DROP else tof.range_colour(r.dist_m * 1000)
            p.setPen(QPen(theme.qc(colour, 150), 1.2))
            p.drawLine(origin, end)
            p.setPen(QPen(theme.qc(colour), 1.5))
            p.setBrush(Qt.BrushStyle.NoBrush if r.kind == tof.DROP else theme.qc(colour))
            p.drawEllipse(end, 3.5, 3.5)
        p.restore()

    def tof_legend(self) -> tuple[str, str] | None:
        """The fan's legend row, (colour, text), in the map legend's words; None when no fan is drawn."""
        fan = self.tof_fan()
        if fan is None:
            return None
        near = fan.nearest_standing_m()
        return (tof.range_colour(1000 * near if near is not None else 1e9),
                "range sensor" + (f", nearest {near:.2f} m" if near is not None else ", nothing standing"))

    def _draw_tof_legend(self, p: QPainter, x: float, y: float) -> None:
        row = self.tof_legend()
        if row is None:
            return
        p.save()
        p.setFont(_font(11))
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(theme.qc(row[0]))
        p.drawEllipse(QPointF(x + 7, y + 6), 3.5, 3.5)
        p.setPen(theme.qc(theme.MUTED))
        p.drawText(QPointF(x + 20, y + 10), row[1])
        p.restore()

    def _draw_tof_sensor(self, p: QPainter) -> None:
        """The sensor's board where it sits on the head, turned with the pan: lit while its frames are fresh. Drawn
        once the sensor is there (a frame has been heard), whatever the switch says."""
        if self.tof_state is None or self.mast is None or not self.tof_state.present():
            return
        mount, pan = self.tof_state.mount(), self._pan_now()
        x = self.mast["x_m"] + math.cos(pan) * mount.x_m - math.sin(pan) * mount.y_m
        y = self.mast["y_m"] + math.sin(pan) * mount.x_m + math.cos(pan) * mount.y_m
        side = max(5.0, TOF_SENSOR_M * self.d_ppm(self._body()[0]))
        p.save()
        p.translate(self._pt(x, y))
        p.rotate(-math.degrees(pan))
        p.setPen(QPen(theme.qc("#0d0f12"), 1.5))
        p.setBrush(theme.qc(theme.INFO if self.tof_state.store.fresh() is not None else "#8b93a5"))
        p.drawRect(QRectF(-side / 2, -side / 4, side, side / 2))
        p.restore()

    def show_state(self, state: pb.State | None) -> None:
        self.state = state
        self._note_return()
        self.update()

    def _note_return(self) -> None:
        if not self.rs or not self.rs["on_pan"] or self.state is None:
            return
        now = self.clock()
        if any(abs(a.applied) > 0.5 for a in self.state.actuators if a.name in ("left_wheel", "right_wheel")):
            self.returns.clear()
            return
        pan, reading = self._act(self.mast["actuator"]), self._sensor(self.rs["sensor"])
        if pan is None or reading is None:
            return
        key = round(pan.applied)
        if reading.valid:
            self.returns[key] = (reading.value, now)
        else:
            self.returns.pop(key, None)     # nothing there now
        for k in [k for k, (_, t) in self.returns.items() if now - t > RETURN_KEEP_S]:
            del self.returns[k]

    def returns_xy(self) -> list[tuple[float, float, float]]:
        """The kept returns as (x forward, y left, age) in metres and seconds, in the robot's frame."""
        if not self.rs or not self.rs["on_pan"]:
            return []
        now, m = self.clock(), self.mast
        out = []
        for deg, (cm, t) in self.returns.items():
            ang, dist = self._pan_angle(deg), self.rs["x_m"] + cm / 100.0
            out.append((m["x_m"] + math.cos(ang) * dist, m["y_m"] + math.sin(ang) * dist, now - t))
        return out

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

    def _body(self) -> tuple[float, float, float]:
        """The chassis in the widget: its diameter and its centre, in pixels."""
        w, h = self.width(), self.height()
        d_px = max(90.0, min(w * 0.24, h * 0.30))
        return d_px, w / 2, h - 58 - d_px / 2

    def _pt(self, x_m: float, y_m: float) -> QPointF:
        """A point of the robot's frame (x forward, y left) in the widget, at the chassis's scale."""
        d_px, cx, cy = self._body()
        ppm = d_px / self.diameter
        return QPointF(cx - y_m * ppm, cy - x_m * ppm)

    def paintEvent(self, _ev) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), theme.qc(theme.PANEL))
        draw_legend(p, 16, 14)
        self._draw_slow_zone_legend(p, 200, 14)
        self._draw_tof_legend(p, 16, 30)

        d_px, cx, cy = self._body()
        ppm = d_px / self.diameter
        pt = self._pt

        self._range_px_per_cm = None
        self._draw_range(p, pt, top=RANGE_TOP, width=w)
        self._draw_tof_field(p)
        self._draw_chassis(p, pt, d_px, cx, cy)
        self._draw_pan(p, pt, d_px)
        self._draw_tof_rays(p)
        self._draw_tof_sensor(p)
        self._draw_wheel_bars(p, ppm, d_px, cx, cy, w)
        if self.state is None:
            p.setPen(theme.qc(theme.BAD))
            p.setFont(_font(14, True))
            p.drawText(QRectF(0, 14, w - 16, 20), Qt.AlignmentFlag.AlignRight, "NO DATA")

    def _draw_chassis(self, p: QPainter, pt, d_px: float, cx: float, cy: float) -> None:
        p.setPen(QPen(theme.qc("#59627a"), 2))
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

    def _draw_range(self, p: QPainter, pt, top: float, width: float) -> None:
        if not self.range_there():
            return
        on_pan = self.rs["on_pan"]
        reading = self._sensor(self.rs.get("sensor", "range"))
        if on_pan:
            # The fan turns with the mast and covers every angle the pan can reach.
            origin = pt(self.mast["x_m"], self.mast["y_m"])
            spec, a = self.d.actuator(self.mast["actuator"]), self._act(self.mast["actuator"])
            ends = sorted(self._pan_angle(v) for v in ((spec.min, spec.max) if spec else (-90.0, 90.0)))
            lo, hi = max(ends[0], -math.pi / 2), min(ends[1], math.pi / 2)
            aim = self._pan_angle(a.applied) if a is not None else 0.0
            length = min(origin.y() - top - 6, width / 2 - 64)
            offset_cm = self.rs["x_m"] * 100.0
            fan = self.tof_fan()
            need = max([50.0, self.slow_cm or 0.0] + [cm for cm, _ in self.returns.values()]
                       + ([reading.value] if reading is not None and reading.valid else [])
                       + ([100.0 * r.dist_m for r in fan.rays] if fan is not None else []))
            view = next((v for v in VIEW_STEPS_CM if v >= need and v <= self.range_max), self.range_max)
            step = RING_STEP_CM.get(int(view), 100 if view <= 500 else 200)
        else:
            origin = pt(self.rs.get("x_m", self.diameter / 2), self.rs.get("y_m", 0))
            lo, hi, aim, offset_cm = -math.radians(28), math.radians(28), 0.0, 0.0
            length = origin.y() - top - 6
            view = self.range_max
            step = 100 if view <= 500 else 200
        if length < 40:
            return
        scale = length / (view + offset_cm)
        self._range_px_per_cm = scale
        half = math.radians(float(self.rs.get("fov_deg", 15)) / 2)
        p.setFont(_font(10))

        def at(angle: float, r: float) -> QPointF:
            """A point r pixels from the origin, `angle` radians left of straight ahead."""
            return QPointF(origin.x() - math.sin(angle) * r, origin.y() - math.cos(angle) * r)

        def px(cm: float) -> float:
            return (cm + offset_cm) * scale

        def arc(r: float, a0: float, a1: float) -> QPainterPath:
            path = QPainterPath()
            rect = QRectF(origin.x() - r, origin.y() - r, 2 * r, 2 * r)
            path.arcMoveTo(rect, math.degrees(math.pi / 2 + a0))
            path.arcTo(rect, math.degrees(math.pi / 2 + a0), math.degrees(a1 - a0))
            return path

        def wedge(r: float, colour, alpha: int) -> None:
            path = QPainterPath(origin)
            path.lineTo(at(aim - half, r))
            path.lineTo(at(aim + half, r))
            path.closeSubpath()
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(theme.qc(colour, alpha))
            p.drawPath(path)

        p.setBrush(Qt.BrushStyle.NoBrush)
        for cm in range(step, int(view) + 1, step):
            p.setPen(QPen(theme.qc(theme.BORDER), 1))
            p.drawPath(arc(px(cm), lo, hi))
            p.setPen(theme.qc(theme.DIM))
            pos = at(lo, px(cm))
            p.drawText(QPointF(pos.x() + 4, pos.y() - 2), f"{cm} cm" if view <= 100 else f"{cm / 100:g} m")
        wedge(length, theme.INFO, 18)      # field of view, faint

        slowed = self._slowed()
        if self.slow_cm and self.slow_cm <= view:    # the slow zone; solid while the firmware caps
            p.setPen(QPen(theme.qc(theme.WARN), 1.5,
                          Qt.PenStyle.SolidLine if slowed else Qt.PenStyle.DashLine))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawPath(arc(px(self.slow_cm), lo, hi))

        if on_pan:      # what has been seen at each pan angle, oldest first so the newest is on top
            now = self.clock()
            p.setPen(Qt.PenStyle.NoPen)
            for deg, (cm, t) in sorted(self.returns.items(), key=lambda kv: kv[1][1]):
                fresh = max(0.0, 1.0 - (now - t) / RETURN_FADE_S)
                near = bool(self.warn_below and cm < self.warn_below)
                p.setBrush(theme.qc(theme.WARN if near else theme.INFO, int(70 + 185 * fresh)))
                p.drawEllipse(at(self._pan_angle(deg), px(min(cm, view))), 2.6, 2.6)

        if reading is not None and reading.valid:
            v = min(reading.value, view)
            r = px(v)
            colour = theme.WARN if (slowed or (self.warn_below and v < self.warn_below)) else theme.INFO
            wedge(r, colour, 90)
            p.setPen(QPen(theme.qc(colour), 4, cap=Qt.PenCapStyle.RoundCap))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawPath(arc(r, aim - half * 1.8, aim + half * 1.8))
            p.setFont(_font(13, True))
            p.setPen(theme.qc(colour))
            text = f"{reading.value:.0f} cm" + ("  SLOWED" if slowed else "")
            pos = at(aim - half * 1.8, r)
            p.drawText(QPointF(pos.x() + 10, pos.y() + 5), text)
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
