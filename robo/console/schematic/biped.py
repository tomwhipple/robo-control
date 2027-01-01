"""The biped's schematic: the robot posed by its joint angles, attitude, power and arming, from the description.

The figure is the robot's skeleton in the torso's frame (x forward, y to its left, z up), each joint turned by its
measured angle (`skeleton`): a front view, so the robot's right side is on the viewer's left, and a side view facing
right with the right limbs in front. The joints are the description's actuators (`R_` and `L_` name the side, the
rest of the name the joint); the chain, the axes and the signs are the biped's own (its simulator model's, which its
bus angles are in, unchanged): hip yaw, roll, pitch, knee, ankle pitch, ankle roll down each leg; shoulder and elbow
pitch; neck yaw. The segment lengths are the description's `geometry` (`Build`), the lab biped's where it gives none.
A joint's dot is amber at a limit and red on a fault (`active` false: bipedd's servo error); a joint with no measured
angle is a hollow dot drawn at zero, and with none measured at all the figure is drawn faint and says so, since a
robot standing at all zeros would look the same. The torso's tilt is not in the figure: attitude
is the torso's up vector, sensors `up_x`, `up_y`, `up_z`: a dot that leaves the centre as the robot tilts,
with the firmware's fall angle (45 degrees, `up_z` < 0.707) as a ring. Power is `pack`, `rail` and `vbat`
against the description's power range, and the battery guard's level `batt_level` (0 ok, 1 warn, 2
landing, 3 safe). The link state (State.mode) and ARMED (State.flags) head it.

Whatever the robot does not report is left out, or said to be absent; arms and a head are drawn only when the
description has their joints; a joint the figure has no place for is named under it with its angle. With no State
it draws the figure faint and says NO DATA.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields
from typing import Mapping

from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QFont, QPainter, QPen, QPolygonF
from PyQt6.QtWidgets import QSizePolicy, QToolTip, QWidget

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


# ---- the skeleton ---------------------------------------------------------------------------------------------------
Vec = tuple[float, float, float]
Mat = tuple[Vec, Vec, Vec]
IDENTITY: Mat = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
FIGURE_JOINTS = frozenset(LEG_ORDER) | {"shoulder", "elbow", "neck_yaw"}     # the joints the figure has a place for
RIGHT_COLOUR, LEFT_COLOUR = "#d3d9e6", "#7d879b"
LIMIT_SHARE = 0.02      # a joint within this share of its range of a stop is at a limit


@dataclass(frozen=True)
class Build:
    """The biped's segment lengths, metres, in the torso's frame (origin: the hip yaw axes' height on the centre
    line). Each is a `geometry` key of the description; the defaults are the lab biped's by design."""
    hip_y_m: float = 0.042               # a hip yaw axis from the centre line
    hip_roll_drop_m: float = 0.04511     # hip yaw axis down to the hip roll axis
    hip_pitch_drop_m: float = 0.050      # ... down to the hip pitch axis
    thigh_m: float = 0.110
    shin_m: float = 0.110
    ankle_roll_drop_m: float = 0.058     # ankle pitch axis down to the ankle roll axis
    sole_drop_m: float = 0.01836         # ankle roll axis down to the sole
    foot_fwd_m: float = 0.075            # the sole ahead of the ankle, behind it, outboard and inboard of it
    foot_back_m: float = 0.055
    foot_out_m: float = 0.0605
    foot_in_m: float = 0.0235
    shoulder_y_m: float = 0.10335
    shoulder_z_m: float = 0.14076
    upper_arm_m: float = 0.160
    forearm_m: float = 0.160
    head_z_m: float = 0.1683             # the head's base above the origin, and its box
    head_h_m: float = 0.060
    head_half_w_m: float = 0.031
    head_fwd_m: float = 0.028
    head_back_m: float = 0.025
    torso_fwd_m: float = 0.0409          # the torso's box
    torso_back_m: float = 0.0614
    torso_half_w_m: float = 0.0613
    torso_top_m: float = 0.1364

    @classmethod
    def of(cls, geometry: Mapping | None) -> "Build":
        given = {}
        for f in fields(cls):
            try:
                given[f.name] = float((geometry or {})[f.name])
            except (KeyError, TypeError, ValueError):
                continue
        return cls(**given)

    @property
    def leg_m(self) -> float:
        return (self.hip_roll_drop_m + self.hip_pitch_drop_m + self.thigh_m + self.shin_m + self.ankle_roll_drop_m
                + self.sole_drop_m)

    @property
    def arm_m(self) -> float:
        return self.upper_arm_m + self.forearm_m


def _rx(a: float) -> Mat:
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _ry(a: float) -> Mat:
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rz(a: float) -> Mat:
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _mul(a: Mat, b: Mat) -> Mat:
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))   # type: ignore


def _at(p: Vec, r: Mat, v: Vec) -> Vec:
    """p + r v: the point v of a frame turned by r and placed at p."""
    return tuple(p[i] + sum(r[i][k] * v[k] for k in range(3)) for i in range(3))   # type: ignore[return-value]


def _chain(steps: list[tuple[str, Vec, Mat]]) -> tuple[dict[str, Vec], Vec, Mat]:
    """Joints down a limb: each is `offset` from the one before, in that one's frame, and then turns the frame."""
    p, r, out = (0.0, 0.0, 0.0), IDENTITY, {}
    for name, offset, turn in steps:
        p = _at(p, r, offset)
        r = _mul(r, turn)
        out[name] = p
    return out, p, r


def skeleton(q: Mapping[str, float], b: Build = Build()) -> dict[str, Vec]:
    """Where the robot's joints and ends are in the torso's frame (x forward, y left, z up; metres) for the joint
    angles `q` (radians, by actuator name; a joint not given is 0). All zeros is the robot standing straight, arms
    down. Keys: each joint by its name; `<S>_hand`; `<S>_sole` and `<S>_foot`, the corners of the sole and of the
    foot's top (toe outboard, toe inboard, heel inboard, heel outboard); `head`, the head box's corners (the base's
    four, then the top's); `nose`, a point ahead of the head's face."""
    out: dict[str, Vec] = {}
    for side, s in (("R", -1.0), ("L", 1.0)):
        a = lambda joint: float(q.get(f"{side}_{joint}", 0.0))       # noqa: E731
        leg, p, r = _chain([
            (f"{side}_hip_yaw", (0.0, s * b.hip_y_m, 0.0), _rz(a("hip_yaw"))),
            (f"{side}_hip_roll", (0.0, 0.0, -b.hip_roll_drop_m), _rx(a("hip_roll"))),
            (f"{side}_hip_pitch", (0.0, 0.0, -b.hip_pitch_drop_m), _ry(a("hip_pitch"))),
            (f"{side}_knee", (0.0, 0.0, -b.thigh_m), _ry(-a("knee"))),      # the knee's axis is -y: negative flexes
            (f"{side}_ankle", (0.0, 0.0, -b.shin_m), _ry(a("ankle"))),
            (f"{side}_ankle_roll", (0.0, 0.0, -b.ankle_roll_drop_m), _rx(a("ankle_roll"))),
        ])
        out.update(leg)
        rim = ((b.foot_fwd_m, s * b.foot_out_m), (b.foot_fwd_m, -s * b.foot_in_m),
               (-b.foot_back_m, -s * b.foot_in_m), (-b.foot_back_m, s * b.foot_out_m))
        for k, (x, y) in enumerate(rim):
            out[f"{side}_sole{k}"] = _at(p, r, (x, y, -b.sole_drop_m))
            out[f"{side}_foot{k}"] = _at(p, r, (x, y, 0.0))
        arm, p, r = _chain([
            (f"{side}_shoulder", (0.0, s * b.shoulder_y_m, b.shoulder_z_m), _ry(a("shoulder"))),
            (f"{side}_elbow", (0.0, 0.0, -b.upper_arm_m), _ry(a("elbow"))),
        ])
        out.update(arm)
        out[f"{side}_hand"] = _at(p, r, (0.0, 0.0, -b.forearm_m))
    head, p, r = _chain([("neck_yaw", (0.0, 0.0, b.head_z_m), _rz(float(q.get("neck_yaw", 0.0))))])
    out.update(head)
    box = ((b.head_fwd_m, b.head_half_w_m), (b.head_fwd_m, -b.head_half_w_m), (-b.head_back_m, -b.head_half_w_m),
           (-b.head_back_m, b.head_half_w_m))
    for k, z in enumerate((0.0, b.head_h_m)):
        for j, (x, y) in enumerate(box):
            out[f"head{4 * k + j}"] = _at(p, r, (x, y, z))
    out["nose"] = _at(p, r, (b.head_fwd_m + 0.02, 0.0, b.head_h_m / 2))
    return out


def _hull(points: list[QPointF]) -> QPolygonF:
    """The convex outline of a few points (a box's corners in a view)."""
    pts = sorted({(p.x(), p.y()) for p in points})
    if len(pts) < 3:
        return QPolygonF([QPointF(x, y) for x, y in pts])

    def half(seq):
        h: list[tuple[float, float]] = []
        for p in seq:
            while len(h) >= 2 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h[:-1]

    return QPolygonF([QPointF(x, y) for x, y in half(pts) + half(reversed(pts))])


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
        self.build = Build.of(description.geometry)
        self.specs = {a.name: a for a in description.actuators}
        self.has_arm = {side: bool(self.groups.get((side, "arm"))) for side in ("R", "L")}
        self.has_leg = {side: bool(self.groups.get((side, "leg"))) for side in ("R", "L")}
        self.has_head = any(k[1] == "head" for k in self.groups)
        self.state: pb.State | None = None
        self._dots: list[tuple[QPointF, str]] = []       # the joints' dots as last painted, for the tooltip
        self.setMouseTracking(True)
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

    def angle(self, name: str) -> float | None:
        """A joint's measured angle; None when the State does not carry one for it."""
        a = self._act(name)
        return a.measured if a is not None and a.has_measured else None

    def angles(self) -> dict[str, float]:
        """The measured angles the figure is posed with; a joint without one is left out (and drawn at zero)."""
        return {n: v for n in self.specs if (v := self.angle(n)) is not None}

    def joint_status(self, name: str) -> str:
        """"fault" (its servo reports an error), "unknown" (no measured angle), "limit" (at a stop) or "ok"."""
        a = self._act(name)
        if a is not None and not a.active:
            return "fault"
        v = self.angle(name)
        if v is None:
            return "unknown"
        spec = self.specs[name]
        span = (spec.max - spec.min) or 1.0
        return "limit" if min(v - spec.min, spec.max - v) < LIMIT_SHARE * span else "ok"

    def pose(self) -> dict[str, Vec]:
        return skeleton(self.angles(), self.build)

    def extras(self) -> list[ActuatorSpec]:
        """The description's joints the figure has no place for."""
        return [a for a in self.d.actuators
                if (joint_of(a.name) if side_of(a.name) else a.name) not in FIGURE_JOINTS]

    def joint_text(self, name: str) -> str:
        """A joint in words, for its tooltip and the line of extras: its label, angle and range."""
        spec = self.specs[name]
        deg = spec.unit == "rad"
        fmt = (lambda v: f"{math.degrees(v):+.0f}°") if deg else (lambda v: f"{v:+.2f}")
        v, status = self.angle(name), self.joint_status(name)
        said = "no measured angle" if v is None else fmt(v)
        note = {"fault": ", SERVO FAULT", "limit": ", at a limit"}.get(status, "")
        return f"{spec.label or name.replace('_', ' ')}: {said}{note} (range {fmt(spec.min)} to {fmt(spec.max)})"

    # -- where the figure is -----------------------------------------------------------------------
    def _body_rect(self) -> QRectF:
        w, h = float(self.width()), float(self.height())
        panel_w = max(170.0, min(260.0, w * 0.32))
        return QRectF(12, 44, w - panel_w - 30, h - 54)

    def views(self) -> dict[str, tuple[QRectF, QPointF, float]]:
        """The two views: each its rectangle, where the torso's origin is in it and the pixels a metre takes.
        The scale is fixed by the segment lengths, so the figure does not change size as it moves."""
        b, r = self.build, self._body_rect()
        top = max(b.head_z_m + b.head_h_m, b.shoulder_z_m + (b.arm_m if any(self.has_arm.values()) else 0.0),
                  b.torso_top_m)
        half_front = max(b.hip_y_m + 0.6 * b.leg_m, b.shoulder_y_m + 0.03)
        half_side = 0.8 * max(b.leg_m, b.arm_m)
        foot_h = 34.0       # the captions and the line of extras under the figure
        k = max(20.0, min((r.height() - foot_h) / (1.06 * (top + b.leg_m)),
                          (r.width() - 12) / (2 * (half_front + half_side))))
        wf = r.width() * half_front / (half_front + half_side)
        cy = r.top() + (r.height() - foot_h - (top + b.leg_m) * k) / 2 + top * k
        front = QRectF(r.left(), r.top(), wf, r.height() - foot_h)
        side = QRectF(r.left() + wf, r.top(), r.width() - wf, r.height() - foot_h)
        return {"front": (front, QPointF(front.center().x(), cy), k), "side": (side, QPointF(side.center().x(), cy), k)}

    def view_points(self) -> dict[str, dict[str, QPointF]]:
        """Every point of the pose in each view, in the widget's pixels. Front: the robot's left (+y) is on the
        viewer's right. Side: forward (+x) is to the right. Up is up in both."""
        pose, out = self.pose(), {}
        for name, (_rect, o, k) in self.views().items():
            axis = 1 if name == "front" else 0
            out[name] = {key: QPointF(o.x() + p[axis] * k, o.y() - p[2] * k) for key, p in pose.items()}
        return out

    def mouseMoveEvent(self, ev) -> None:
        pos = ev.position()
        near = min(self._dots, key=lambda d: math.hypot(d[0].x() - pos.x(), d[0].y() - pos.y()), default=None)
        if near is not None and math.hypot(near[0].x() - pos.x(), near[0].y() - pos.y()) <= 10:
            QToolTip.showText(ev.globalPosition().toPoint(), self.joint_text(near[1]), self)
        else:
            QToolTip.hideText()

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
        side = QRectF(w - panel_w - 10, 44, panel_w, h - 54)
        self._draw_figure(p)
        y = self._draw_attitude(p, QRectF(side.x(), side.y(), side.width(), min(side.width(), side.height() * 0.5)))
        self._draw_power(p, QRectF(side.x(), y + 8, side.width(), side.bottom() - y - 8))

    def _draw_header(self, p: QPainter, w: float) -> None:
        p.setFont(_font(11))
        p.setPen(theme.qc(theme.MUTED))
        p.drawText(QRectF(16, 10, w * 0.5, 16), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                   "the joints' measured angles, in the torso's frame")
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

    def _draw_figure(self, p: QPainter) -> None:
        pts, views = self.view_points(), self.views()
        known = bool(self.angles())
        self._dots = []
        for name, caption in (("front", "FRONT  (its right is on the left)"), ("side", "SIDE  (facing right)")):
            rect, _o, _k = views[name]
            p.save()
            p.setClipRect(rect)
            self._draw_view(p, pts[name], name, known)
            p.restore()
            p.setFont(_font(10, True))
            p.setPen(theme.qc(theme.DIM))
            p.drawText(QRectF(rect.left(), rect.bottom(), rect.width(), 14), Qt.AlignmentFlag.AlignCenter, caption)
        body = self._body_rect()
        y = body.bottom() - 18
        p.setFont(_font(11))
        if self.state is not None and not known:
            p.setPen(theme.qc(theme.WARN))
            p.drawText(QRectF(body.left(), y, body.width(), 16), Qt.AlignmentFlag.AlignCenter,
                       "no joint angles reported: the figure is not the robot's pose")
            return
        x = body.left()
        for colour, text in ((RIGHT_COLOUR, "right"), (LEFT_COLOUR, "left")):
            p.setPen(QPen(theme.qc(colour), 4, cap=Qt.PenCapStyle.RoundCap))
            p.drawLine(QPointF(x + 2, y + 8), QPointF(x + 16, y + 8))
            p.setPen(theme.qc(theme.MUTED))
            p.drawText(QPointF(x + 22, y + 12), text)
            x += 22 + p.fontMetrics().horizontalAdvance(text) + 12
        extras = self.extras()
        if extras:
            p.setPen(theme.qc(theme.BAD if any(self.joint_status(a.name) == "fault" for a in extras) else theme.MUTED))
            text = "not in the figure: " + "; ".join(self.joint_text(a.name).split(" (range")[0] for a in extras)
            p.drawText(QRectF(x, y, body.right() - x, 16), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                       p.fontMetrics().elidedText(text, Qt.TextElideMode.ElideRight, int(body.right() - x)))

    def _draw_view(self, p: QPainter, pt: dict[str, QPointF], view: str, known: bool) -> None:
        """One view of the pose: the far side first, so the near limbs lie over it (front: both sides are beside
        each other; side: the left limbs are behind the torso, the right ones in front)."""
        b, alpha = self.build, 255 if known else 90
        o, k = self.views()[view][1:]

        def torso_pt(x: float, y: float, z: float) -> QPointF:
            return QPointF(o.x() + (y if view == "front" else x) * k, o.y() - z * k)

        def limb(side: str, names: list[str], width: float) -> None:
            colour = RIGHT_COLOUR if side == "R" else LEFT_COLOUR
            p.setPen(QPen(theme.qc(colour, alpha), width, cap=Qt.PenCapStyle.RoundCap,
                          join=Qt.PenJoinStyle.RoundJoin))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawPolyline(QPolygonF([pt[n] for n in names]))

        def leg(side: str) -> None:
            if not self.has_leg[side]:
                return
            limb(side, [f"{side}_{j}" for j in LEG_ORDER], 5.0)
            colour = RIGHT_COLOUR if side == "R" else LEFT_COLOUR
            p.setPen(QPen(theme.qc(colour, alpha), 1.5))
            p.setBrush(theme.qc(colour, alpha // 3))
            p.drawPolygon(_hull([pt[f"{side}_{part}{i}"] for part in ("sole", "foot") for i in range(4)]))

        def arm(side: str) -> None:
            if not self.has_arm[side]:
                return
            limb(side, [f"{side}_shoulder", f"{side}_elbow", f"{side}_hand"], 4.0)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(theme.qc(RIGHT_COLOUR if side == "R" else LEFT_COLOUR, alpha))
            p.drawEllipse(pt[f"{side}_hand"], 4.0, 4.0)

        def torso() -> None:
            corners = [torso_pt(x, y, z) for x in (b.torso_fwd_m, -b.torso_back_m)
                       for y in (b.torso_half_w_m, -b.torso_half_w_m) for z in (-b.hip_roll_drop_m, b.torso_top_m)]
            p.setPen(QPen(theme.qc("#59627a", alpha), 2))
            p.setBrush(theme.qc(theme.PANEL_2))
            p.drawPolygon(_hull(corners))
            if any(self.has_arm.values()):      # the shoulder girdle
                p.setPen(QPen(theme.qc("#59627a", alpha), 4, cap=Qt.PenCapStyle.RoundCap))
                p.drawLine(torso_pt(0, b.shoulder_y_m, b.shoulder_z_m), torso_pt(0, -b.shoulder_y_m, b.shoulder_z_m))
            if self.has_head:
                p.setPen(QPen(theme.qc("#59627a", alpha), 2))
                p.setBrush(theme.qc(theme.PANEL_2))
                p.drawPolygon(_hull([pt[f"head{i}"] for i in range(8)]))
                centre = QPointF(sum(pt[f"head{i}"].x() for i in range(8)) / 8, sum(pt[f"head{i}"].y() for i in range(8)) / 8)
                p.setPen(QPen(theme.qc(theme.INFO, alpha), 2, cap=Qt.PenCapStyle.RoundCap))
                p.drawLine(centre, pt["nose"])          # where the face looks

        far, near = ("L", "R") if view == "side" else ("R", "L")
        arm(far)
        leg(far)
        torso()
        leg(near)
        arm(near)
        for name in self.specs:
            if name not in pt:
                continue
            status = self.joint_status(name)
            colour = {"fault": theme.BAD, "limit": theme.WARN, "unknown": theme.MUTED}.get(status, theme.APPLIED)
            if status == "fault":
                p.setPen(QPen(theme.qc(theme.BAD), 1.5))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawEllipse(pt[name], 8.0, 8.0)
            p.setPen(QPen(theme.qc("#0d0f12"), 1) if status != "unknown" else QPen(theme.qc(colour), 1.5))
            p.setBrush(theme.qc(colour, alpha) if status != "unknown" else theme.qc(theme.PANEL))
            p.drawEllipse(pt[name], 4.0, 4.0)
            self._dots.append((pt[name], name))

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
