"""A live drawing of a game controller's sticks, triggers and buttons.

Controls are SDL GameController positions; the layout decides where each is drawn and the label set
decides the letters on the face buttons, never which physical button is meant.
"""
from __future__ import annotations

from PyQt6.QtCore import QPointF, QRectF, QSize, Qt
from PyQt6.QtGui import QFont, QPainter, QPainterPath, QPen
from PyQt6.QtWidgets import QSizePolicy, QWidget

from robo.console import theme
from robo.console.gamepad import DEFAULT_LABELS, FACE_CAPS, LABEL_SETS, PadSnapshot, system_caps

W, H = 360, 256
LEGEND_Y = 238
LAYOUTS = {
    "xbox": "Xbox-style (left stick top, d-pad below it)",
    "symmetric": "PlayStation / Switch Pro style (d-pad top, sticks below)",
}
DEFAULT_LAYOUT = "xbox"
# Centres in the W x H drawing; the centre buttons are (x, y) of each button.
GEOMETRY = {
    "xbox": {"leftstick": (94, 88), "rightstick": (226, 146), "dpad": (134, 146), "face": (266, 88),
             "back": (150, 96), "guide": (180, 64), "start": (210, 96)},
    "symmetric": {"leftstick": (128, 152), "rightstick": (232, 152), "dpad": (80, 94), "face": (280, 94),
                  "back": (136, 62), "guide": (180, 152), "start": (224, 62)},
}
# The left half of each outline, as cubic segments (control 1, control 2, end) from the start point;
# the right half is its mirror image about x = W/2. Each half starts at the top centre and ends at the
# bottom centre, so the shape is one smooth closed path.
_BODY = {
    # Short grips that splay outwards, the valley between them just under the d-pad and right stick.
    "xbox": ((180, 40), (
        ((150, 40), (112, 30), (80, 30)),        # top edge, rising to the shoulder
        ((46, 30), (24, 44), (19, 76)),          # shoulder
        ((14, 112), (14, 162), (24, 198)),       # outer edge of the grip
        ((31, 220), (54, 230), (73, 225)),       # end of the grip
        ((92, 220), (104, 204), (118, 190)),     # inner edge of the grip
        ((134, 179), (154, 182), (180, 182)),    # valley under the d-pad
    )),
    # Long, nearly parallel grips under the d-pad and face buttons; the sticks sit between them.
    "symmetric": ((180, 36), (
        ((140, 36), (100, 30), (66, 30)),
        ((36, 30), (20, 44), (17, 74)),
        ((14, 118), (18, 180), (26, 208)),
        ((31, 226), (48, 233), (64, 230)),
        ((82, 227), (92, 216), (94, 202)),
        ((96, 192), (110, 190), (124, 192)),
        ((148, 194), (162, 196), (180, 196)),
    )),
}
# The left bumper: a band along the top of the left shoulder, from its inner end round the corner.
_BUMPER = ((112, 28), (
    ((112, 22), (96, 18), (74, 18)),
    ((44, 18), (24, 28), (18, 46)),
    ((17, 52), (22, 52), (25, 47)),
    ((34, 34), (52, 32), (74, 32)),
    ((92, 32), (104, 33), (112, 34)),
))
_TRIGGER_W, _TRIGGER_H = 70.0, 14.0
_TRIGGER_X = (40.0, W - 40.0 - _TRIGGER_W)


def _mirror(p: tuple[float, float]) -> QPointF:
    return QPointF(W - p[0], p[1])


def _half(start, segments, right: bool) -> QPainterPath:
    pt = _mirror if right else (lambda q: QPointF(*q))
    path = QPainterPath(pt(start))
    for c1, c2, end in segments:
        path.cubicTo(pt(c1), pt(c2), pt(end))
    return path


def body_path(layout: str) -> QPainterPath:
    """The pad's outline in drawing coordinates."""
    start, segments = _BODY[layout if layout in _BODY else DEFAULT_LAYOUT]
    path = _half(start, segments, right=False)
    points = [start] + [end for _c1, _c2, end in segments]
    for i in range(len(segments) - 1, -1, -1):      # back up the right side
        c1, c2, _end = segments[i]
        path.cubicTo(_mirror(c2), _mirror(c1), _mirror(points[i]))
    path.closeSubpath()
    return path


def bumper_path(side: str) -> QPainterPath:
    path = _half(*_BUMPER, right=side == "right")
    path.closeSubpath()
    return path


def _trigger_path(x: float) -> QPainterPath:
    """A trigger seen from the front: rounded on top, flat where it meets the bumper."""
    path = QPainterPath()
    path.moveTo(x, 2 + _TRIGGER_H)
    path.cubicTo(x, 2, x, 2, x + 8, 2)
    path.lineTo(x + _TRIGGER_W - 8, 2)
    path.cubicTo(x + _TRIGGER_W, 2, x + _TRIGGER_W, 2, x + _TRIGGER_W, 2 + _TRIGGER_H)
    path.closeSubpath()
    return path


class PadView(QWidget):
    def __init__(self, layout: str = DEFAULT_LAYOUT, labels: str = DEFAULT_LABELS,
                 parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.layout_name = layout if layout in LAYOUTS else DEFAULT_LAYOUT
        self.labels = labels if labels in LABEL_SETS else DEFAULT_LABELS
        self.snap: PadSnapshot | None = None
        self.highlight: dict[str, str] = {}      # control -> colour (mapped roles)
        self.role_names: dict[str, str] = {}     # control -> role name, for the legend
        # Shrinks below the drawing's own size only when the window is too short for the Setup tab.
        self.setMinimumSize(W, int(H * 0.85))
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)

    def sizeHint(self) -> QSize:
        return QSize(W, int(H * 1.3))

    def set_look(self, layout: str, labels: str) -> None:
        self.layout_name = layout if layout in LAYOUTS else DEFAULT_LAYOUT
        self.labels = labels if labels in LABEL_SETS else DEFAULT_LABELS
        self.update()

    def show_snapshot(self, snap: PadSnapshot | None) -> None:
        if snap is None and self.snap is None:
            return
        self.snap = snap
        self.update()

    def _b(self, name: str) -> bool:
        return bool(self.snap and self.snap.buttons.get(name))

    def _a(self, name: str) -> float:
        return self.snap.axes.get(name, 0.0) if self.snap else 0.0

    def button_rects(self) -> dict[str, QRectF]:
        """Where each button is drawn, in drawing coordinates (the same SDL name in either layout)."""
        g = GEOMETRY[self.layout_name]
        r: dict[str, QRectF] = {}
        cx, cy = g["dpad"]
        for name, dx, dy in (("dpup", 0, -1), ("dpdown", 0, 1), ("dpleft", -1, 0), ("dpright", 1, 0)):
            r[name] = QRectF(cx + dx * 16 - 8, cy + dy * 16 - 8, 16, 16)
        cx, cy = g["face"]
        for name, dx, dy in (("y", 0, -1), ("a", 0, 1), ("x", -1, 0), ("b", 1, 0)):
            r[name] = QRectF(cx + dx * 19 - 9, cy + dy * 19 - 9, 18, 18)
        for name, w in (("back", 36), ("start", 36), ("guide", 20)):
            x, y = g[name]
            r[name] = QRectF(x - w / 2, y - 7 if w > 20 else y - 10, w, 14 if w > 20 else 20)
        for name, side in (("leftshoulder", "left"), ("rightshoulder", "right")):
            r[name] = bumper_path(side).boundingRect()
        for name in ("leftstick", "rightstick"):
            x, y = g[name]
            r[name] = QRectF(x - 28, y - 28, 56, 56)
        return r

    def paintEvent(self, _ev) -> None:
        p = QPainter(self)
        if not p.isActive():       # no backing store (a window being closed or destroyed): nothing to draw on
            return
        try:
            self._draw(p)
        finally:
            p.end()                # never leave the painter to Python's garbage collector, mid-teardown

    def _draw(self, p: QPainter) -> None:
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        s = min(self.width() / W, self.height() / H)
        p.translate((self.width() - W * s) / 2, (self.height() - H * s) / 2)
        p.scale(s, s)
        f = QFont()
        f.setPixelSize(9)
        f.setBold(True)
        p.setFont(f)
        g = GEOMETRY[self.layout_name]
        rects = self.button_rects()
        caps, sys_ = FACE_CAPS[self.labels], system_caps(self.labels)
        # triggers, behind the body
        for x, trig in zip(_TRIGGER_X, ("lefttrigger", "righttrigger")):
            v = max(0.0, min(1.0, self._a(trig)))
            shape = _trigger_path(x)
            p.setPen(QPen(theme.qc(theme.BORDER), 1))
            p.setBrush(theme.qc(theme.PANEL))
            p.drawPath(shape)
            if v > 0:
                p.save()
                p.setClipPath(shape)
                p.fillRect(QRectF(x, 2, _TRIGGER_W * v, _TRIGGER_H), theme.qc(theme.INFO))
                p.restore()
            text_r, text = QRectF(x, 2, _TRIGGER_W, _TRIGGER_H), f"{sys_[trig]} {v:.1f}"
            p.setPen(theme.qc(theme.MUTED))
            p.drawText(text_r, Qt.AlignmentFlag.AlignCenter, text)
            if v > 0:
                p.save()
                p.setClipRect(QRectF(x, 2, _TRIGGER_W * v, _TRIGGER_H))
                p.setPen(theme.qc("#101216"))      # dark where the fill is under the text
                p.drawText(text_r, Qt.AlignmentFlag.AlignCenter, text)
                p.restore()
        p.setPen(QPen(theme.qc(theme.BORDER), 2))
        p.setBrush(theme.qc(theme.PANEL_2))
        p.drawPath(body_path(self.layout_name))
        for name, side in (("leftshoulder", "left"), ("rightshoulder", "right")):
            self._shape(p, bumper_path(side), name)
            r = rects[name]
            label_r = QRectF(r.left() + 16, r.top(), r.width() - 16, 15) if side == "left" else \
                QRectF(r.left(), r.top(), r.width() - 16, 15)
            self._label(p, label_r, name, sys_[name])
        # sticks
        for click, ax, ay in (("leftstick", "leftx", "lefty"), ("rightstick", "rightx", "righty")):
            cx, cy = g[click]
            on = self._b(click)
            p.setPen(QPen(theme.qc(self.highlight.get(click, theme.BORDER) if on else theme.BORDER), 2))
            p.setBrush(theme.qc(theme.INFO if on else theme.PANEL))
            p.drawEllipse(QPointF(cx, cy), 28, 28)
            dot = QPointF(cx + self._a(ax) * 19, cy + self._a(ay) * 19)
            p.setPen(Qt.PenStyle.NoPen)
            moved = abs(self._a(ax)) > 0.05 or abs(self._a(ay)) > 0.05
            p.setBrush(theme.qc(theme.INFO if moved else theme.MUTED))
            if on:
                p.setBrush(theme.qc("#101216"))
            p.drawEllipse(dot, 9, 9)
        # the d-pad's cross, then its four arms on it
        cx, cy = g["dpad"]
        cross = QPainterPath()
        cross.addRect(QRectF(cx - 8, cy - 24, 16, 48))
        cross.addRect(QRectF(cx - 24, cy - 8, 48, 16))
        cross.setFillRule(Qt.FillRule.WindingFill)
        p.setPen(QPen(theme.qc(theme.BORDER), 1.5))
        p.setBrush(theme.qc(theme.PANEL))
        p.drawPath(cross.simplified())
        for name in ("dpup", "dpdown", "dpleft", "dpright"):
            self._button(p, rects[name], name, "")
        for name in ("y", "a", "x", "b"):
            self._button(p, rects[name], name, caps[name], round_=True)
        f.setPixelSize(8)
        p.setFont(f)
        self._button(p, rects["back"], "back", sys_["back"])
        self._button(p, rects["start"], "start", sys_["start"])
        self._button(p, rects["guide"], "guide", "●", round_=True)
        if self.snap is None:
            f.setPixelSize(12)
            p.setFont(f)
            p.setPen(theme.qc(theme.MUTED))
            p.drawText(QRectF(115, 0, 130, 22), Qt.AlignmentFlag.AlignCenter, "no pad bound")
        self._legend(p)

    def _legend(self, p: QPainter) -> None:
        f = QFont()
        f.setPixelSize(10)
        p.setFont(f)
        x = 22.0
        shown: set[str] = set()
        for control, name in self.role_names.items():
            colour = self.highlight.get(control)
            if colour is None or name in shown:
                continue
            shown.add(name)
            p.setPen(QPen(theme.qc(colour), 1.5))
            p.setBrush(theme.qc(theme.PANEL))
            p.drawRoundedRect(QRectF(x, LEGEND_Y + 3, 10, 10), 2, 2)
            p.setPen(theme.qc(theme.MUTED))
            w = 12 + 6.0 * len(name) + 10
            p.drawText(QRectF(x + 14, LEGEND_Y, w, 16), Qt.AlignmentFlag.AlignVCenter, name)
            x += w + 6

    def _shape(self, p: QPainter, shape: QPainterPath, name: str) -> None:
        on = self._b(name)
        role_colour = self.highlight.get(name)
        p.setPen(QPen(theme.qc(role_colour or theme.BORDER), 1.5))
        p.setBrush(theme.qc((role_colour or theme.INFO) if on else theme.PANEL))
        p.drawPath(shape)

    def _label(self, p: QPainter, r: QRectF, name: str, label: str) -> None:
        p.setPen(theme.qc("#101216" if self._b(name) else theme.MUTED))
        p.drawText(r, Qt.AlignmentFlag.AlignCenter, label)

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
            self._label(p, r, name, label)
