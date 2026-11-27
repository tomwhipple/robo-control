"""A live drawing of a game controller's sticks, triggers and buttons.

Controls are SDL GameController positions; the layout decides where each is drawn and the label set
decides the letters on the face buttons, never which physical button is meant.
"""
from __future__ import annotations

from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QFont, QPainter, QPen
from PyQt6.QtWidgets import QSizePolicy, QWidget

from robo.console import theme
from robo.console.gamepad import DEFAULT_LABELS, FACE_CAPS, LABEL_SETS, PadSnapshot, system_caps

W, H = 360, 228
LAYOUTS = {
    "xbox": "Xbox-style (left stick top, d-pad below it)",
    "symmetric": "PlayStation / Switch Pro style (d-pad top, sticks below)",
}
DEFAULT_LAYOUT = "xbox"
# Centres in the 360x228 drawing; the centre buttons are (x, y) of each button.
GEOMETRY = {
    "xbox": {"leftstick": (95, 88), "rightstick": (225, 146), "dpad": (140, 146), "face": (275, 88),
             "back": (143, 96), "guide": (180, 68), "start": (217, 96)},
    "symmetric": {"leftstick": (105, 146), "rightstick": (225, 146), "dpad": (70, 98), "face": (290, 98),
                  "back": (142, 96), "guide": (180, 96), "start": (218, 96)},
}


class PadView(QWidget):
    def __init__(self, layout: str = DEFAULT_LAYOUT, labels: str = DEFAULT_LABELS,
                 parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.layout_name = layout if layout in LAYOUTS else DEFAULT_LAYOUT
        self.labels = labels if labels in LABEL_SETS else DEFAULT_LABELS
        self.snap: PadSnapshot | None = None
        self.highlight: dict[str, str] = {}      # control -> colour (mapped roles)
        self.role_names: dict[str, str] = {}     # control -> role name, for the legend
        self.setFixedHeight(int(H * 1.45))
        self.setMinimumWidth(W)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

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
        for name, w in (("back", 30), ("start", 30), ("guide", 20)):
            x, y = g[name]
            r[name] = QRectF(x - w / 2, y - 7, w, 14)
        for name, x in (("leftshoulder", 40), ("rightshoulder", 250)):
            r[name] = QRectF(x, 20, 70, 16)
        for name in ("leftstick", "rightstick"):
            x, y = g[name]
            r[name] = QRectF(x - 28, y - 28, 56, 56)
        return r

    def paintEvent(self, _ev) -> None:
        p = QPainter(self)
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
        p.setPen(QPen(theme.qc(theme.BORDER), 2))
        p.setBrush(theme.qc(theme.PANEL_2))
        p.drawRoundedRect(QRectF(20, 42, 320, 156), 60, 60)
        # triggers and bumpers
        for x, trig, sh in ((40, "lefttrigger", "leftshoulder"), (250, "righttrigger", "rightshoulder")):
            v = max(0.0, self._a(trig))
            p.setPen(QPen(theme.qc(theme.BORDER), 1))
            p.setBrush(theme.qc(theme.PANEL))
            p.drawRoundedRect(QRectF(x, 2, 70, 14), 4, 4)
            p.setBrush(theme.qc(theme.INFO))
            p.setPen(Qt.PenStyle.NoPen)
            p.drawRoundedRect(QRectF(x, 2, 70 * v, 14), 4, 4)
            p.setPen(theme.qc("#101216" if v > 0.5 else theme.MUTED))
            p.drawText(QRectF(x, 2, 70, 14), Qt.AlignmentFlag.AlignCenter, f"{sys_[trig]} {v:.1f}")
            self._button(p, rects[sh], sh, sys_[sh])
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
        for name in ("dpup", "dpdown", "dpleft", "dpright"):
            self._button(p, rects[name], name, "")
        for name in ("y", "a", "x", "b"):
            self._button(p, rects[name], name, caps[name], round_=True)
        f.setPixelSize(8)
        p.setFont(f)
        self._button(p, rects["back"], "back", sys_["back"])
        self._button(p, rects["start"], "start", sys_["start"])
        self._button(p, rects["guide"], "guide", "●", round_=True)
        f.setPixelSize(9)
        p.setFont(f)
        if self.snap is None:
            f.setPixelSize(12)
            p.setFont(f)
            p.setPen(theme.qc(theme.MUTED))
            p.drawText(QRectF(115, 6, 130, 22), Qt.AlignmentFlag.AlignCenter, "no pad bound")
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
            p.drawRoundedRect(QRectF(x, 208, 10, 10), 2, 2)
            p.setPen(theme.qc(theme.MUTED))
            w = 12 + 6.0 * len(name) + 10
            p.drawText(QRectF(x + 14, 205, w, 16), Qt.AlignmentFlag.AlignVCenter, name)
            x += w + 6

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
