"""Map tab: the map a robot builds, drawn from its pose and map messages (docs/interfaces.md section 9).

Nothing here knows a robot: it shows what `robot/<id>/pose` and `robot/<id>/map/*` carry (a robot that publishes none
never gets the tab). The state is `robo.console.mapmodel.MapModel`; this file only paints it.

Drawing stays cheap. The grid lives in one cached image (`TileAtlas`, a pixel a cell); a tile that changes is
painted into it alone, and a repaint is that image drawn once with the view's transform plus a few shapes on top.
A 15 Hz pose therefore costs a blit and some vector drawing, never a pass over the map.
"""
from __future__ import annotations

import math
import os
import textwrap
import time
from dataclasses import dataclass
from html import escape as html_escape

from PyQt6.QtCore import QEvent, QPoint, QPointF, QRect, QRectF, QStringListModel, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import (QBrush, QFont, QFontMetrics, QImage, QRadialGradient, QPainter, QPainterPath, QPen, QPolygonF,
                         QTransform, QAction, QKeySequence)
from PyQt6.QtWidgets import (QGraphicsOpacityEffect, QMenu, QToolTip,QCheckBox, QComboBox, QCompleter, QDoubleSpinBox, QFrame, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
                             QLineEdit, QPlainTextEdit, QPushButton, QScrollArea, QSizePolicy, QVBoxLayout, QWidget)

import robo_v1_pb2 as pb
from robo import directorcontrol, mapcontrol, sensorstate, slam
from robo.director import questions
from robo.frontiers import Frontier, FrontierBoard
from robo.console import camera_why, join_place, theme, tof
from robo.console.camera import CameraView
from robo.console.join_preview import A_RGB, B_RGB, OLD_MAPPER_TEXT, JoinPreview, SavedGrids, occupancy_rgba
from robo.console.keyframe_images import KeyframeImages, mirror_address
from robo.console.objectedits import EditClient, EditsPanel, SeparateDialog
from robo.console.settings import Settings
from robo.console.mapmodel import (DEFAULT_LAYERS, DEFAULT_VIEW_RANGE_M, FLAG_ORDER, LAYER_LABELS, LAYERS, OFF_LIMITS_RGB,
                                   MapModel, ObjectView, TileKey, Wedge)
from robo.console.widgets import ElidedLabel, Pill
from robo.controller import RobotDescription

STALE_S = 2.0              # a pose older than this is shown as stale
FULL_REQUEST_EVERY_S = 10.0
MIN_SCALE, MAX_SCALE = 4.0, 3000.0     # pixels per metre
FLAG_COLOURS = {"LOST": theme.BAD, "STUCK": theme.BAD, "TILTED": theme.BAD, "SLIP": theme.WARN, "VISION_LOST": theme.WARN}
STATE_PILLS = {pb.POSE_TRACKING: ("TRACKING", theme.OK), pb.POSE_SLIPPING: ("SLIPPING", theme.WARN),
               pb.POSE_STUCK: ("STUCK", theme.BAD), pb.POSE_LOST: ("LOST", theme.BAD)}
PATH_COLOUR = theme.INFO
OBJECT_COLOUR = "#f59e0b"
ADD_MODIFIERS = Qt.KeyboardModifier.ControlModifier | Qt.KeyboardModifier.MetaModifier     # Ctrl (⌘ on macOS: Qt swaps them)
SELECTION_COLOUR = "#38bdf8"      # the objects of the selection (Ctrl+click, Shift+drag), and the ones an operator edited
LAB_COLOUR = theme.HOME
EXPLORE_BOX_COLOUR = "#38bdf8"
WEDGE_COLOUR = "#a3e635"       # the camera's field of view
TOF_DROP_COLOUR = tof.DROP_COLOUR    # a range sensor's return from below the floor's level
FRAME_H = 150                  # the selected frame's picture in the side panel (pixels high)
COMPASS_W = 48                # the compass mark's width: the inset keeps clear of it
OFF_LIMITS_COLOUR = "#%02x%02x%02x" % OFF_LIMITS_RGB
BAND_STEPS_M = (0.1, 0.25, 0.5, 1, 2, 5, 10, 20, 50)
BOX_EDIT_MAX_W = 240        # pixels: the area field holds four numbers
SIDE_W = 244                # the side panel, with room for its scroll bar
INSET_W, INSET_H = 0.32, 0.45   # the camera inset's largest share of the picture's width and height
INSET_MIN_W, INSET_MARGIN = 160, 10
INSET_CORNERS = ("top_right", "top_left", "bottom_left", "bottom_right")   # the four places, as MapCanvas.inset_spots lists them
INSET_SIZES = {"small": 0.6, "medium": 1.0, "large": 1.4}   # the share of INSET_W / INSET_H each size takes
INSET_FADED = 0.35             # how opaque the inset is while the robot's marker is under it
INSET_HYSTERESIS = 12          # pixels: it turns opaque again only once the marker is this far outside it
INSET_DRAG_PX = 5              # a press that moves less than this is a click, not a drag
PEEK_MAX_W, PEEK_MAX_H, PEEK_MIN_W = 280, 200, 180   # the hovered object's picture, at most (pixels)
MAX_LABELS = 30            # object names written at once at most; fewer when zoomed out; the rest are dots
OBJECTS_MODES = ("established", "all", "none")     # which objects are drawn in full; in "established" the others are faint dots
FAINT_NAMES_SCALE = 200.0      # pixels per metre: zoomed in this far (a fitted room is at about half of it) a faint dot may have its name
FRONTIER_COLOUR = "#22d3ee"        # a frontier the mapper offers (robo-control#124): diamond, its number beside it
FRONTIER_FAINT = "#1c6b78"         # the legend's swatch for one offered earlier and not now
HOME_MARKER_COLOUR = "#facc15"     # the home marker's yellow tape
HOME_SIDE_M = 0.30                 # its outer edge (the owner's tape measure, rover-bot docs/2026-12-09-home-marker.md)
HOME_MIN_R_PX = 5.0
STAGE_R_PX = 8.0                   # the staging spot's ring (a Go home run's first stop, rover-bot#149)
TRAIL_REQUEST_EVERY_S = 10.0       # a console that holds no MapTrail asks the robot for one this often ...
TRAIL_REQUESTS_MAX = 6             # ... this many times for a map (a robot that publishes none is not asked for ever)
TURN_MIN_PX = 12.0                 # placing map B: this close to the point it turns about, the mouse has no direction from it
PLACE_KEYS = (("Alt+Left", (-join_place.NUDGE_M, 0.0, 0.0)), ("Alt+Right", (join_place.NUDGE_M, 0.0, 0.0)),     # (right, down, turn)
              ("Alt+Up", (0.0, -join_place.NUDGE_M, 0.0)), ("Alt+Down", (0.0, join_place.NUDGE_M, 0.0)),
              ("Alt+Shift+Left", (0.0, 0.0, join_place.NUDGE_RAD)), ("Alt+Shift+Right", (0.0, 0.0, -join_place.NUDGE_RAD)))
PLACE_HINT ="drag B: move it   ·   Shift+drag: turn it   ·   beside B: pan   ·   Alt+arrows: 2 cm   ·   Alt+Shift+left, right: 0.5 deg"
FRONTIER_HALF = 7.0              # px: the diamond's half-diagonal (5 for an earlier one)
FRONTIER_HIT_PX = 11.0             # a hover or click this close to a frontier is on it
HOME_TIP_MAP = "The home marker (the yellow tape triangle): this map's origin, where the mapper says its map begins."
HOME_TIP_NONE = ("The home marker is drawn only for a map whose mapper says its origin is the home marker (MapStatus.home_map). "
                 "None says so now: this map has no home, or this mapper does not publish it yet.")
FRONTIER_TIP_OFFLINE = ("Frontiers: the edges of the known floor still to look at, with the numbers the director's reasons use. "
                        "Heard at each decision of a run: always with an external director; in an on-board run only when the "
                        "rover's mapper offers them for information (rover-bot#148).")
QUESTION_VIEWS = (("all", []), ("robot camera", [pb.ASK_VIEW_ROBOT]), ("lab cameras", [pb.ASK_VIEW_LAB]),
                  ("map", [pb.ASK_VIEW_MAP]), ("keyframes", [pb.ASK_VIEW_KEYFRAMES]))   # [] = the director's default views
ANSWER_LINES = 5          # the answers box under the question row shows this many lines (it scrolls)
ANSWERS_KEPT = 8          # answers listed, newest first
LABELLER_SILENT_S = 100.0  # the labeller publishes every 30 s: this long without MapObjects is a labeller that is down
ECHO_RECENT_S = 20.0      # the range sensor's cone is drawn while it has had a real echo this lately
PEEK_PAD = 0.35           # the crop around an object's box, as a share of the box's size on each side


class TileAtlas:
    """The grid as one image, a pixel a cell, covering the tiles seen so far plus a margin of one tile.

    `paint(model, keys, layers)` draws the given tiles into it (growing it when one falls outside: rare, and then
    everything is drawn again). `transform(scale, ...)` gives what `drawImage(0, 0, image)` needs."""

    def __init__(self) -> None:
        self.image: QImage | None = None
        self.tx0 = self.ty1 = 0
        self.cols = self.rows = 0
        self.n = 64
        self.cell_m = 0.05
        self.painted = 0             # tiles painted so far (tests: only changed tiles are painted again)

    def _covers(self, k: TileKey) -> bool:
        return (self.image is not None and self.tx0 <= k[0] < self.tx0 + self.cols
                and self.ty1 - self.rows < k[1] <= self.ty1)

    def reset(self) -> None:
        self.image = None

    def paint(self, model: MapModel, keys: set[TileKey], layers: frozenset[str]) -> None:
        if model.tile_cells != self.n or model.cell_m != self.cell_m:
            self.n, self.cell_m = model.tile_cells, model.cell_m
            self.image = None
        all_keys = model.tile_keys()
        if not all_keys:
            self.image = None
            return
        if self.image is None or any(not self._covers(k) for k in all_keys):
            xs, ys = [k[0] for k in all_keys], [k[1] for k in all_keys]
            self.tx0, self.ty1 = min(xs) - 1, max(ys) + 1
            self.cols, self.rows = max(xs) + 1 - self.tx0 + 1, self.ty1 - (min(ys) - 1) + 1
            self.image = QImage(self.cols * self.n, self.rows * self.n, QImage.Format.Format_RGBA8888)
            self.image.fill(Qt.GlobalColor.transparent)
            keys = all_keys
        p = QPainter(self.image)
        p.setCompositionMode(QPainter.CompositionMode.CompositionMode_Source)
        for tx, ty in keys:
            rgba = model.tile_rgba(tx, ty, layers)
            x, y = (tx - self.tx0) * self.n, (self.ty1 - ty) * self.n
            if rgba is None:
                p.fillRect(x, y, self.n, self.n, Qt.GlobalColor.transparent)
            else:
                tile = QImage(rgba.data, self.n, self.n, 4 * self.n, QImage.Format.Format_RGBA8888).copy()
                p.drawImage(x, y, tile)
            self.painted += 1
        p.end()

    def origin_m(self) -> tuple[float, float]:
        """The map position of the image's top-left corner."""
        return self.tx0 * self.n * self.cell_m, (self.ty1 + 1) * self.n * self.cell_m


# Where the map's +x points on the screen, and so (a quarter turn, never a mirror) where +y points: the screen's unit
# vectors (x right, y down) of the map's +x and +y axes. A map begun at home facing south has +x south, +y east, so
# "down" puts north up and east right.
ORIENTATIONS = {"down": ((0, 1), (1, 0)), "right": ((1, 0), (0, -1)), "up": ((0, -1), (-1, 0)), "left": ((-1, 0), (0, 1))}
DEFAULT_ORIENTATION = "down"
ORIENTATION_LABELS = {"down": "down (north up from home)", "right": "right", "up": "up", "left": "left"}
SOUTH_NOTE = "North is drawn for a map begun at home, facing south."


def nice_step(target_m: float) -> float:
    for s in BAND_STEPS_M:
        if s >= target_m:
            return s
    return BAND_STEPS_M[-1]


class CameraInset(CameraView):
    """A camera in one corner of the map (top right until the operator moves it). It shows another view's frames
    (`mirror`) and keeps the mouse: a click on it never pans the map or selects what lies under it. It never moves by
    itself: a drag moves it and, on release, it snaps to the nearest corner; the right-click menu sets its size and
    corner. While the robot's marker is under it, it is translucent. `placed` carries {"corner", "size"} when the
    operator changes either."""

    placed = pyqtSignal(object)

    def __init__(self, parent: QWidget) -> None:
        super().__init__("camera", parent)
        self.compact = True
        self.setMinimumSize(0, 0)
        self.setCursor(Qt.CursorShape.ArrowCursor)
        self._aspect = 4 / 3
        self._spot = 0              # which corner (MapCanvas.inset_spots): 0 top right
        self._size = "medium"       # a key of INSET_SIZES
        self.opacity = 1.0          # INSET_FADED while the robot's marker is under it
        self._press: QPoint | None = None      # where a press began (in the canvas), until it is released
        self._origin = QPoint()                # the inset's top left when that press began
        self.dragging = False

    @property
    def corner(self) -> str:
        return INSET_CORNERS[self._spot]

    @property
    def size_name(self) -> str:
        return self._size

    def set_place(self, corner: str | None = None, size: str | None = None, *, operator: bool = False) -> None:
        """Take a corner and/or a size (unknown names are ignored); `operator`: the choice is announced for saving."""
        if corner in INSET_CORNERS:
            self._spot = INSET_CORNERS.index(corner)
        if size in INSET_SIZES:
            self._size = size
        self.place()
        if operator:
            self.placed.emit({"corner": self.corner, "size": self._size})

    def update_fade(self) -> None:
        """Translucent while the robot's marker is inside the inset, opaque once it is clear of it by a few pixels (so
        it does not flicker at the edge). It never moves."""
        canvas = self.parentWidget()
        pose = canvas.model.pose
        if pose is None or not self.isVisible():
            under = False
        else:
            mp = pose.map_pose
            c = canvas.to_screen(mp.x_m, mp.y_m)
            g = QRectF(self.geometry())
            under = g.contains(c) or (self.opacity < 1.0 and g.adjusted(-INSET_HYSTERESIS, -INSET_HYSTERESIS,
                                                                       INSET_HYSTERESIS, INSET_HYSTERESIS).contains(c))
        opacity = INSET_FADED if under else 1.0
        if opacity == self.opacity:
            return
        self.opacity = opacity
        if under:
            effect = QGraphicsOpacityEffect(self)
            effect.setOpacity(opacity)
            self.setGraphicsEffect(effect)
        else:
            self.setGraphicsEffect(None)

    def _on_shown(self, img: QImage, cap: float) -> None:
        aspect = img.width() / max(img.height(), 1)
        if abs(aspect - self._aspect) > 0.01:
            self._aspect = aspect
            self.place()
        super()._on_shown(img, cap)

    def place(self) -> None:
        """Size the inset for its parent's size, the chosen size and the camera's aspect ratio, and put it in the
        operator's corner (top right by default). Where the robot is or looks makes no difference: it never moves by
        itself."""
        canvas = self.parentWidget()
        pw, ph = canvas.width(), canvas.height()
        k = INSET_SIZES[self._size]
        w = max(INSET_MIN_W, int(pw * INSET_W * k))
        h = int(w / self._aspect)
        if h > ph * INSET_H * k:
            h = int(ph * INSET_H * k)
            w = int(h * self._aspect)
        self.setGeometry(canvas.inset_spots(w, h)[self._spot])
        self.update_fade()

    def contextMenuEvent(self, ev) -> None:
        self.menu().exec(ev.globalPos())
        ev.accept()

    def menu(self) -> QMenu:
        """Size and corner, as checkable entries."""
        m = QMenu(self)
        for name in INSET_SIZES:
            a = m.addAction(f"Size: {name}")
            a.setCheckable(True)
            a.setChecked(name == self._size)
            a.setData(("size", name))
        m.addSeparator()
        for name in INSET_CORNERS:
            a = m.addAction("Corner: " + name.replace("_", " "))
            a.setCheckable(True)
            a.setChecked(name == self.corner)
            a.setData(("corner", name))
        m.triggered.connect(self._menu_picked)       # a bound method: no lambda over self (tests/test_console_no_self_lambdas.py)
        return m

    def _menu_picked(self, action) -> None:
        kind, name = action.data()
        self.set_place(**{kind: name}, operator=True)

    def mousePressEvent(self, ev) -> None:
        if ev.button() == Qt.MouseButton.LeftButton:
            self._press = self.mapToParent(ev.position().toPoint())
            self._origin = self.pos()
        ev.accept()

    def mouseMoveEvent(self, ev) -> None:
        if self._press is not None:
            d = self.mapToParent(ev.position().toPoint()) - self._press
            if self.dragging or abs(d.x()) + abs(d.y()) >= INSET_DRAG_PX:
                self.dragging = True
                canvas = self.parentWidget()
                self.move(max(0, min(self._origin.x() + d.x(), canvas.width() - self.width())),
                          max(0, min(self._origin.y() + d.y(), canvas.height() - self.height())))
        ev.accept()

    def mouseReleaseEvent(self, ev) -> None:
        if ev.button() == Qt.MouseButton.LeftButton and self._press is not None:
            self._press = None
            if self.dragging:
                self.dragging = False
                spots = self.parentWidget().inset_spots(self.width(), self.height())
                here = self.geometry().center()
                self._spot = min(range(len(spots)), key=lambda i: (spots[i].center() - here).manhattanLength())
                self.place()
                self.placed.emit({"corner": self.corner, "size": self._size})
        ev.accept()

    def wheelEvent(self, ev) -> None:
        ev.accept()

    def enterEvent(self, ev) -> None:
        self.parentWidget().hover_at(None)        # the map under the inset is not being pointed at
        super().enterEvent(ev)


class ObjectPeek(QWidget):
    """The picture of the object under the mouse: the keyframe it was seen in, cropped to it with its box outlined,
    and its label. It never takes the mouse, so moving on keeps hovering the map."""

    def __init__(self, parent: QWidget) -> None:
        super().__init__(parent)
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        self.object: pb.MapObject | None = None
        self.view: ObjectView | None = None
        self.image: QImage | None = None
        self.note = ""
        self.crop = QRectF()            # the part of the image shown, in its pixels
        self.box = QRectF()             # the object's box, in the same pixels
        self.hide()

    @property
    def url(self) -> str:
        return self.view.keyframe.image_url if self.view is not None else ""

    def set(self, o: pb.MapObject, view: ObjectView | None, image: QImage | None, note: str) -> None:
        self.object, self.view, self.image, self.note = o, view, image, note
        self.crop, self.box = QRectF(), QRectF()
        pic_w, pic_h = PEEK_MIN_W, 0
        if image is not None and view is not None:
            cam = view.keyframe.camera
            iw, ih = image.width(), image.height()
            self.crop = QRectF(0, 0, iw, ih)
            if view.box is not None:
                sx, sy = iw / cam.width, ih / cam.height
                u0, v0, u1, v1 = view.box
                self.box = QRectF(u0 * sx, v0 * sy, (u1 - u0) * sx, (v1 - v0) * sy)
                pad = max(self.box.width(), self.box.height(), 0.1 * iw) * PEEK_PAD
                self.crop = self.box.adjusted(-pad, -pad, pad, pad).intersected(QRectF(0, 0, iw, ih))
            k = min(PEEK_MAX_W / self.crop.width(), PEEK_MAX_H / self.crop.height())
            pic_w, pic_h = max(PEEK_MIN_W, int(self.crop.width() * k)), int(self.crop.height() * k)
        fm = self.fontMetrics()
        self.resize(pic_w + 12, pic_h + (6 if pic_h else 0) + 2 * fm.height() + 14)
        self.update()

    def place(self, at: QPointF) -> None:
        """Beside the mouse, on whichever side keeps it inside the map."""
        pw, ph = self.parentWidget().width(), self.parentWidget().height()
        x, y = at.x() + 18, at.y() + 18
        if x + self.width() > pw - 6:
            x = at.x() - 18 - self.width()
        if y + self.height() > ph - 6:
            y = at.y() - 18 - self.height()
        self.move(int(max(6, x)), int(max(6, y)))

    def paintEvent(self, _ev) -> None:
        o = self.object
        if o is None:
            return
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(QPen(theme.qc(OBJECT_COLOUR), 1.5))
        p.setBrush(theme.qc(theme.PANEL, 240))
        p.drawRoundedRect(QRectF(self.rect()).adjusted(0.75, 0.75, -0.75, -0.75), 6, 6)
        y = 6.0
        if self.image is not None and not self.crop.isEmpty():
            target_w = self.width() - 12
            k = min(target_w / self.crop.width(), PEEK_MAX_H / self.crop.height())
            w, h = self.crop.width() * k, self.crop.height() * k
            target = QRectF(6 + (target_w - w) / 2, y, w, h)
            p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            p.drawImage(target, self.image, self.crop)
            if not self.box.isEmpty():
                b = self.box.translated(-self.crop.x(), -self.crop.y())
                p.setPen(QPen(theme.qc(OBJECT_COLOUR), 2))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawRect(QRectF(target.x() + b.x() * k, target.y() + b.y() * k, b.width() * k, b.height() * k))
            y += h + 6
        fm = self.fontMetrics()
        f = p.font()
        f.setBold(True)
        p.setFont(f)
        p.setPen(theme.qc(OBJECT_COLOUR))
        p.drawText(QPointF(8, y + fm.ascent()), f"{o.label or '(no label)'}  {o.confidence * 100:.0f}%")
        f.setBold(False)
        p.setFont(f)
        p.setPen(theme.qc(theme.MUTED))
        if self.note:
            line = self.note
        else:
            kf = self.view.keyframe
            line = f"keyframe {kf.id}, station {kf.station_id}" + ("" if self.view.box else ", not framed")
        p.drawText(QRectF(8, y + fm.height() + 2, self.width() - 16, fm.height()),
                   Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                   fm.elidedText(line, Qt.TextElideMode.ElideRight, self.width() - 16))
        p.end()


class FramePanel(QWidget):
    """The picture a selected station or object was seen in, whole, with the object's box outlined: what the camera saw
    when the map got what it shows. Nothing but the picture here; the words are the tab's."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.image: QImage | None = None
        self.box = QRectF()                # the object's box in the image's pixels
        self.setMinimumHeight(FRAME_H)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def set(self, image: QImage | None, view: ObjectView | None, with_box: bool) -> None:
        self.image, self.box = image, QRectF()
        if image is not None and view is not None and view.box is not None and with_box:
            cam = view.keyframe.camera
            sx, sy = image.width() / cam.width, image.height() / cam.height
            u0, v0, u1, v1 = view.box
            self.box = QRectF(u0 * sx, v0 * sy, (u1 - u0) * sx, (v1 - v0) * sy)
        self.update()

    def picture_rect(self) -> QRectF:
        """Where the image lies in the panel (letterboxed)."""
        r = QRectF(self.rect()).adjusted(1, 1, -1, -1)
        if self.image is None:
            return r
        k = min(r.width() / self.image.width(), r.height() / self.image.height())
        w, h = self.image.width() * k, self.image.height() * k
        return QRectF(r.x() + (r.width() - w) / 2, r.y() + (r.height() - h) / 2, w, h)

    def paintEvent(self, _ev) -> None:
        p = QPainter(self)
        p.fillRect(self.rect(), theme.qc("#0b0c0f"))
        if self.image is not None:
            t = self.picture_rect()
            p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            p.drawImage(t, self.image)
            if not self.box.isEmpty():
                k = t.width() / self.image.width()
                p.setPen(QPen(theme.qc(OBJECT_COLOUR), 2))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawRect(QRectF(t.x() + self.box.x() * k, t.y() + self.box.y() * k, self.box.width() * k,
                                  self.box.height() * k))
        else:
            p.setPen(QPen(theme.qc(theme.BORDER), 1))
            p.drawRect(QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5))
        p.end()


@dataclass
class Grab:
    """A drag of map B in a join's preview."""
    before: join_place.Pose | None            # the placement before it (None: there was none), which a right click gives back
    start: join_place.Pose                    # B's pose as drawn at the press: the drag is applied to it whole, so no step adds an error
    at: QPointF                               # the press on the screen ...
    at_m: join_place.Point                    # ... and in A's frame
    pivot: join_place.Point | None            # turning: about this point (None: moving)
    from_rad: float | None = None             # turning: the mouse's direction from the pivot that counts as no turn


class MapCanvas(QWidget):
    """The picture: grid, path, objects, the robot. Pan by dragging, zoom with the wheel, click an object. In marking
    mode (`marking`) a drag draws a rectangle instead, grown to whole cells, and `rect_marked` gives it on release. In a join's
    preview with `placing` on, a drag on B moves it and Shift+drag turns it (`b_placed`)."""
    view_moved_by_user = pyqtSignal()
    object_clicked = pyqtSignal(int)          # a MapObject id, 0 for a click on nothing (or on a station)
    station_clicked = pyqtSignal(int)         # a station's id, 0 for a click that is not on one
    object_hovered = pyqtSignal(int, QPointF)   # the MapObject id under the mouse (0: none) and where the mouse is
    rect_marked = pyqtSignal(object)          # (x0, y0, x1, y1) in the map frame: a rectangle dragged in marking mode
    frontier_clicked = pyqtSignal(int)        # a frontier's number (0: a click that is not on one)
    selection_changed = pyqtSignal()          # the set of selected objects (`selection`) changed
    context_requested = pyqtSignal(object)    # a right click: where on the screen (a QPoint), for the edit menu
    b_placed = pyqtSignal()                   # the operator moved or turned B in a join's preview (every step of a drag: nothing is sent for it)

    def __init__(self, model: MapModel, body_radius_m: float, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.model = model
        self.board = FrontierBoard()               # the frontiers the mapper offered (robo/frontiers.py)
        self.frontiers_on = True
        self.home_on = True                        # the Home layer
        self.home_info: pb.MapStatus | None = None  # the newest status: home_map and the last home fix
        self.hovered_frontier = 0
        self.selected_frontier = 0
        self.objects_mode = "established"
        self._trail_key: tuple | None = None
        self._trail_cache: list[tuple[bool, QPolygonF]] = []
        self.body_radius_m = body_radius_m
        self.atlas = TileAtlas()
        self.layers = frozenset(DEFAULT_LAYERS)
        self.scale = 80.0
        self.orientation = DEFAULT_ORIENTATION
        self.centre = (0.0, 0.0)
        self.auto_fit = True
        self.follow = False
        self.cone = None
        self.wedge: Wedge | None = None        # the camera's field of view
        self.tof_fan: tof.Fan | None = None    # what the range sensor's newest frame sees
        self.selected_station = 0
        self.selected = 0                      # the object last clicked (its picture and text are shown)
        self.selection: set[int] = set()       # every selected object: Ctrl+click adds or removes, Shift+drag a rubber band
        self._band: tuple[QPointF, QPointF] | None = None
        self.hovered = 0
        self.simulated = False
        # What the empty picture says it waits for: "no mapper heard" until the mapper's status arrives, then "mapper up, no map yet"
        # (the Map tab sets it, MapTab._refresh_waiting)
        self.waiting = "no mapper heard"
        self._press: QPointF | None = None
        self._dragged = False
        self.marking = False
        self.off_limits: list[mapcontrol.Rect] = []          # what the robot keeps out of (its status)
        self.off_limits_pending: list[mapcontrol.Rect] | None = None   # a list sent and not answered yet
        self._mark_from: tuple[float, float] | None = None
        self.mark_preview: mapcontrol.Rect | None = None
        self.explore_box: mapcontrol.Rect | None = None          # the box the run on is limited to (its status)
        self.explore_box_draft: mapcontrol.Rect | None = None    # the box typed in the field, a valid one, not yet in force
        self.show_explore_box = True                             # the "Explore box" box of the Layers panel
        # A join's preview (rover-bot#164): while one is open the picture is A's grid and B's moved into A's frame, not the live map.
        self.preview: JoinPreview | None = None
        self._preview_images: dict[str, QImage] = {}   # "a"/"b" -> its picture (made again by preview_changed)
        self._preview_fit = True                       # the preview is framed to A and B as they come, until the operator moves it
        self._live_view: tuple[float, tuple[float, float], bool, bool] | None = None   # (scale, centre, auto_fit, follow) to go back to
        # Placing B by hand in the preview: on, a drag on B moves it and Shift+drag turns it (beside B a drag still pans)
        self.placing = False
        self._grab: Grab | None = None                 # the drag of B going on
        self._pivot: join_place.Point | None = None    # what B turns about, kept from one key step to the next (None: found anew)
        self.setMinimumSize(360, 300)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)    # keys keep driving the robot
        self.setMouseTracking(True)                    # hovering an object shows its picture
        self.inset = CameraInset(self)
        self.inset.hide()

    # -- where the camera inset may sit ------------------------------------------------------------------
    def inset_spots(self, w: int, h: int) -> list[QRect]:
        """The four places a w x h inset can take, in the order of INSET_CORNERS: top right, top left (beside the
        compass), bottom left (above the scale bar), bottom right (above the legend)."""
        pw, ph, m = self.width(), self.height(), INSET_MARGIN
        legend_h = int(self._legend_rect().height())
        return [QRect(pw - w - m, m, w, h), QRect(COMPASS_W + 2 * m, m, w, h), QRect(m, ph - h - 40, w, h),
                QRect(pw - w - m, ph - h - legend_h - 2 * m, w, h)]

    # -- the view ---------------------------------------------------------------------------------------
    def set_orientation(self, orientation: str) -> None:
        if orientation not in ORIENTATIONS:
            orientation = DEFAULT_ORIENTATION
        if orientation != self.orientation:
            self.orientation = orientation
            if (self.preview is None and self.auto_fit and not self.follow) or (self.preview is not None and self._preview_fit):
                self.fit()
            self.update()

    # The one pair every drawing and every pick goes through, and the screen angle of a map heading.
    def to_screen(self, x: float, y: float) -> QPointF:
        (ax, ay), (bx, by) = ORIENTATIONS[self.orientation]
        dx, dy = (x - self.centre[0]) * self.scale, (y - self.centre[1]) * self.scale
        return QPointF(self.width() / 2 + dx * ax + dy * bx, self.height() / 2 + dx * ay + dy * by)

    def to_map(self, p: QPointF) -> tuple[float, float]:
        (ax, ay), (bx, by) = ORIENTATIONS[self.orientation]
        sx, sy = (p.x() - self.width() / 2) / self.scale, (p.y() - self.height() / 2) / self.scale
        return self.centre[0] + sx * ax + sy * ay, self.centre[1] + sx * bx + sy * by      # a rotation: the transpose

    def screen_deg(self, yaw_rad: float) -> float:
        """A map heading as a QPainter.rotate() angle (degrees, clockwise on the screen, 0 = screen right)."""
        (ax, ay), (bx, by) = ORIENTATIONS[self.orientation]
        return math.degrees(math.atan2(math.cos(yaw_rad) * ay + math.sin(yaw_rad) * by,
                                       math.cos(yaw_rad) * ax + math.sin(yaw_rad) * bx))

    def fit(self) -> None:
        """Frame everything known (the grid, the stations, the robot); with a join's preview open, A and B as drawn."""
        b = self.preview.bounds_m(self.placing) if self.preview is not None else self.model.bounds_m()
        self._pivot = None
        if b is None or self.width() < 20:
            return
        w, h = max(b[2] - b[0], 0.5), max(b[3] - b[1], 0.5)
        if ORIENTATIONS[self.orientation][0][0] == 0:        # map x runs along the screen's height
            w, h = h, w
        margin = 0.92
        self.scale = min(MAX_SCALE, max(MIN_SCALE, min(self.width() * margin / w, self.height() * margin / h)))
        self.centre = ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2)
        self.update()

    def follow_pose(self) -> None:
        if self.follow and self.model.pose is not None and self.preview is None:
            self.centre = (self.model.pose.map_pose.x_m, self.model.pose.map_pose.y_m)

    def zoom_at(self, factor: float, at: QPointF) -> None:
        before = self.to_map(at)
        self.scale = min(MAX_SCALE, max(MIN_SCALE, self.scale * factor))
        if self.follow and self.preview is None:
            self.follow_pose()
        else:
            after = self.to_map(at)
            self.centre = (self.centre[0] + before[0] - after[0], self.centre[1] + before[1] - after[1])
        self.update()

    def resizeEvent(self, ev) -> None:
        super().resizeEvent(ev)
        self.inset.place()
        if (self.preview is None and self.auto_fit and not self.follow) or (self.preview is not None and self._preview_fit):
            self.fit()

    def wheelEvent(self, ev) -> None:
        dy = ev.angleDelta().y()
        if dy:
            self._user_moved()
            self.zoom_at(1.0015 ** dy, ev.position())

    def set_marking(self, on: bool) -> None:
        self.marking = on
        self._mark_from = self.mark_preview = None
        self.setCursor(Qt.CursorShape.CrossCursor if on else Qt.CursorShape.ArrowCursor)
        self.update()

    def mousePressEvent(self, ev) -> None:
        if ev.button() == Qt.MouseButton.LeftButton:
            self._press, self._dragged = ev.position(), False
            if self.preview is not None:
                self._grab_b(ev)                                  # a join's preview: a drag pans (or places B), nothing is marked or picked
                return
            if self.marking:
                self._mark_from = self.to_map(ev.position())
                self.mark_preview = None
            elif ev.modifiers() & Qt.KeyboardModifier.ShiftModifier:      # Shift+drag: a rubber band (a plain drag pans)
                self._band = (ev.position(), ev.position())
        elif ev.button() == Qt.MouseButton.RightButton and self._mark_from is not None:
            self._mark_from = self.mark_preview = None            # a right click drops the rectangle being dragged
            self._press = None
            self.update()
        elif ev.button() == Qt.MouseButton.RightButton and self._grab is not None and self.preview is not None:
            before, self._grab, self._press = self._grab.before, None, None      # ... and the drag of B: it is back where it was
            self._put_b(before)

    def mouseMoveEvent(self, ev) -> None:
        if self._press is None:
            self.hover_at(ev.position())
            if self.placing:
                self.setCursor(Qt.CursorShape.OpenHandCursor if self.over_b(ev.position()) else Qt.CursorShape.ArrowCursor)
            return
        if self._grab is not None:
            self._drag_b(self._grab, ev.position())
            return
        if self._mark_from is not None:
            x, y = self.to_map(ev.position())
            self.mark_preview = mapcontrol.snap_rect(*self._mark_from, x, y, self.model.cell_m)
            self.update()
            return
        if self._band is not None:
            self._band = (self._band[0], ev.position())
            self.update()
            return
        d = ev.position() - self._press
        if not self._dragged and math.hypot(d.x(), d.y()) < 4:
            return
        self._dragged = True
        self._user_moved(pan=True)
        was, now = self.to_map(self._press), self.to_map(ev.position())      # the map point under the mouse stays
        self.centre = (self.centre[0] + was[0] - now[0], self.centre[1] + was[1] - now[1])
        self._press = ev.position()
        self.update()

    def mouseReleaseEvent(self, ev) -> None:
        if ev.button() == Qt.MouseButton.LeftButton and self._mark_from is not None:
            x, y = self.to_map(ev.position())
            d = ev.position() - (self._press or ev.position())
            rect = mapcontrol.snap_rect(*self._mark_from, x, y, self.model.cell_m)
            self._mark_from = self.mark_preview = None
            self._press = None
            self.update()
            if math.hypot(d.x(), d.y()) >= 4:                    # a click is not a rectangle
                self.rect_marked.emit(rect)
            return
        if ev.button() == Qt.MouseButton.LeftButton and self._band is not None:
            a, b = self._band
            self._band = None
            self._press = None
            if math.hypot(b.x() - a.x(), b.y() - a.y()) >= 4:
                self.select_in_band(a, b, add=bool(ev.modifiers() & ADD_MODIFIERS))
            self.update()
            return
        if ev.button() == Qt.MouseButton.LeftButton and self._grab is not None:
            self._grab = self._press = None                      # B stays where the last move put it (a click moved nothing)
            return
        if ev.button() == Qt.MouseButton.LeftButton and self._press is not None and not self._dragged:
            self.click_at(ev.position(), toggle=bool(ev.modifiers() & ADD_MODIFIERS))
        self._press = None

    def _band_rect(self, p: QPainter) -> None:
        if self._band is None:
            return
        r = QRectF(self._band[0], self._band[1]).normalized()
        p.setPen(QPen(theme.qc(SELECTION_COLOUR), 1.0, Qt.PenStyle.DashLine))
        p.setBrush(theme.qc(SELECTION_COLOUR, 40))
        p.drawRect(r)

    def select_in_band(self, a: QPointF, b: QPointF, add: bool = False) -> None:
        """The objects drawn whose centre is inside the rectangle a-b (screen points) become the selection (or join it)."""
        r = QRectF(a, b).normalized()
        got = {o.id for o in self.model.objects.values()
               if (self.object_drawn(o) or self.object_faint(o)) and r.contains(self.to_screen(o.x_m, o.y_m))}
        self.set_selection((self.selection | got) if add else got)

    def set_selection(self, ids) -> None:
        """Make `ids` the selection. The object whose picture is shown is the newest one of it (or none)."""
        ids = {i for i in ids if i in self.model.objects}
        if ids == self.selection:
            return
        self.selection = ids
        if self.selected not in ids:
            self.selected = max(ids) if ids else 0
        self.update()
        self.selection_changed.emit()

    def contextMenuEvent(self, ev) -> None:
        if self.marking or self.preview is not None:
            return
        o = self.model.object_at(*self.to_map(QPointF(ev.pos())), 8.0 / self.scale)
        if o is not None and o.id not in self.selection:      # a right click on an object outside the selection selects it alone
            self.selected = o.id
            self.set_selection({o.id})
            self.object_clicked.emit(self.selected)
        self.context_requested.emit(ev.globalPos())

    def hover_at(self, p: QPointF | None) -> None:
        """The mouse is at p (None: off the map): says which object it is over, as `object_hovered`."""
        if self.preview is not None:
            p = None                                              # nothing of the live map is drawn under it
        fid = 0 if p is None or self.marking else self.frontier_at(p)
        if fid != self.hovered_frontier:
            self.hovered_frontier = fid
            self.update()
        o = None if p is None or self.marking or fid else self.model.object_at(*self.to_map(p), 4.0 / self.scale)
        oid = o.id if o else 0
        if oid != self.hovered:
            self.hovered = oid
            self.update()
        self.object_hovered.emit(oid, p if p is not None else QPointF())

    def leaveEvent(self, ev) -> None:
        self.hover_at(None)
        super().leaveEvent(ev)

    def click_at(self, p: QPointF, toggle: bool = False) -> None:
        """An object under the click is selected; else a station within a few pixels; else nothing. With `toggle` (Ctrl) an
        object is added to the selection, or taken out of it when it is in; a click on nothing then leaves the selection."""
        if self.preview is not None:
            return
        x, y = self.to_map(p)
        fid = self.frontier_at(p)
        o = None if fid else self.model.object_at(x, y, 8.0 / self.scale)
        s = None if o or fid else self.model.station_at(x, y, 9.0 / self.scale)
        if toggle and o is not None:
            new = self.selection ^ {o.id}
            self.selected = o.id if o.id in new else (max(new) if new else 0)
            self.selection = new
            self.selection_changed.emit()
        elif toggle:
            self.selected = self.selected if self.selection else 0
        else:
            self.selected = o.id if o else 0
            if self.selection != ({o.id} if o else set()):
                self.selection = {o.id} if o else set()
                self.selection_changed.emit()
        self.selected_station = s.id if s else 0
        self.selected_frontier = fid
        self.object_clicked.emit(self.selected)
        self.station_clicked.emit(self.selected_station)
        self.frontier_clicked.emit(fid)
        self.update()

    def _user_moved(self, pan: bool = False) -> None:
        self._preview_fit = False
        self._pivot = None               # (B turns about what is in the view now)
        if self.preview is not None:
            return                       # the preview's own view: the live map's (fit, follow) comes back as it was on Close
        self.auto_fit = False
        if pan and self.follow:
            self.follow = False
        self.view_moved_by_user.emit()

    # -- painting ---------------------------------------------------------------------------------------
    def paintEvent(self, _ev) -> None:
        self.inset.update_fade()                # the view may have panned, zoomed or followed the robot since
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), theme.qc("#0f1115"))
        self._grid(p)
        if self.preview is not None:
            self._join_preview(p)
            self._scale_bar(p)
            self._compass(p)
            p.end()
            return
        self._atlas(p)
        self._off_limits(p)
        self._explore_boxes(p)
        self._paths(p)
        self._home(p)
        self._objects(p)
        self._band_rect(p)
        self._frontiers(p)
        self._lab(p)
        self._robot(p)
        self._scale_bar(p)
        self._legend(p)
        self._compass(p)
        if self.model.pose is None and not self.model.tiles:
            p.setPen(theme.qc(theme.MUTED))
            p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, self.waiting)
        p.end()

    def _grid(self, p: QPainter) -> None:
        step = nice_step(60.0 / self.scale)
        corners = [self.to_map(QPointF(a, b)) for a in (0, self.width()) for b in (0, self.height())]
        x0, x1 = min(c[0] for c in corners), max(c[0] for c in corners)
        y0, y1 = min(c[1] for c in corners), max(c[1] for c in corners)
        p.setPen(QPen(theme.qc("#1c2029"), 1))
        for i in range(math.floor(x0 / step), math.ceil(x1 / step) + 1):
            p.drawLine(self.to_screen(i * step, y0), self.to_screen(i * step, y1))
        for j in range(math.floor(y0 / step), math.ceil(y1 / step) + 1):
            p.drawLine(self.to_screen(x0, j * step), self.to_screen(x1, j * step))
        o = self.to_screen(0, 0)                                 # the origin: where the map began
        p.setPen(QPen(theme.qc("#2b3140"), 1.5))
        p.drawLine(QPointF(o.x() - 7, o.y()), QPointF(o.x() + 7, o.y()))
        p.drawLine(QPointF(o.x(), o.y() - 7), QPointF(o.x(), o.y() + 7))

    def _atlas(self, p: QPainter) -> None:
        img = self.atlas.image
        if img is None:
            return
        ox, oy = self.atlas.origin_m()
        top_left = self.to_screen(ox, oy)
        k = self.atlas.cell_m * self.scale
        (ax, ay), (bx, by) = ORIENTATIONS[self.orientation]
        p.save()
        p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, k < 1.0)
        # image column u is map +x, image row v is map -y
        p.setTransform(QTransform(k * ax, k * ay, -k * bx, -k * by, top_left.x(), top_left.y()))
        p.drawImage(0, 0, img)
        p.restore()

    # -- a join's preview (rover-bot#164) --------------------------------------------------------------------
    def map_to_screen(self) -> QTransform:
        """The view as a QTransform from A's (the map's) frame to the screen: what to_screen does."""
        (ax, ay), (bx, by) = ORIENTATIONS[self.orientation]
        s, (cx, cy) = self.scale, self.centre
        return QTransform(s * ax, s * ay, s * bx, s * by, self.width() / 2 - s * (cx * ax + cy * bx),
                          self.height() / 2 - s * (cx * ay + cy * by))

    def set_preview(self, preview: JoinPreview | None) -> None:
        """Open a join's preview (the picture is then A and B, framed to them), or close it (None: the live map again, framed as before)."""
        if preview is not None and self.preview is None:
            self._live_view = (self.scale, self.centre, self.auto_fit, self.follow)
        self.preview = preview
        self._preview_images.clear()
        self._preview_fit = True
        self.set_placing(False)
        if preview is None and self._live_view is not None:
            self.scale, self.centre, self.auto_fit, self.follow = self._live_view
            self._live_view = None
            if self.follow:
                self.follow_pose()
            elif self.auto_fit:
                self.fit()
        self.preview_changed()

    def keep_live_follow(self, on: bool) -> None:
        """Follow was switched while a preview is open: the live view takes it when the preview closes."""
        if self._live_view is not None:
            scale, centre, auto_fit, _ = self._live_view
            self._live_view = (scale, centre, auto_fit and not on, on)

    def live_follow(self) -> bool:
        """Whether the live map's view follows the robot (while a preview is open: once it closes)."""
        return self._live_view[3] if self._live_view is not None else self.follow

    def set_live_auto_fit(self, on: bool) -> None:
        """The live view frames the whole map as it grows (a new map): now, or once the preview closes."""
        if self._live_view is not None:
            scale, centre, _, follow = self._live_view
            self._live_view = (scale, centre, on, follow)
        else:
            self.auto_fit = on

    def refit_live(self) -> None:
        """The live map grew: framed again while the view is the fit's (not while a preview is shown)."""
        if self.preview is None and self.auto_fit and not self.follow:
            self.fit()

    def preview_changed(self) -> None:
        """The preview's pictures or report changed: the cached images are made again, the picture refit until the operator moved it."""
        self._preview_images.clear()
        if self.preview is not None and self._preview_fit:
            self.fit()
        self.update()

    def _preview_image(self, key: str) -> tuple[QImage, QTransform] | None:
        """A's or B's picture and the transform from its pixels to its own map frame (B's: B's frame, not yet moved)."""
        pic = self.preview.pictures.get(key) if self.preview is not None else None
        if pic is None:
            return None
        rgba, cx, cy, c = pic
        img = self._preview_images.get(key)
        if img is None:
            h, w = rgba.shape[:2]
            self._preview_images[key] = img = QImage(rgba.data, w, h, 4 * w, QImage.Format.Format_RGBA8888).copy()
        return img, QTransform(c, 0, 0, -c, cx * c, (cy + img.height()) * c)   # pixel (u, v): (x0 + u c, y_top - v c)

    def preview_b_transform(self) -> QTransform | None:
        """B's frame into A's as drawn (JoinPreview.shown), as a QTransform (A's pose = T o B's pose); None while B is nowhere."""
        t = self.preview.shown(self.placing) if self.preview is not None else None
        if t is None:
            return None
        c, s = math.cos(t[2]), math.sin(t[2])
        return QTransform(c, s, -s, c, t[0], t[1])

    # -- placing B by hand (rover-bot#164) -------------------------------------------------------------------
    def set_placing(self, on: bool) -> None:
        """Take hold of B (or let go of it): while on, B is always drawn somewhere, the press that finds it moves it, Shift+drag turns it."""
        on = on and self.preview is not None
        if self._grab is not None:
            self._grab = self._press = None
        self._pivot = None
        if on == self.placing:
            return
        self.placing = on
        self.setCursor(Qt.CursorShape.ArrowCursor)
        if on and self._preview_fit:
            self.fit()                        # (B may not have been drawn before)
        self.update()

    def over_b(self, p: QPointF) -> bool:
        """The screen point is inside B's outline: the rectangle round what B knows, as it is drawn."""
        t = self.preview.shown(self.placing) if self.preview is not None else None
        r = self.preview.known("b") if self.preview is not None else None
        if t is None or r is None:
            return False
        x, y = join_place.a_to_b(t, *self.to_map(p))
        return r[0] <= x <= r[2] and r[1] <= y <= r[3]

    def turn_pivot(self) -> join_place.Point:
        """What B turns about, in A's frame: the middle of where the two maps overlap, when that is on the screen, else the middle of the
        view. It stays put from one turn to the next, until B or the view is moved."""
        if self._pivot is None:
            pv = self.preview
            t = pv.shown(self.placing) if pv is not None else None
            a, b = (pv.known("a"), pv.known("b")) if pv is not None else (None, None)
            got = join_place.overlap_middle(a, b, t) if a is not None and b is not None and t is not None else None
            if got is None or not QRectF(self.rect()).contains(self.to_screen(*got)):
                got = self.centre
            self._pivot = got
            return got
        return self._pivot

    def _put_b(self, t: join_place.Pose | None) -> None:
        assert self.preview is not None
        self.preview.placed = t
        self._preview_fit = False             # the view stays as it is while B moves in it
        self.update()
        self.b_placed.emit()

    def _grab_b(self, ev) -> None:
        pv = self.preview
        t = pv.shown(True) if pv is not None and self.placing else None
        turn = bool(ev.modifiers() & Qt.KeyboardModifier.ShiftModifier)
        if pv is None or t is None or not (turn or self.over_b(ev.position())):
            return                            # not on B: the drag pans
        self._grab = Grab(pv.placed, t, ev.position(), self.to_map(ev.position()), self.turn_pivot() if turn else None)
        if not turn:
            self.setCursor(Qt.CursorShape.ClosedHandCursor)

    def _drag_b(self, g: Grab, p: QPointF) -> None:
        if not self._dragged and math.hypot(p.x() - g.at.x(), p.y() - g.at.y()) < 4:
            return                            # a click is not a placement
        self._dragged = True
        x, y = self.to_map(p)
        if g.pivot is None:
            self._pivot = None
            self._put_b(join_place.moved(g.start, x - g.at_m[0], y - g.at_m[1]))
            return
        at = self.to_screen(*g.pivot)
        if g.from_rad is None:                # the turn counts from where the mouse is far enough from the pivot to have a direction
            hx, hy = g.at_m if math.hypot(g.at.x() - at.x(), g.at.y() - at.y()) >= TURN_MIN_PX else (x, y)
            if math.hypot(hx - g.pivot[0], hy - g.pivot[1]) * self.scale < TURN_MIN_PX:
                return
            g.from_rad = math.atan2(hy - g.pivot[1], hx - g.pivot[0])
        if math.hypot(p.x() - at.x(), p.y() - at.y()) < TURN_MIN_PX:
            return
        self._put_b(join_place.turned_about(g.start, g.pivot, math.atan2(y - g.pivot[1], x - g.pivot[0]) - g.from_rad))

    def nudge_b(self, right: float, down: float) -> None:
        """B moved by this many metres along the SCREEN's axes (a key step), however the map is turned on it."""
        t = self.preview.shown(True) if self.preview is not None and self.placing and self._grab is None else None
        if t is None:
            return
        (ax, ay), (bx, by) = ORIENTATIONS[self.orientation]
        self._pivot = None
        self._put_b(join_place.moved(t, right * ax + down * ay, right * bx + down * by))

    def turn_b(self, angle: float) -> None:
        """B turned by this angle (counterclockwise, as on the screen) about `turn_pivot`: a key step."""
        t = self.preview.shown(True) if self.preview is not None and self.placing and self._grab is None else None
        if t is not None:
            self._put_b(join_place.turned_about(t, self.turn_pivot(), angle))

    def _placement(self, p: QPainter) -> None:
        """B's outline while it can be taken hold of, the point it turns about, and (dashed) the other pose there is: the robot's answer beside
        the operator's placement, or the placement beside the robot's answer to it."""
        pv = self.preview
        r = pv.known("b") if pv is not None else None
        if pv is None or r is None:
            return
        b_col = theme.qc("#%02x%02x%02x" % B_RGB)
        p.setBrush(Qt.BrushStyle.NoBrush)
        shown, other = pv.shown(self.placing), pv.other(self.placing)
        if self.placing and shown is not None:
            p.setPen(QPen(b_col, 1.0))
            p.drawPolygon(QPolygonF([self.to_screen(*c) for c in join_place.corners(r, shown)]))
            at = self.to_screen(*self.turn_pivot())
            p.setPen(QPen(theme.qc(theme.TEXT), 1.5))
            p.drawEllipse(at, 5.0, 5.0)
            p.drawPoint(at)
        if other is not None:
            p.setPen(QPen(b_col, 1.5, Qt.PenStyle.DashLine))
            p.drawPolygon(QPolygonF([self.to_screen(*c) for c in join_place.corners(r, other)]))

    def _join_preview(self, p: QPainter) -> None:
        pv = self.preview
        view = self.map_to_screen()
        k = min(c for *_, c in pv.pictures.values()) * self.scale if pv.pictures else 1.0
        p.save()
        p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, k < 1.0)
        a = self._preview_image("a")
        if a is not None:
            p.setTransform(a[1] * view)
            p.drawImage(0, 0, a[0])
        b, tb = self._preview_image("b"), self.preview_b_transform()
        if b is not None and tb is not None:
            p.setTransform(b[1] * tb * view)
            p.drawImage(0, 0, b[0])
        p.restore()
        self._placement(p)
        # the origins: A's (a cross), B's as drawn (a ring with its +x), and (dashed) where the solve put it or, with a placement, the other pose
        o = self.to_screen(0.0, 0.0)
        p.setPen(QPen(theme.qc("#%02x%02x%02x" % A_RGB), 2))
        p.drawLine(QPointF(o.x() - 8, o.y()), QPointF(o.x() + 8, o.y()))
        p.drawLine(QPointF(o.x(), o.y() - 8), QPointF(o.x(), o.y() + 8))
        b_col = theme.qc("#%02x%02x%02x" % B_RGB)
        shown = pv.shown(self.placing)
        for t, dashed in ((shown, False), (pv.solved() if pv.placed is None else pv.other(self.placing), True)):
            if t is None:
                continue
            at = self.to_screen(t[0], t[1])
            p.setPen(QPen(b_col, 2, Qt.PenStyle.DashLine if dashed else Qt.PenStyle.SolidLine))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(at, 7.0, 7.0)
            tip = self.to_screen(t[0] + 0.3 * math.cos(t[2]), t[1] + 0.3 * math.sin(t[2]))
            p.drawLine(at, tip)
        # what it says: the headline at the top, the legend at the bottom right
        f = p.font()
        f.setPixelSize(12)
        f.setBold(True)
        p.setFont(f)
        kind, words = pv.outcome()
        p.setPen(theme.qc(theme.TEXT if pv.unchecked() else theme.WARN if pv.refused() or kind == join_place.IGNORED
                          else theme.MUTED if pv.computing() else theme.TEXT))
        x0 = COMPASS_W + 20
        inset = self.inset.geometry()           # (the words keep clear of the camera picture at the top right, when there is one)
        x1 = inset.x() if self.inset.isVisible() and inset.y() < 60 and inset.x() > x0 + 300 else self.width()
        width = max(x1 - x0 - 10, 50)
        flags = int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignTop | Qt.TextFlag.TextWordWrap)
        y = 14.0 + p.drawText(QRectF(x0, 10, width, 80), flags, pv.headline()).height()
        f.setBold(False)
        p.setFont(f)
        for text, colour in ((pv.note, theme.WARN), (words, theme.TEXT if kind == join_place.AGREED else theme.WARN),
                             (PLACE_HINT if self.placing else "", theme.MUTED)):
            if text:
                p.setPen(theme.qc(colour))
                y += p.drawText(QRectF(x0, y, width, 60), flags, text).height() + 4
        drawn = ("(not placed)" if shown is None else "where the robot puts it" if pv.placed is None and pv.answer() is not None
                 else "its middle on A's, to start from" if pv.placed is None
                 else "where you put it" if shown == pv.placed else "where the robot puts it with your placement")
        rows = [("#%02x%02x%02x" % A_RGB, f"A  {pv.a}  (its own frame)"),
                ("#%02x%02x%02x" % B_RGB, f"B  {pv.b}  {drawn}")]
        if pv.placed is None and pv.solved() is not None:
            rows.append(("#%02x%02x%02x" % B_RGB, "dashed ring: B's origin after the solve"))
        elif pv.other(self.placing) is not None:
            rows.append(("#%02x%02x%02x" % B_RGB, "dashed: where " + ("the robot puts it" if shown == pv.placed else "you put it")))
        f.setBold(False)
        f.setPixelSize(11)
        p.setFont(f)
        fm = QFontMetrics(f)
        w = max(fm.horizontalAdvance(t) for _, t in rows) + 30
        h = len(rows) * 16 + 10
        r = QRectF(self.width() - w - 10, self.height() - h - 10, w, h)
        p.setPen(QPen(theme.qc(theme.BORDER), 1))
        p.setBrush(theme.qc(theme.PANEL, 215))
        p.drawRoundedRect(r, 5, 5)
        for i, (colour, text) in enumerate(rows):
            yy = r.y() + 9 + i * 16
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(theme.qc(colour))
            p.drawRect(QRectF(r.x() + 9, yy, 9, 9))
            p.setPen(theme.qc(theme.TEXT))
            p.drawText(QPointF(r.x() + 24, yy + 9), text)

    def _rect_on_screen(self, r: mapcontrol.Rect) -> QRectF:
        a, b = self.to_screen(r[0], r[3]), self.to_screen(r[2], r[1])
        return QRectF(a, b).normalized()

    def _off_limits(self, p: QPainter) -> None:
        """The rectangles the robot keeps out of (solid, hatched), a list sent and not answered yet (dashed, in place of
        the robot's), and the one being dragged."""
        colour = theme.qc(OFF_LIMITS_COLOUR)
        pending = self.off_limits_pending
        shown = pending if pending is not None else self.off_limits
        for r in shown:
            q = self._rect_on_screen(r)
            p.setPen(QPen(colour, 1.5, Qt.PenStyle.DashLine if pending is not None else Qt.PenStyle.SolidLine))
            p.setBrush(theme.qc(OFF_LIMITS_COLOUR, 40))
            p.drawRect(q)
            p.setBrush(QBrush(theme.qc(OFF_LIMITS_COLOUR, 110), Qt.BrushStyle.BDiagPattern))
            p.setPen(Qt.PenStyle.NoPen)
            p.drawRect(q)
        if self.mark_preview is not None:
            p.setPen(QPen(theme.qc(theme.TEXT), 1.5, Qt.PenStyle.DashLine))
            p.setBrush(theme.qc(OFF_LIMITS_COLOUR, 70))
            p.drawRect(self._rect_on_screen(self.mark_preview))

    def _explore_boxes(self, p: QPainter) -> None:
        """The box the run is limited to and the one typed in the field for the next run: thin dashed outlines (the typed
        one fainter), on the "Explore box" layer."""
        if not self.show_explore_box:
            return
        for r, alpha in ((self.explore_box_draft, 150), (self.explore_box, 255)):
            if r is not None:
                p.setPen(QPen(theme.qc(EXPLORE_BOX_COLOUR, alpha), 1.5, Qt.PenStyle.DashLine))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawRect(self._rect_on_screen(r))

    def _trail_polys(self) -> list[tuple[bool, QPolygonF]]:
        """The path driven as screen polylines, rebuilt only when the view or the trail changed (thousands of points are not
        turned into objects at every repaint)."""
        t = self.model.trail
        key = (self.scale, self.centre, self.orientation, self.width(), self.height(), id(t), len(t),
               len(t[-1].points) if t else 0, t[0].points[0] if t and t[0].points else None)
        if self._trail_key != key:
            self._trail_key = key
            self._trail_cache = [(s.hand, QPolygonF([self.to_screen(*q) for q in s.points])) for s in t]
        return self._trail_cache

    def _paths(self, p: QPainter) -> None:
        m = self.model
        for a, b in m.match_edges():
            p.setPen(QPen(theme.qc(LAB_COLOUR, 200), 1.5, Qt.PenStyle.DashLine))
            p.drawLine(self.to_screen(*a), self.to_screen(*b))
        for hand, poly in self._trail_polys():     # the path driven: an unbroken stretch each; a jump of the pose is a gap
            if poly.size() > 1:
                if hand:                   # driven by hand (no run): dashed and paler
                    p.setPen(QPen(theme.qc(PATH_COLOUR, 170), 2.0, Qt.PenStyle.DashLine, Qt.PenCapStyle.RoundCap,
                                  Qt.PenJoinStyle.RoundJoin))
                else:
                    p.setPen(QPen(theme.qc(PATH_COLOUR, 220), 2.0, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap,
                                  Qt.PenJoinStyle.RoundJoin))
                p.drawPolyline(poly)
        f = p.font()
        f.setPixelSize(10)
        p.setFont(f)
        for s in m.placed_stations():
            c = self.to_screen(s.pose.x_m, s.pose.y_m)
            p.setPen(QPen(theme.qc("#0d0f12"), 1))
            p.setBrush(theme.qc(PATH_COLOUR))
            p.drawEllipse(c, 4, 4)
            if s.id == self.selected_station:                     # the one whose pictures are shown
                p.setPen(QPen(theme.qc(OBJECT_COLOUR), 2))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawEllipse(c, 8, 8)
            p.setPen(theme.qc(theme.MUTED))
            p.drawText(QPointF(c.x() + 6, c.y() - 5), str(s.id))

    def _label_font(self) -> QFont:
        f = QFont()
        f.setPixelSize(11)
        f.setBold(True)
        return f

    def object_drawn(self, o: pb.MapObject) -> bool:
        """Whether this object is drawn in full (a marker or box, and a name where there is room): the one under the mouse or
        selected always, every one in "all", and in "established" those the labeller stands by (`slam.established`)."""
        return self.emphasised(o.id) or self.objects_mode == "all" or (self.objects_mode == "established" and slam.established(o))

    def object_faint(self, o: pb.MapObject) -> bool:
        """Whether it is a small faint dot instead, with no name until the view is zoomed in: it can still be hovered, clicked
        and selected for an edit."""
        return self.objects_mode == "established" and not self.object_drawn(o)

    def emphasised(self, oid: int) -> bool:
        """The object is selected (one of the selection), or under the mouse."""
        return oid in self.selection or oid in (self.selected, self.hovered)

    def object_counts(self) -> tuple[int, int]:
        """(drawn in full, all): what the count line says."""
        objs = list(self.model.objects.values())
        return sum(self.object_drawn(o) for o in objs), len(objs)

    @staticmethod
    def footprint_measured(o: pb.MapObject) -> bool:
        """The labeller gives most objects a square footprint of a guessed size: only a footprint that is not square
        is taken as an estimate worth drawing as a box; the others get a marker."""
        return abs(o.size_x_m - o.size_y_m) > 0.01

    def label_budget(self) -> int:
        """Names written at once: few when zoomed out, more as the view zooms in."""
        return max(3, min(MAX_LABELS, 3 + int(self.scale / 10)))

    def object_labels(self) -> dict[int, tuple[QPointF, str]]:
        """Which objects have their name written, and where its baseline starts: the one selected or under the mouse
        always; then the established ones; then those seen in most keyframes, then the surest, then the nearest to the robot
        (or the middle of the view), each only if its text overlaps no name already placed and is on the picture, at most
        MAX_LABELS. The rest are dots (and their box) until the view is zoomed in enough to give them room, or the mouse is
        over one; a faint one has its name only from FAINT_NAMES_SCALE on."""
        fm = QFontMetrics(self._label_font())
        if self.model.pose is not None:
            ax, ay = self.model.pose.map_pose.x_m, self.model.pose.map_pose.y_m
        else:
            ax, ay = self.centre
        whole = QRectF(0, 0, self.width(), self.height())
        view = whole.adjusted(-20, -20, 20, 20)
        order = sorted(self.model.objects.values(),
                       key=lambda o: (not self.emphasised(o.id), not slam.established(o), -len(o.keyframe_ids),
                                      -o.size_x_m * o.size_y_m, -o.confidence, math.hypot(o.x_m - ax, o.y_m - ay), o.id))
        placed: list[QRectF] = [self._compass_rect(), self._legend_rect(), *self.home_rects()]   # no name under what lies over the map
        if self.inset.isVisible():
            placed.append(QRectF(self.inset.geometry()))
        out: dict[int, tuple[QPointF, str]] = {}
        for o in order:
            c = self.to_screen(o.x_m, o.y_m)
            if not view.contains(c):
                continue
            always = self.emphasised(o.id)
            if not always and len(out) >= self.label_budget():
                continue
            if not self.object_drawn(o) and not (self.object_faint(o) and self.scale >= FAINT_NAMES_SCALE):
                continue
            text = o.label or "?"
            tw = fm.horizontalAdvance(text)
            reach = max(o.size_x_m, o.size_y_m, 6.0 / self.scale) * self.scale / 2
            tx = min(max(c.x() - tw / 2, 4), max(self.width() - tw - 4, 4))
            ty = c.y() - reach - 6
            if ty < fm.height():
                ty = c.y() + reach + fm.ascent() + 2
            box = QRectF(tx - 2, ty - fm.ascent() - 1, tw + 4, fm.height() + 2)
            if not always and (not whole.contains(box) or any(box.intersects(q) for q in placed)):
                continue
            placed.append(box)
            out[o.id] = (QPointF(tx, ty), text)
        return out

    def _objects(self, p: QPainter) -> None:
        p.setFont(self._label_font())
        labels = self.object_labels()
        for o in self.model.objects.values():
            c = self.to_screen(o.x_m, o.y_m)
            sel = self.emphasised(o.id)
            picked = o.id in self.selection
            if not self.object_drawn(o):
                if self.object_faint(o):                      # not established: a small faint dot
                    p.setPen(Qt.PenStyle.NoPen)
                    p.setBrush(theme.qc(OBJECT_COLOUR, 90))
                    p.drawEllipse(c, 1.8, 1.8)
                continue
            if self.footprint_measured(o) or sel:               # a footprint worth drawing: thin outline, no fill
                w, h = max(o.size_x_m * self.scale, 6.0), max(o.size_y_m * self.scale, 6.0)
                p.save()
                p.translate(c)
                p.rotate(self.screen_deg(o.yaw_rad))
                p.setPen(QPen(theme.qc(OBJECT_COLOUR), 2.5 if sel else 1.0, Qt.PenStyle.SolidLine if o.height_m else
                              Qt.PenStyle.DotLine))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawRect(QRectF(-w / 2, -h / 2, w, h))
                p.restore()
            else:                                               # a guessed size: a marker, not a box
                p.setPen(QPen(theme.qc(OBJECT_COLOUR), 1.0))
                p.setBrush(theme.qc(OBJECT_COLOUR, 160))
                p.drawEllipse(c, 3.0, 3.0)
            if picked:                                          # in the selection: a ring that nothing else draws
                p.setPen(QPen(theme.qc(SELECTION_COLOUR), 2.5))
                p.setBrush(theme.qc(SELECTION_COLOUR, 50))
                r = max(max(o.size_x_m, o.size_y_m) * self.scale / 2, 6.0) + 5
                p.drawEllipse(c, r, r)
            elif o.operator_edited:                             # made or changed by the operator: a small diamond
                p.setPen(QPen(theme.qc(SELECTION_COLOUR), 1.5))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawPolygon(QPolygonF([QPointF(c.x(), c.y() - 7), QPointF(c.x() + 7, c.y()),
                                         QPointF(c.x(), c.y() + 7), QPointF(c.x() - 7, c.y())]))
        for oid, (at, text) in labels.items():
            p.setPen(theme.qc("#0f1115"))
            for dx, dy in ((1, 1), (-1, 1), (1, -1), (-1, -1)):
                p.drawText(QPointF(at.x() + dx, at.y() + dy), text)
            p.setPen(theme.qc(OBJECT_COLOUR))
            p.drawText(at, text)

    def _lab(self, p: QPainter) -> None:
        got = self.model.lab_in_map()
        if got is None:
            return
        x, y, yaw = got
        c = self.to_screen(x, y)
        r = max(self.body_radius_m * self.scale, 7.0)
        colour = theme.SIM if self.simulated else LAB_COLOUR
        p.save()
        p.translate(c)
        p.rotate(self.screen_deg(yaw))
        p.setPen(QPen(theme.qc(colour), 2, Qt.PenStyle.DashLine))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawEllipse(QPointF(0, 0), r, r)
        p.drawLine(QPointF(0, 0), QPointF(r * 1.4, 0))
        p.restore()

    def _robot(self, p: QPainter) -> None:
        m = self.model
        if m.pose is None:
            return
        mp = m.pose.map_pose
        c = self.to_screen(mp.x_m, mp.y_m)
        if self.wedge is not None:
            self._wedge(p, self.wedge)
        if self.cone is not None:
            self._cone(p, self.cone)
        if self.tof_fan is not None:
            self._tof(p, self.tof_fan)
        ell = m.uncertainty()
        r = max(self.body_radius_m * self.scale, 9.0)
        lost = "LOST" in m.pose.flags or m.pose.state == pb.POSE_LOST
        colour = theme.BAD if lost else theme.OK
        p.save()
        p.translate(c)
        p.rotate(self.screen_deg(mp.yaw_rad))
        p.setPen(QPen(theme.qc("#0d0f12"), 1.5))
        p.setBrush(theme.qc(colour, 170))
        p.drawEllipse(QPointF(0, 0), r, r)
        head = QPolygonF([QPointF(r * 1.45, 0), QPointF(r * 0.55, -r * 0.5), QPointF(r * 0.55, r * 0.5)])
        p.setPen(QPen(theme.qc("#0d0f12"), 1.5))
        p.setBrush(theme.qc(theme.TEXT))
        p.drawPolygon(head)
        p.restore()
        if ell is not None:
            ang = ell[2]
            major, minor = 2 * ell[0] * self.scale, 2 * ell[1] * self.scale
            p.save()
            p.translate(c)
            p.rotate(self.screen_deg(ang))
            p.setPen(QPen(theme.qc(theme.WARN), 1.5))
            p.setBrush(theme.qc(theme.WARN, 60))
            p.drawEllipse(QPointF(0, 0), max(major, 3.0), max(minor, 3.0))
            p.restore()

    def _wedge(self, p: QPainter, w: Wedge) -> None:
        """The camera's field of view: a wedge from the lens along heading + pan, out to the range the camera certifies
        floor, drawn through the orientation like every other heading."""
        o = self.to_screen(w.x, w.y)
        reach = w.reach_m * self.scale
        deg = -self.screen_deg(w.yaw)                  # arcTo counts degrees anticlockwise on the screen
        half = math.degrees(w.half_angle)
        rect = QRectF(o.x() - reach, o.y() - reach, 2 * reach, 2 * reach)
        path = QPainterPath(o)
        path.arcTo(rect, deg - half, 2 * half)
        path.closeSubpath()
        fade = QRadialGradient(o, reach)
        fade.setColorAt(0.0, theme.qc(WEDGE_COLOUR, 120))
        fade.setColorAt(1.0, theme.qc(WEDGE_COLOUR, 28))
        p.setBrush(fade)
        p.setPen(QPen(theme.qc(WEDGE_COLOUR, 210), 1.5))
        p.drawPath(path)

    def _tof(self, p: QPainter, fan: tof.Fan) -> None:
        """The range sensor's newest frame: the field's two edges, and a ray a column from the sensor to what it sees
        there. A return that stands above the floor ends its ray in a dot of its range's colour; one below the floor's
        level in a ring; a column that sees only floor is a faint line as far as the floor was seen."""
        o = self.to_screen(fan.x, fan.y)
        reach = max([r.dist_m for r in fan.rays] + [0.5])
        p.save()
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(QPen(theme.qc(tof.INVALID_COLOUR, 130), 1, Qt.PenStyle.DotLine))
        for side in (-1, 1):
            a = fan.yaw + side * fan.half_angle
            p.drawLine(o, self.to_screen(fan.x + math.cos(a) * reach, fan.y + math.sin(a) * reach))
        for r in fan.rays:
            if r.kind == tof.NOTHING:
                continue
            end = self.to_screen(r.x, r.y)
            if r.kind == tof.FLOOR:
                p.setPen(QPen(theme.qc(theme.OK, 90), 1))
                p.drawLine(o, end)
                continue
            colour = TOF_DROP_COLOUR if r.kind == tof.DROP else tof.range_colour(r.dist_m * 1000)
            p.setPen(QPen(theme.qc(colour, 150), 1.2))
            p.drawLine(o, end)
            p.setPen(QPen(theme.qc(colour), 1.5))
            p.setBrush(Qt.BrushStyle.NoBrush if r.kind == tof.DROP else theme.qc(colour))
            p.drawEllipse(end, 3.5, 3.5)
        p.restore()

    def _cone(self, p: QPainter, cone) -> None:
        o = self.to_screen(cone.x, cone.y)
        reach = cone.reach_m * self.scale
        deg = -self.screen_deg(cone.yaw)               # arcTo counts degrees anticlockwise on the screen
        half = math.degrees(cone.half_angle)
        rect = QRectF(o.x() - reach, o.y() - reach, 2 * reach, 2 * reach)
        path = QPainterPath(o)
        path.arcTo(rect, deg - half, 2 * half)
        path.closeSubpath()
        fade = QRadialGradient(o, reach)               # strongest at the sensor, gone at its reach
        fade.setColorAt(0.0, theme.qc(theme.COMMANDED, 110))
        fade.setColorAt(1.0, theme.qc(theme.COMMANDED, 0))
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(fade)
        p.drawPath(path)
        if cone.hit_m is not None and cone.hit_m < cone.reach_m:
            hit = cone.hit_m * self.scale
            arc = QPainterPath()
            arc.arcMoveTo(QRectF(o.x() - hit, o.y() - hit, 2 * hit, 2 * hit), deg - half)
            arc.arcTo(QRectF(o.x() - hit, o.y() - hit, 2 * hit, 2 * hit), deg - half, 2 * half)
            p.setPen(QPen(theme.qc(theme.COMMANDED), 3))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawPath(arc)

    # -- the home marker (robo-control#124) ---------------------------------------------------------------
    def home_shown(self) -> bool:
        """The marker is drawn: the layer is on and the mapper says this map's origin is the home marker."""
        return self.home_on and self.home_info is not None and self.home_info.home_map

    def _home_geometry(self) -> tuple[QPointF, float, QPolygonF]:
        """The centre on the screen, its circumradius in pixels and the triangle (screen offsets from the centre): the tape's
        outer edge is HOME_SIDE_M on a side, its centre at the map's origin, its point toward +x (turned with the view);
        never smaller than a few pixels, so a small map still shows where home is."""
        c = self.to_screen(0.0, 0.0)
        r = max(HOME_SIDE_M / math.sqrt(3.0) * self.scale, HOME_MIN_R_PX)
        k = r * math.sqrt(3.0) / 2
        a = math.radians(self.screen_deg(0.0))
        pts = []
        for vx, vy in ((r, 0.0), (-r / 2, k), (-r / 2, -k)):          # the map's +x is the point
            pts.append(QPointF(vx * math.cos(a) - vy * math.sin(a), vx * math.sin(a) + vy * math.cos(a)))
        return c, r, QPolygonF(pts)

    def stage_shown(self) -> bool:
        """The staging spot of a Go home run is drawn: the layer is on and the mapper says where the run is heading first."""
        h = self.home_info
        return self.home_on and h is not None and h.home_stage_valid

    def _stage_centre(self) -> QPointF:
        return self.to_screen(self.home_info.home_stage_x_m, self.home_info.home_stage_y_m)

    def home_rects(self) -> list[QRectF]:
        """What the marker covers on the screen (the triangle and its name; the staging spot), for names to keep clear of."""
        out: list[QRectF] = []
        fm = QFontMetrics(self._label_font())
        if self.stage_shown():
            s = self._stage_centre()
            out.append(QRectF(s.x() - STAGE_R_PX - 3, s.y() - STAGE_R_PX - 3, 2 * STAGE_R_PX + fm.horizontalAdvance("stage") + 12,
                              2 * STAGE_R_PX + 6))
        if not self.home_shown():
            return out
        c, r, _ = self._home_geometry()
        return out + [QRectF(c.x() - r - 3, c.y() - r - 3, 2 * r + 6, 2 * r + 6),
                      QRectF(c.x() + r + 2, c.y() - fm.ascent() / 2 - 2, fm.horizontalAdvance("home") + 6, fm.height() + 2)]

    def home_tip(self, p: QPointF) -> str:
        if self.stage_shown():
            s = self._stage_centre()
            if math.hypot(p.x() - s.x(), p.y() - s.y()) <= STAGE_R_PX + 4:
                h = self.home_info
                d = math.hypot(h.home_stage_x_m, h.home_stage_y_m)
                return (f"Go home: the staging spot, {d:.2f} m from the home marker (map {h.home_stage_x_m:.2f}, "
                        f"{h.home_stage_y_m:.2f} m). The robot drives here first and looks for the marker from it "
                        f"(phase: {h.home_phase or 'not said'}).")
        if not self.home_shown():
            return ""
        c, r, _ = self._home_geometry()
        if math.hypot(p.x() - c.x(), p.y() - c.y()) > r + 6:
            return ""
        h = self.home_info
        text = ("Home: the yellow tape triangle (30 cm, the point toward +x). This map's origin: (0, 0), heading 0.\n")
        if h.home_fixes > 0:
            text += (f"Last home fix: {h.home_fix_age_s:.0f} s ago, moved the pose {h.home_fix_shift_m * 100:.0f} cm "
                     f"({h.home_fixes} applied on this map).")
        else:
            text += "No home fix applied on this map (or this mapper does not say)."
        return text

    def _stage(self, p: QPainter) -> None:
        """Where a Go home run is heading first: a ring with a cross in the home marker's yellow, a dashed line to the marker's
        centre (the way the run goes on from here), and its name."""
        if not self.stage_shown():
            return
        s = self._stage_centre()
        if self.home_info.home_map:
            p.setPen(QPen(theme.qc(HOME_MARKER_COLOUR, 150), 1.5, Qt.PenStyle.DashLine))
            p.drawLine(s, self.to_screen(0.0, 0.0))
        p.setPen(QPen(theme.qc(HOME_MARKER_COLOUR), 2.0))
        p.setBrush(theme.qc(HOME_MARKER_COLOUR, 45))
        p.drawEllipse(s, STAGE_R_PX, STAGE_R_PX)
        p.drawLine(QPointF(s.x() - STAGE_R_PX - 3, s.y()), QPointF(s.x() + STAGE_R_PX + 3, s.y()))
        p.drawLine(QPointF(s.x(), s.y() - STAGE_R_PX - 3), QPointF(s.x(), s.y() + STAGE_R_PX + 3))
        f = self._label_font()
        p.setFont(f)
        at = QPointF(s.x() + STAGE_R_PX + 5, s.y() + QFontMetrics(f).ascent() / 2 - 1)
        p.setPen(theme.qc("#0f1115"))
        for dx, dy in ((1, 1), (-1, 1), (1, -1), (-1, -1)):
            p.drawText(QPointF(at.x() + dx, at.y() + dy), "stage")
        p.setPen(theme.qc(HOME_MARKER_COLOUR))
        p.drawText(at, "stage")

    def _home(self, p: QPainter) -> None:
        self._stage(p)
        if not self.home_shown():
            return
        c, r, tri = self._home_geometry()
        p.save()
        p.translate(c)
        p.setPen(QPen(theme.qc(HOME_MARKER_COLOUR), max(2.0, 0.02 * self.scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap,
                      Qt.PenJoinStyle.MiterJoin))
        p.setBrush(theme.qc(HOME_MARKER_COLOUR, 45))
        p.drawPolygon(tri)
        p.restore()
        f = self._label_font()
        p.setFont(f)
        at = QPointF(c.x() + r + 4, c.y() + QFontMetrics(f).ascent() / 2 - 1)
        p.setPen(theme.qc("#0f1115"))
        for dx, dy in ((1, 1), (-1, 1), (1, -1), (-1, -1)):
            p.drawText(QPointF(at.x() + dx, at.y() + dy), "home")
        p.setPen(theme.qc(HOME_MARKER_COLOUR))
        p.drawText(at, "home")

    # -- the frontiers the mapper offered (robo-control#124) ---------------------------------------------
    def _frontier_items(self) -> list[tuple[Frontier, bool]]:
        """(frontier, offered now) for each one drawn: the newest offer's by number, then those of earlier decisions."""
        if not self.frontiers_on:
            return []
        return [(f, True) for f in self.board.current()] + [(f, False) for f in self.board.earlier()]

    def frontier_at(self, p: QPointF) -> int:
        """The number of the frontier whose marker is within a few pixels of p (the nearest; one offered now before an
        earlier one); 0 for none."""
        best, bd = 0, FRONTIER_HIT_PX
        for f, now in self._frontier_items():
            c = self.to_screen(f.cand.x_m, f.cand.y_m)
            d = math.hypot(c.x() - p.x(), c.y() - p.y()) + (0.0 if now else 2.0)
            if d <= bd:
                best, bd = f.id, d
        return best

    def frontier_tip(self, p: QPointF) -> str:
        fid = self.frontier_at(p)
        return self.board.describe(fid) if fid else ""

    def _frontier_fade(self, now: bool) -> float:
        """How much of its colour a frontier is drawn with: full when offered now in a run that goes on; fainter when it
        was offered earlier, and again when the run has ended."""
        k = 1.0 if now else 0.42
        return k * (0.5 if self.board.run_over else 1.0)

    def _frontier_font(self, now: bool) -> QFont:
        f = self._label_font()
        f.setBold(now)
        return f

    def frontier_labels(self) -> dict[int, tuple[QPointF, str]]:
        """Where each frontier's number is written (the baseline's start). The one taken, then the others offered now,
        then those of earlier decisions; each at the first of five places around its marker where its text overlaps no
        object name, frontier number, marker, the robot, the compass, the legend or the camera inset. A number offered now
        always gets a place (the first one, over an object name if need be); an earlier one is left out (still hoverable)
        when there is none."""
        items = self._frontier_items()
        if not items:
            return {}
        fm = QFontMetrics(self._label_font())
        whole = QRectF(0, 0, self.width(), self.height())
        view = whole.adjusted(-20, -20, 20, 20)
        fixed = [self._compass_rect(), self._legend_rect(), *self.home_rects()]
        if self.inset.isVisible():
            fixed.append(QRectF(self.inset.geometry()))
        if self.model.pose is not None:
            mp = self.model.pose.map_pose
            c = self.to_screen(mp.x_m, mp.y_m)
            r = max(self.body_radius_m * self.scale, 9.0) * 1.5
            fixed.append(QRectF(c.x() - r, c.y() - r, 2 * r, 2 * r))
        objs = []
        for at, text in self.object_labels().values():
            objs.append(QRectF(at.x() - 2, at.y() - fm.ascent() - 1, fm.horizontalAdvance(text) + 4, fm.height() + 2))
        taken = self.board.chosen_id()
        order = sorted(items, key=lambda it: (it[0].id != taken, not it[1]))
        pos = {f.id: self.to_screen(f.cand.x_m, f.cand.y_m) for f, _ in order}
        marks = {i: QRectF(c.x() - 9, c.y() - 9, 18, 18) for i, c in pos.items() if view.contains(c)}
        placed: list[QRectF] = []
        out: dict[int, tuple[QPointF, str]] = {}
        for f, now in order:
            if f.id not in marks:
                continue
            c = pos[f.id]
            text = f"#{f.id}"
            tw, th = fm.horizontalAdvance(text), fm.height()
            spots = [(c.x() + 9, c.y() - 5), (c.x() + 9, c.y() + th - 2), (c.x() - 9 - tw, c.y() - 5),
                     (c.x() - tw / 2, c.y() - 12), (c.x() - tw / 2, c.y() + 10 + fm.ascent())]
            others = [m for i, m in marks.items() if i != f.id]
            found = None
            for level in (2, 1):             # 2: clear of the object names too; 1: over them
                for tx, ty in spots:
                    box = QRectF(tx - 2, ty - fm.ascent() - 1, tw + 4, th + 2)
                    if not whole.contains(box):
                        continue
                    if any(box.intersects(q) for q in fixed + placed + others + (objs if level == 2 else [])):
                        continue
                    found = (tx, ty, box)
                    break
                if found:
                    break
            if found is None and now:
                tx, ty = spots[0]
                found = (tx, ty, QRectF(tx - 2, ty - fm.ascent() - 1, tw + 4, th + 2))
            if found is None:
                continue
            placed.append(found[2])
            out[f.id] = (QPointF(found[0], found[1]), text)
        return out

    def _frontiers(self, p: QPainter) -> None:
        """Each frontier as a diamond at its middle with its number; see the legend for what the look says."""
        items = self._frontier_items()
        if not items:
            return
        board = self.board
        taken, own = board.chosen_id(), board.own_id()
        labels = self.frontier_labels()
        ids_now = {f.id for f, now in items if now}
        if taken in ids_now and not board.run_over and self.model.pose is not None:
            f = board.get(taken)
            mp = self.model.pose.map_pose
            p.setPen(QPen(theme.qc(FRONTIER_COLOUR, 200), 2.0, Qt.PenStyle.DashLine))
            p.drawLine(self.to_screen(mp.x_m, mp.y_m), self.to_screen(f.cand.x_m, f.cand.y_m))
        for f, now in reversed(items):              # earlier ones under, the ones offered now over, by number
            cd = f.cand
            c = self.to_screen(cd.x_m, cd.y_m)
            k = self._frontier_fade(now)
            half = FRONTIER_HALF if now else 5.0
            colour = FRONTIER_COLOUR if cd.reachable else theme.MUTED
            edge = theme.BAD if cd.stops > 0 else colour
            hot = f.id in (self.hovered_frontier, self.selected_frontier)
            reach = cd.size_m * self.scale / 2             # the edge's length, as a ring: its direction is not in the message
            if now and reach >= half + 5:
                p.setPen(QPen(theme.qc(colour, int(110 * k)), 1.2, Qt.PenStyle.DotLine))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawEllipse(c, reach, reach)
            if now and f.id == taken:
                p.setPen(QPen(theme.qc(theme.TEXT, int(255 * k)), 2.2))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawEllipse(c, half + 5, half + 5)
            elif now and own and f.id == own and taken:
                p.setPen(QPen(theme.qc(theme.WARN, int(255 * k)), 2.0, Qt.PenStyle.DashLine))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawEllipse(c, half + 5, half + 5)
            if hot:
                p.setPen(QPen(theme.qc(theme.TEXT, 200), 1.5, Qt.PenStyle.DotLine))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawEllipse(c, half + 9, half + 9)
            dia = QPolygonF([QPointF(c.x(), c.y() - half), QPointF(c.x() + half, c.y()), QPointF(c.x(), c.y() + half),
                             QPointF(c.x() - half, c.y())])
            solid = cd.reachable and cd.tries == 0
            p.setPen(QPen(theme.qc(edge, int(255 * k)), 2.0 if cd.stops else 1.6,
                          Qt.PenStyle.SolidLine if cd.reachable else Qt.PenStyle.DotLine))
            p.setBrush(theme.qc(colour, int(235 * k)) if solid else theme.qc("#0f1115", int(200 * k)))
            p.drawPolygon(dia)
            if cd.tries > 0 and cd.reachable:                   # tried: hollow with a dot
                p.setPen(Qt.PenStyle.NoPen)
                p.setBrush(theme.qc(edge, int(255 * k)))
                p.drawEllipse(c, 1.8, 1.8)
        for f, now in reversed(items):
            if f.id not in labels:
                continue
            at, text = labels[f.id]
            k = self._frontier_fade(now)
            p.setFont(self._frontier_font(now))
            colour = theme.TEXT if f.id == taken and now else (FRONTIER_COLOUR if f.cand.reachable else theme.MUTED)
            p.setPen(theme.qc("#0f1115", int(255 * min(1.0, k + 0.3))))
            for dx, dy in ((1, 1), (-1, 1), (1, -1), (-1, -1)):
                p.drawText(QPointF(at.x() + dx, at.y() + dy), text)
            p.setPen(theme.qc(colour, int(255 * k)))
            p.drawText(at, text)

    def frontier_legend_rows(self) -> list[tuple[str, str]]:
        """What the frontier markers' looks say, only for the looks on the picture now."""
        items = self._frontier_items()
        if not items:
            return []
        board = self.board
        cur = [f.cand for f, now in items if now]
        rows = [(FRONTIER_COLOUR, "frontier #n (hollow: tried)")] if cur else []
        if cur and board.chosen_id() and not board.run_over:
            rows.append((theme.TEXT, "frontier taken, line to it"))
        if cur and board.own_id() and board.chosen_id() not in (0, board.own_id()):
            rows.append((theme.WARN, "robot's own pick, not taken"))
        if any(f.cand.stops for f, _ in items):
            rows.append((theme.BAD, "a leg stopped short of it"))
        if any(not f.cand.reachable for f, _ in items):
            rows.append((theme.MUTED, "no way found to it"))
        if any(not now for _, now in items):
            rows.append((FRONTIER_FAINT, "offered earlier, not now"))
        return rows

    def legend_rows(self) -> list[tuple[str, str]]:
        """(colour, words) of what the legend lists: only what the picture can show now (no range sensor, no sonar row)."""
        rows = [(theme.OK, "robot"), (theme.WARN, "position, 2 sigma")]
        if self.wedge is not None:
            rows.append((WEDGE_COLOUR, f"camera view, {self.wedge.fov_deg:.0f} deg, {self.wedge.reach_m:g} m"))
        if self.cone is not None:
            rows.append((theme.COMMANDED, "sonar cone"))
        if self.tof_fan is not None:
            near = self.tof_fan.nearest_standing_m()
            rows.append((tof.range_colour(1000 * near if near is not None else 1e9),
                         "range sensor" + (f", nearest {near:.2f} m" if near is not None else ", nothing standing")))
            if any(r.kind == tof.DROP for r in self.tof_fan.rays):
                rows.append((TOF_DROP_COLOUR, "range sensor: below the floor"))
        rows += [(PATH_COLOUR, "path driven"), (PATH_COLOUR, "station")]
        if any(s.hand for s in self.model.trail):
            rows.append((PATH_COLOUR, "path driven by hand (dashed)"))
        rows += [(OBJECT_COLOUR, "labelled object"),
                 (theme.BAD, "found by getting stuck"), (OFF_LIMITS_COLOUR, "off limits")]
        if self.show_explore_box and (self.explore_box is not None or self.explore_box_draft is not None):
            rows.append((EXPLORE_BOX_COLOUR, "explore box"))
        if self.home_shown():
            rows.append((HOME_MARKER_COLOUR, "home marker (tape triangle)"))
        if self.stage_shown():
            rows.append((HOME_MARKER_COLOUR, "go home: staging spot"))
        return rows + self.frontier_legend_rows()

    def _legend_rect(self) -> QRectF:
        f = QFont()
        f.setPixelSize(11)
        fm = QFontMetrics(f)
        rows = self.legend_rows()
        w = max(fm.horizontalAdvance(t) for _, t in rows) + 30
        h = len(rows) * 16 + 10
        return QRectF(self.width() - w - 10, self.height() - h - 10, w, h)

    def _legend(self, p: QPainter) -> None:
        rows = self.legend_rows()
        f = p.font()
        f.setPixelSize(11)
        f.setBold(False)
        p.setFont(f)
        r = self._legend_rect()
        x, y, w, h = r.x(), r.y(), r.width(), r.height()
        p.setPen(QPen(theme.qc(theme.BORDER), 1))
        p.setBrush(theme.qc(theme.PANEL, 215))
        p.drawRoundedRect(QRectF(x, y, w, h), 5, 5)
        for i, (colour, text) in enumerate(rows):
            yy = y + 9 + i * 16
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(theme.qc(colour))
            p.drawRect(QRectF(x + 9, yy, 9, 9))
            p.setPen(theme.qc(theme.TEXT))
            p.drawText(QPointF(x + 24, yy + 9), text)

    def _compass_rect(self) -> QRectF:
        return QRectF(10, 10, COMPASS_W, COMPASS_W)

    def event(self, ev) -> bool:
        if ev.type() == QEvent.Type.ToolTip:
            at = QPointF(ev.pos())
            tip = SOUTH_NOTE if self._compass_rect().contains(at) else (self.frontier_tip(at) or self.home_tip(at))
            QToolTip.showText(ev.globalPos(), tip, self)
            return True
        return super().event(ev)

    def _compass(self, p: QPainter) -> None:
        """An arrow to north, with an N: north is map -x for a map begun at home facing south (SOUTH_NOTE)."""
        (ax, ay), _ = ORIENTATIONS[self.orientation]
        r = self._compass_rect()
        c = r.center()
        p.setPen(QPen(theme.qc(theme.BORDER), 1))
        p.setBrush(theme.qc(theme.PANEL, 215))
        p.drawRoundedRect(r, 5, 5)
        n = QPointF(-ax, -ay)                                     # screen direction of north
        tail, tip = c - n * 7, c + n * 7
        p.setPen(QPen(theme.qc(theme.TEXT), 2))
        p.drawLine(tail, tip)
        side = QPointF(-n.y(), n.x())
        p.setBrush(theme.qc(theme.TEXT))
        p.drawPolygon(QPolygonF([tip + n * 3, tip - n * 4 + side * 4, tip - n * 4 - side * 4]))
        f = p.font()
        f.setPixelSize(12)
        f.setBold(True)
        p.setFont(f)
        at = c + n * 17                                           # the N, beyond the tip
        p.setPen(theme.qc(theme.WARN))
        p.drawText(QRectF(at.x() - 6, at.y() - 6, 12, 12), Qt.AlignmentFlag.AlignCenter, "N")

    def _scale_bar(self, p: QPainter) -> None:
        step = nice_step(80.0 / self.scale)
        px = step * self.scale
        x, y = 14.0, self.height() - 16.0
        p.setPen(QPen(theme.qc(theme.TEXT), 2))
        p.drawLine(QPointF(x, y), QPointF(x + px, y))
        p.drawLine(QPointF(x, y - 4), QPointF(x, y + 4))
        p.drawLine(QPointF(x + px, y - 4), QPointF(x + px, y + 4))
        f = p.font()
        f.setPixelSize(11)
        f.setBold(False)
        p.setFont(f)
        label = f"{step:g} m"
        p.setPen(theme.qc("#0f1115"))
        p.drawText(QPointF(x + 1, y - 7), label)
        p.setPen(theme.qc(theme.TEXT))
        p.drawText(QPointF(x, y - 8), label)


class MapTab(QWidget):
    """The Map tab: a header with the pose's state and flags, the picture, and a side panel (view, layers, lab pose,
    what a click selected)."""
    first_data = pyqtSignal()           # the robot published a pose or a map: the window shows the tab
    full_requested = pyqtSignal()       # the tiles show a gap: ask the robot for the whole map
    trail_requested = pyqtSignal()      # no path history held for this map: ask the robot for its MapTrail
    command_requested = pyqtSignal(object)   # a MapCommand for the robot's mapper (the window sends it on the bus)
    instruction_requested = pyqtSignal(object)  # a DirectorInstruction for the explore director (the window sends it)
    question_requested = pyqtSignal(object)     # a DirectorQuestion for the director (the window asks it on the bus)
    orientation_changed = pyqtSignal(str)      # where map +x points on the screen: the window keeps it in the settings
    camera_inset_changed = pyqtSignal(object)  # {"shown": bool, "camera": name}: the window keeps it in the settings
    view_wedge_changed = pyqtSignal(object)    # {"shown": bool, "range_m": float}: the same, for the field of view
    frontiers_shown_changed = pyqtSignal(bool)  # the Frontiers layer's box: the window keeps it in the settings
    home_shown_changed = pyqtSignal(bool)       # the Home layer's box: the same
    objects_mode_changed = pyqtSignal(str)      # the Objects choice, to be remembered
    edit_requested = pyqtSignal(object)         # an ObjectEdit for the labeller (the window sends it on the bus)
    saved_map_requested = pyqtSignal(str)       # a saved map's grid, by name, for a join's preview (the window asks the robot for it)

    def __init__(self, description: RobotDescription, parent: QWidget | None = None,
                 clock=time.monotonic, camera_inset: dict | None = None, orientation: str | None = None,
                 view_wedge: dict | None = None, keyframe_mirror: str | None = None,
                 frontiers_shown: bool | None = None, home_shown: bool | None = None,
                 objects_mode: str | None = None, mapper_left_out: str | None = None) -> None:
        """`keyframe_mirror`: where the lab server keeps the rover's keyframe pictures, for when the rover is off ("" for
        none); None reads $ROBO_KEYFRAME_MIRROR, the console setting `keyframe_mirror`, else http://mira:7453.
        `mapper_left_out`: why this simulator's launcher left its mapper out ("" for not left out); None reads
        $ROBO_SIM_LEFT_OUT (camera_why.left_out_from_env)."""
        super().__init__(parent)
        self.d = description
        self.mapper_left_out = (camera_why.left_out_from_env(os.environ).get("mapper", "") if mapper_left_out is None
                                else mapper_left_out)
        self._orientation = orientation if orientation in ORIENTATIONS else DEFAULT_ORIENTATION
        inset = camera_inset if isinstance(camera_inset, dict) else {}
        self._inset_camera = str(inset.get("camera", ""))
        # Shown by default for a robot that has a camera; once the operator has toggled it, what was saved wins.
        self._inset_saved = "shown" in inset
        self._inset_default_done = False
        wedge = view_wedge if isinstance(view_wedge, dict) else {}
        try:
            self._wedge_range = min(max(float(wedge.get("range_m", DEFAULT_VIEW_RANGE_M)), 0.2), 5.0)
        except (TypeError, ValueError):
            self._wedge_range = DEFAULT_VIEW_RANGE_M
        self._wedge_shown = bool(wedge.get("shown", True))
        self.cameras: dict[str, CameraView] = {}
        self.model = MapModel()
        self.clock = clock
        self.control = mapcontrol.MapControl(self.command_requested.emit, clock=clock)
        self.director = directorcontrol.DirectorControl(self.instruction_requested.emit, clock=clock)
        # What the window tells the tab about the robot, for which buttons can work: online, ControlState, whether
        # this console holds control (set_control_context).
        self._ctx: tuple[bool, pb.ControlState | None, bool] = (False, None, False)
        self._pose_rx: float | None = None
        self._objects_rx: float | None = None      # when the labeller last published this map's objects
        self._echo_t: float | None = None          # when the range sensor last gave a real echo
        self._state: pb.State | None = None
        self._announced = False
        self._last_full_request = -FULL_REQUEST_EVERY_S
        self._last_trail_request = -TRAIL_REQUEST_EVERY_S
        self._trail_requests: dict[str, int] = {}       # map id -> how many times its trail was asked for
        g = description.geometry
        self.canvas = MapCanvas(self.model, float(g.get("body_radius_m", 0.1)))
        self._inset_place = {"corner": str(inset.get("corner", "")), "size": str(inset.get("size", ""))}
        self.canvas.inset.set_place(self._inset_place["corner"], self._inset_place["size"])
        self.canvas.inset.placed.connect(self._inset_placed)
        self.canvas.view_moved_by_user.connect(self._sync_follow)
        self.board = self.canvas.board
        self.canvas.frontiers_on = frontiers_shown is not False
        self.canvas.home_on = home_shown is not False
        if objects_mode in OBJECTS_MODES:
            self.canvas.objects_mode = objects_mode
        self.canvas.frontier_clicked.connect(self._show_frontier)
        self.canvas.object_clicked.connect(self._show_object)
        self.images = KeyframeImages(self, mirror=(mirror_address(Settings.machine()) if keyframe_mirror is None
                                                   else keyframe_mirror))
        self.images.loaded.connect(self._image_loaded)
        # The operator's edits of the objects: the client holds the edit that is out, the labeller does the work (objectedits.py)
        self.edits = EditClient(self)
        self.edits.edit_ready.connect(self.edit_requested)
        self.edits.changed.connect(self._edits_changed)
        self.combine_action = QAction("Combine objects", self)
        self.combine_action.triggered.connect(self._combine_triggered)
        self.separate_action = QAction("Separate...", self)
        self.separate_action.triggered.connect(self._separate_triggered)
        self.undo_action = QAction("Undo last edit", self)
        self.undo_action.setShortcut(QKeySequence("Ctrl+Z"))
        self.undo_action.setShortcutContext(Qt.ShortcutContext.WindowShortcut)
        self.undo_action.triggered.connect(self._undo_triggered)
        self.edit_actions = [self.combine_action, self.separate_action, self.undo_action]
        self.context_menu: QMenu | None = None
        self.separate_dialog: SeparateDialog | None = None
        self.canvas.selection_changed.connect(self._selection_changed)
        self.canvas.context_requested.connect(self._context_menu)
        self.peek = ObjectPeek(self.canvas)
        self._hover_at = QPointF()
        self.canvas.object_hovered.connect(self._hovered)

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 8, 0, 0)
        root.setSpacing(8)
        head = QHBoxLayout()
        head.setSpacing(6)
        title = QLabel("MAP")
        title.setObjectName("caption")
        head.addWidget(title)
        self.state_pill = Pill("NO POSE", theme.DIM, floor=84)
        head.addWidget(self.state_pill)
        self.flag_pills: dict[str, Pill] = {}
        for flag in FLAG_ORDER:
            self.flag_pills[flag] = pill = Pill(flag, theme.DIM, size=10)
            pill.set(flag, theme.DIM, filled=False)
            head.addWidget(pill)
        self.pose_text = QLabel("")
        self.pose_text.setFont(theme.mono_font(12))
        self.pose_text.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        head.addSpacing(8)
        head.addWidget(self.pose_text, 1)
        root.addLayout(head)
        self.info_text = QLabel("")
        self.info_text.setStyleSheet(f"color:{theme.MUTED};")
        self.info_text.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        root.addWidget(self.info_text)

        body = QHBoxLayout()
        body.setSpacing(10)
        body.addWidget(self.canvas, 1)
        side = QVBoxLayout()
        side.setSpacing(6)

        mapper = QGroupBox("Mapper")
        ml = QVBoxLayout(mapper)
        ml.setSpacing(4)
        buttons = QHBoxLayout()
        self.explore_button = QPushButton("Explore")
        self.explore_button.clicked.connect(self._explore)
        self.stop_button = QPushButton("Stop")
        self.stop_button.clicked.connect(self._stop_exploring)
        # Not the top bar's HOME, which homes the servos: this one drives the robot back to the map's origin (rover-bot#149).
        self.go_home_button = QPushButton("Go home")
        self.go_home_button.clicked.connect(self._go_home)
        # Only while the map's position is unverified (a continued map): the operator's word that the robot is where the map says.
        self.confirm_pose_button = QPushButton("Confirm position")
        self.confirm_pose_button.clicked.connect(self._confirm_pose)
        self.confirm_pose_button.setVisible(False)
        # Ticked: the robot stands ON THE HOME MARKER (facing along its centre line): "Confirm position" then puts its pose on the map's
        # origin (a map that began on the marker). Shown with the button; never carried over to the next confirmation.
        self.confirm_at_home = QCheckBox("on the home marker")
        self.confirm_at_home.setToolTip("The robot stands on the yellow triangle, facing along its centre line: its pose becomes the map's origin")
        self.confirm_at_home.setVisible(False)
        buttons.addWidget(self.explore_button)
        buttons.addWidget(self.confirm_pose_button)
        buttons.addWidget(self.confirm_at_home)
        buttons.addWidget(self.go_home_button)
        buttons.addWidget(self.stop_button)
        self.mapper_status = QLabel("mapper: not heard from")
        self.mapper_status.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.mapper_status.setStyleSheet(f"color:{theme.MUTED};")
        buttons.addSpacing(6)
        buttons.addWidget(self.mapper_status, 1)
        ml.addLayout(buttons)
        limits = QHBoxLayout()
        limits.setSpacing(4)
        self.time_limit = QDoubleSpinBox()
        self.time_limit.setRange(0, mapcontrol.MAX_TIME_LIMIT_S)
        self.time_limit.setDecimals(0)
        self.time_limit.setSingleStep(30)
        self.time_limit.setSpecialValueText("default")
        self.time_limit.setSuffix(" s")
        self.speed_cap = QDoubleSpinBox()
        self.speed_cap.setRange(0, mapcontrol.MAX_SPEED_MPS)
        self.speed_cap.setDecimals(2)
        self.speed_cap.setSingleStep(0.01)
        self.speed_cap.setSpecialValueText("default")
        self.speed_cap.setSuffix(" m/s")
        self.box_edit = QLineEdit()
        self.box_edit.setPlaceholderText("optional: x0 y0 x1 y1")
        self.box_edit.setToolTip("The explore box: limit the exploring to x0 y0 x1 y1 in metres in the map's frame, "
                                 "the origin where the map began (x ahead, y left); the robot must stand inside it. "
                                 "Optional: empty, there is no box and the robot explores the whole map (the house is the limit); "
                                 "nothing is drawn for it.")
        # The area is four numbers: wide enough for them, never the whole strip (a 2560-pixel window put a field
        # 1500 pixels wide here, with four numbers in its left end).
        self.box_edit.setMinimumWidth(150)
        self.box_edit.setMaximumWidth(BOX_EDIT_MAX_W)
        for text, w in (("time", self.time_limit), ("speed", self.speed_cap)):
            limits.addWidget(QLabel(text))
            limits.addWidget(w)
        limits.addWidget(self.box_edit, 1)
        limits.addStretch(0)
        self.map_name = QLineEdit()
        self.map_name.setPlaceholderText("map name")
        self.map_name.setMaxLength(mapcontrol.NAME_MAX)
        self.save_button = QPushButton("Save")
        self.save_button.clicked.connect(self._save)
        self.load_button = QPushButton("Load")
        self.load_button.clicked.connect(self._load)
        # Ticked: the robot was set ON THE HOME MARKER (facing along its centre line) and the map is loaded with it there.
        self.load_at_home = QCheckBox("at home")
        self.load_at_home.setToolTip("Load with the robot on the home marker")
        self.new_map_button = QPushButton("New map")
        self.new_map_button.clicked.connect(self._new_map_clicked)
        self.map_name.setMinimumWidth(110)
        self.map_name.setMaximumWidth(220)
        self._saved_names = QStringListModel([])
        completer = QCompleter(self._saved_names, self.map_name)
        completer.setCaseSensitivity(Qt.CaseSensitivity.CaseInsensitive)
        self.map_name.setCompleter(completer)
        limits.addSpacing(8)
        limits.addWidget(self.map_name, 1)
        limits.addWidget(self.save_button)
        limits.addWidget(self.load_button)
        limits.addWidget(self.load_at_home)
        limits.addWidget(self.new_map_button)
        ml.addLayout(limits)
        # Who chooses the next frontier, and the operator's words for the director (robo-control#122, docs/director.md).
        drow = QHBoxLayout()
        drow.setSpacing(4)
        self.director_combo = QComboBox()
        self.director_combo.addItem("On-board", pb.DIRECTOR_ONBOARD)
        self.director_combo.addItem("External", pb.DIRECTOR_EXTERNAL)
        self.director_combo.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.director_combo.setToolTip("Who chooses the frontier the robot drives to next: its own rule, or the explore "
                                       "director (a local model on the lab server) that the robot waits a bounded time for.")
        self.instruction_edit = QLineEdit()
        self.instruction_edit.setPlaceholderText("Instruction to the director: a goal, or a hint to it")
        self.instruction_edit.setMinimumWidth(120)
        self.instruction_edit.setClearButtonEnabled(True)
        self.set_goal_button = QPushButton("Set goal")
        self.set_goal_button.clicked.connect(self._set_goal_clicked)
        self.add_hint_button = QPushButton("Add hint")
        self.add_hint_button.clicked.connect(self._add_hint_clicked)
        self.clear_goal_button = QPushButton("Clear")
        self.clear_goal_button.setToolTip("Drop the goal and the hints sent from a console (a goal from the director's file "
                                          "or argument applies again)")
        self.clear_goal_button.clicked.connect(self._clear_goal_clicked)
        drow.addWidget(QLabel("director"))
        drow.addWidget(self.director_combo)
        drow.addSpacing(8)
        drow.addWidget(self.instruction_edit, 1)
        for b in (self.set_goal_button, self.add_hint_button, self.clear_goal_button):
            drow.addWidget(b)
        ml.addLayout(drow)
        self.director_goal = ElidedLabel("", min_chars=8)        # the goal in force and where it comes from
        self.director_hints = ElidedLabel("", min_chars=8)       # the hints in force
        self.director_choice = ElidedLabel("", min_chars=8)      # the newest choice and its reason (MapStatus)
        self.instruction_note = ElidedLabel("", min_chars=8)     # a text that will be cut, or what was just sent
        for lab in (self.director_goal, self.director_hints, self.director_choice, self.instruction_note):
            lab.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            lab.setStyleSheet(f"color:{theme.MUTED};")
            ml.addWidget(lab)
        self.instruction_note.setStyleSheet(f"color:{theme.WARN};")
        self._instruction_sent = ""                              # what was sent and not yet seen in the director's state
        self._sent_marker = ""                                   # the director's last_instruction when it was sent
        # A question to the director about what the robot and the lab cameras see now (robo-control#173, docs/director.md
        # "Questions"), and the answers under it, newest first (any asker's: this console's, maprun's, another console's).
        qrow = QHBoxLayout()
        qrow.setSpacing(4)
        self.question_edit = QLineEdit()
        self.question_edit.setPlaceholderText("Question to the director about what the robot and the lab cameras see now")
        self.question_edit.setMinimumWidth(120)
        self.question_edit.setClearButtonEnabled(True)
        self.question_view = QComboBox()
        for label, views in QUESTION_VIEWS:
            self.question_view.addItem(label, views)
        self.question_view.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.question_view.setToolTip("Which pictures the director's model is shown with the question")
        self.ask_button = QPushButton("Ask")
        self.ask_button.clicked.connect(self._ask_clicked)
        qrow.addWidget(QLabel("ask"))
        qrow.addWidget(self.question_view)
        qrow.addSpacing(8)
        qrow.addWidget(self.question_edit, 1)
        qrow.addWidget(self.ask_button)
        ml.addLayout(qrow)
        self.answers_view = QPlainTextEdit()
        self.answers_view.setReadOnly(True)
        self.answers_view.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
        self.answers_view.setLineWrapMode(QPlainTextEdit.LineWrapMode.WidgetWidth)
        self.answers_view.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
        self.answers_view.setFixedHeight(QFontMetrics(self.answers_view.font()).lineSpacing() * ANSWER_LINES + 10)
        self.answers_view.setStyleSheet(f"color:{theme.MUTED};")
        self.answers_view.setToolTip(questions.NOT_A_MEASUREMENT)
        self.answers_view.hide()
        ml.addWidget(self.answers_view)
        self._asked: dict[tuple[str, int], str] = {}             # this console's questions with no answer yet
        self._answers: list[pb.DirectorAnswer] = []              # newest first, at most ANSWERS_KEPT
        self._answer_keys: set[tuple[str, int]] = set()          # each answer is shown once (the reply and its published copy)
        self._question_id = 0
        self.box_note = QLabel("")             # what is wrong with the area typed above, in words
        self.box_note.setStyleSheet(f"color:{theme.WARN};")
        self.box_note.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.box_note.hide()
        ml.addWidget(self.box_note)
        self.force_note = QLabel("")           # the limits the robot is working to, as it says them (while a run is on)
        self.force_note.setStyleSheet(f"color:{theme.MUTED};")
        self.force_note.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.force_note.hide()
        ml.addWidget(self.force_note)
        self.mapper_note = QLabel("")
        self.mapper_note.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.mapper_note.setStyleSheet(f"color:{theme.MUTED};")
        buttons.addWidget(self.mapper_note, 1)
        # The mapper's own word on each configured sensor, and a no-gyro run (MapStatus.sensors, robo-control#205). Empty, and hidden,
        # for a mapper that does not say; a problem is in the warning colour.
        self.sensor_note = QLabel("")
        self.sensor_note.setTextFormat(Qt.TextFormat.RichText)
        self.sensor_note.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.sensor_note.setStyleSheet(f"color:{theme.MUTED};")
        self.sensor_note.hide()
        buttons.addWidget(self.sensor_note, 1)
        for w in (self.time_limit, self.speed_cap, self.box_edit, self.map_name, self.instruction_edit, self.question_edit):
            w.setFocusPolicy(Qt.FocusPolicy.ClickFocus)       # keys drive the robot unless a field was clicked
        self.instruction_edit.textChanged.connect(self._instruction_text_changed)
        self.instruction_edit.returnPressed.connect(self._enter_instruction)
        self.question_edit.textChanged.connect(self._question_text_changed)
        self.question_edit.returnPressed.connect(self._ask_clicked)
        self._refresh_question()
        self._director_choice = pb.DIRECTOR_ONBOARD               # the free choice for the next Explore
        self.director_combo.currentIndexChanged.connect(self._director_picked)
        self.box_edit.textChanged.connect(self._mapper_inputs_changed)
        self.map_name.textChanged.connect(self._mapper_inputs_changed)
        self.time_limit.valueChanged.connect(self._mapper_inputs_changed)
        self.speed_cap.valueChanged.connect(self._mapper_inputs_changed)
        root.addWidget(mapper)

        view = QGroupBox("View")
        vv = QVBoxLayout(view)
        vv.setSpacing(4)
        vl = QHBoxLayout()
        self.follow_box = QCheckBox("Follow robot")
        self.follow_box.toggled.connect(self._set_follow)
        vl.addWidget(self.follow_box)
        self.fit_button = QPushButton("Fit map")
        self.fit_button.clicked.connect(self._fit)
        vl.addWidget(self.fit_button)
        vv.addLayout(vl)
        ol = QVBoxLayout()
        ol.setSpacing(2)
        olabel = QLabel("Map +x points:")
        self.orientation_combo = QComboBox()
        for key, text in ORIENTATION_LABELS.items():
            self.orientation_combo.addItem(text, key)
        tip = ("Which way the map's +x axis points on the screen. " + SOUTH_NOTE + " (A map begun there has +x south and "
               "+y east.)")
        olabel.setToolTip(tip)
        self.orientation_combo.setToolTip(tip)
        self.orientation_combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.orientation_combo.setMinimumContentsLength(8)
        self.orientation_combo.setCurrentIndex(max(0, self.orientation_combo.findData(self._orientation)))
        self.canvas.set_orientation(self._orientation)
        self.orientation_combo.currentIndexChanged.connect(self._orientation_changed)
        ol.addWidget(olabel)
        ol.addWidget(self.orientation_combo)
        vv.addLayout(ol)
        cl = QHBoxLayout()
        self.camera_box = QCheckBox("Camera")
        self.camera_box.setChecked(bool(inset.get("shown", False)))
        self.camera_box.toggled.connect(self._inset_changed)
        self.camera_combo = QComboBox()
        self.camera_combo.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.camera_combo.currentTextChanged.connect(self._inset_changed)
        cl.addWidget(self.camera_box)
        cl.addWidget(self.camera_combo, 1)
        self.overlay_box = QCheckBox("Rover's view")     # the same switch as the Current state tab's (camera_overlay.py)
        self.overlay_box.setChecked(True)
        self.overlay_box.setToolTip("draw over the inset where the robot thinks the floor ends and the line it will stop at")
        self.overlay_state = None
        self.overlay_box.toggled.connect(self._overlay_toggled)
        self.overlay_box.hide()                          # there once the robot has said what it sees
        cl.addWidget(self.overlay_box)
        vv.addLayout(cl)
        self.tof_box = QCheckBox("Range zones")          # the same switch as the Current state tab's (tof.py)
        self.tof_box.setChecked(True)
        self.tof_box.setToolTip("draw what the time-of-flight sensor sees: a ray a column on the map, from the sensor to the "
                                "nearest thing standing there, and its zones over the camera inset")
        self.tof_state = None
        self.tof_box.toggled.connect(self._tof_toggled)
        self.tof_box.hide()
        vv.addWidget(self.tof_box)
        wl = QHBoxLayout()
        self.view_box = QCheckBox("Field of view")
        self.view_box.setChecked(self._wedge_shown)
        self.view_range = QDoubleSpinBox()
        self.view_range.setRange(0.2, 5.0)
        self.view_range.setDecimals(1)
        self.view_range.setSingleStep(0.1)
        self.view_range.setSuffix(" m")
        self.view_range.setValue(self._wedge_range)
        self.view_range.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
        self.view_range.setToolTip("how far out the wedge reaches: the distance the camera certifies floor (about 1 m)")
        self.view_box.setToolTip("draw what the camera sees as a wedge from the robot along its heading and pan")
        self.view_box.toggled.connect(self._wedge_changed)
        self.view_range.valueChanged.connect(self._wedge_changed)
        wl.addWidget(self.view_box)
        wl.addWidget(self.view_range, 1)
        vv.addLayout(wl)
        side.addWidget(view)

        layers = QGroupBox("Layers")
        ll = QGridLayout(layers)
        ll.setVerticalSpacing(2)
        self.layer_boxes: dict[str, QCheckBox] = {}
        for i, name in enumerate(LAYERS):
            box = QCheckBox(LAYER_LABELS[name])
            box.setChecked(name in DEFAULT_LAYERS)
            box.toggled.connect(self._layers_changed)
            self.layer_boxes[name] = box
            ll.addWidget(box, i // 2, i % 2)
        self.layers_note = QLabel("")           # which layers the mapper does not publish, and which are empty so far
        self.layers_note.setStyleSheet(f"color:{theme.MUTED};")
        self.layers_note.hide()
        frow = (len(LAYERS) + 1) // 2
        self.frontier_box = QCheckBox("Frontiers")     # not a tile layer: the mapper's offers, drawn over the map
        self.frontier_box.setChecked(self.canvas.frontiers_on)
        self.frontier_box.setToolTip(FRONTIER_TIP_OFFLINE)
        self.frontier_box.toggled.connect(self._frontiers_toggled)
        ll.addWidget(self.frontier_box, frow, 0)
        self.home_box = QCheckBox("Home")              # the home marker, where the mapper says this map has one
        self.home_box.setChecked(self.canvas.home_on)
        self.home_box.setToolTip(HOME_TIP_NONE)
        self.home_box.toggled.connect(self._home_toggled)
        ll.addWidget(self.home_box, frow, 1)
        self.objects_combo = QComboBox()               # which objects get a marker and a name: remembered
        for mode in OBJECTS_MODES:
            self.objects_combo.addItem(f"Objects: {mode}", mode)
        self.objects_combo.setCurrentIndex(OBJECTS_MODES.index(self.canvas.objects_mode))
        self.objects_combo.setToolTip("established: objects the labeller has seen often enough get a marker and a name, the others "
                                      "are faint dots (hover one, or zoom in, for its name). all: every object gets a marker and a "
                                      "name where there is room. none: no objects.")
        self.objects_combo.currentIndexChanged.connect(self._objects_mode_changed)
        ll.addWidget(self.objects_combo, frow + 1, 0, 1, 2)
        self.explore_box_check = QCheckBox("Explore box")       # not a map layer: the box in force, or the one typed
        self.explore_box_check.setChecked(True)
        self.explore_box_check.setToolTip("draw the explore box: the one the run works inside (while it is on), or the one "
                                          "typed in the area field (dashed outline)")
        self.explore_box_check.toggled.connect(self._explore_box_toggled)
        ll.addWidget(self.explore_box_check, frow + 2, 0, 1, 2)
        ll.addWidget(self.layers_note, frow + 3, 0, 1, 2)
        side.addWidget(layers)

        off = QGroupBox("Off limits")
        ol = QVBoxLayout(off)
        ol.setSpacing(4)
        orow = QHBoxLayout()
        self.mark_button = QPushButton("Mark")
        self.mark_button.setCheckable(True)
        self.mark_button.toggled.connect(self._marking)
        self.undo_button = QPushButton("Undo")
        self.undo_button.clicked.connect(self._undo_mark)
        self.clear_marks_button = QPushButton("Clear")
        self.clear_marks_button.clicked.connect(self._clear_marks)
        for b in (self.mark_button, self.undo_button, self.clear_marks_button):
            orow.addWidget(b)
        ol.addLayout(orow)
        self.off_limits_text = QLabel("none")
        self.off_limits_text.setWordWrap(True)
        self.off_limits_text.setStyleSheet(f"color:{theme.MUTED};")
        ol.addWidget(self.off_limits_text)
        side.addWidget(off)
        self.canvas.rect_marked.connect(self._marked)
        self._undo: list[list[mapcontrol.Rect]] = []     # the robot's list before each change this console made

        # Join two saved maps (rover-bot#164): a dry run first (Preview draws B's grid over A's where the verdict puts it), then Join.
        join = QGroupBox("Join maps")
        jl = QGridLayout(join)
        jl.setSpacing(4)
        self.join_a = QComboBox()
        self.join_b = QComboBox()
        self.join_name = QLineEdit()
        self.join_name.setMaxLength(mapcontrol.NAME_MAX)
        self.join_name.setToolTip("The joined map's name (empty: the default shown); A and B stay as they are")
        for row, (text, w) in enumerate((("A", self.join_a), ("B", self.join_b), ("as", self.join_name))):
            if isinstance(w, QComboBox):
                w.setFocusPolicy(Qt.FocusPolicy.NoFocus)
                w.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
                w.setMinimumContentsLength(8)
                w.currentIndexChanged.connect(self._join_inputs_changed)
            else:
                w.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
                w.textChanged.connect(self._join_inputs_changed)
            jl.addWidget(QLabel(text), row, 0)
            jl.addWidget(w, row, 1, 1, 2)
        self.join_a.setToolTip("Map A: the joined map is in A's frame (B is moved into it)")
        self.join_b.setToolTip("Map B: moved into A's frame by the join's transform")
        self.preview_button = QPushButton("Preview")
        self.preview_button.clicked.connect(self._preview_clicked)
        self.close_preview_button = QPushButton("Close preview")
        self.close_preview_button.setToolTip("Back to the live map")
        self.close_preview_button.clicked.connect(self._close_preview)
        self.close_preview_button.setVisible(False)
        self.join_button = QPushButton("Join")
        self.join_button.clicked.connect(self._join_only_clicked)
        self.join_load_button = QPushButton("Join and load")
        self.join_load_button.clicked.connect(self._join_and_load_clicked)
        # "Continue map A from here": B is the map being built, whatever B's box says
        self.continue_button = QPushButton("Continue A from here")
        self.continue_button.clicked.connect(self._continue_clicked)
        # Placing B by hand in the preview: shown only while one is open
        self.place_button = QPushButton("Place B")
        self.place_button.setCheckable(True)
        self.place_button.toggled.connect(self._place_toggled)
        self.check_button = QPushButton("Check")
        self.check_button.clicked.connect(self._check_clicked)
        self.robot_answer_button = QPushButton("Robot's answer")
        self.robot_answer_button.clicked.connect(self._robot_answer_clicked)
        self.clear_place_button = QPushButton("No placement")
        self.clear_place_button.clicked.connect(self._clear_place_clicked)
        self.place_buttons = (self.place_button, self.check_button, self.robot_answer_button, self.clear_place_button)
        for row, pair in ((3, (self.preview_button, self.close_preview_button)), (4, (self.place_button, self.check_button)),
                          (5, (self.robot_answer_button,)), (6, (self.clear_place_button,)), (8, (self.join_button, self.join_load_button)),
                          (9, (self.continue_button,))):
            box = QHBoxLayout()                  # the whole width: two buttons beside the labels' column would not fit SIDE_W
            box.setSpacing(4)
            for w in pair:
                box.addWidget(w)
            jl.addLayout(box, row, 0, 1, 3)
        self.join_text = QLabel("")             # the verdict and its evidence (wrapped here: see layers_note)
        self.join_text.setStyleSheet(f"color:{theme.MUTED};")
        self.join_text.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.join_text.hide()
        jl.addWidget(self.join_text, 10, 0, 1, 3)
        self.place_text = QLabel("")            # the placement as numbers, and whether it was checked
        self.place_text.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.place_text.hide()
        jl.addWidget(self.place_text, 7, 0, 1, 3)
        side.addWidget(join)
        self.saved_grids = SavedGrids(clock)
        self._join_id = 0                       # this console's newest join (dry run or not)
        self._join_answer: tuple[bool, str] | None = None   # the robot's answer to it: (accepted, words)
        self._join_refusal = 0                  # ... its MapRefusal
        self._join_align: join_place.Pose | None = None     # the placement it was sent with
        self._join_held: pb.MapJoinReport | None = None     # the report the words are about when the robot's newest is of another join
        # Alt+arrows: the bare arrows drive the robot, and the window leaves any key with Alt alone
        self.place_keys: list[QAction] = []
        for key, step in PLACE_KEYS:
            action = QAction("Place B", self)
            action.setShortcut(QKeySequence(key))
            action.setShortcutContext(Qt.ShortcutContext.WindowShortcut)
            action.setData(step)
            action.setEnabled(False)            # only while B is being placed
            action.triggered.connect(self._place_key)
            self.addAction(action)
            self.place_keys.append(action)
        self.canvas.b_placed.connect(self._join_inputs_changed)

        lab = QGroupBox("Lab pose")
        lb = QVBoxLayout(lab)
        self.lab_text = QLabel("none")
        self.lab_text.setWordWrap(True)
        self.lab_text.setStyleSheet(f"color:{theme.MUTED};")
        lb.addWidget(self.lab_text)
        self.align_button = QPushButton("Draw on the map")
        self.align_button.setToolTip("The lab frame and the map frame are not related by anything on the bus. "
                                     "This takes the lab pose and the map pose as the same place, now, and draws "
                                     "the lab pose with that offset.")
        self.align_button.setEnabled(False)
        self.align_button.clicked.connect(self._align)
        lb.addWidget(self.align_button)
        side.addWidget(lab)

        self.edits_panel = EditsPanel()          # the edits of the objects, above the selected one's picture
        self.edits_panel.setMaximumWidth(SIDE_W - 36)       # inside the viewport (the panel behind it is a little wider than it)
        self.edits_panel.undo_clicked.connect(self._undo_edit_clicked)
        self.edits_panel.undo_split_clicked.connect(self._undo_split_clicked)
        side.addWidget(self.edits_panel)

        sel = QGroupBox("Selected")
        sl = QVBoxLayout(sel)
        self.selected_text = QLabel("click an object")
        self.selected_text.setWordWrap(True)
        self.selected_text.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.selected_text.setAlignment(Qt.AlignmentFlag.AlignTop | Qt.AlignmentFlag.AlignLeft)
        self.selected_text.setStyleSheet(f"color:{theme.MUTED};")
        sl.addWidget(self.selected_text)
        self.frame_panel = FramePanel()
        self.frame_panel.hide()
        sl.addWidget(self.frame_panel)
        nav = QHBoxLayout()
        nav.setSpacing(4)
        self.frame_prev = QPushButton("Prev")
        self.frame_next = QPushButton("Next")
        for b, slot in ((self.frame_prev, self._previous_frame_clicked), (self.frame_next, self._next_frame_clicked)):
            b.setFixedWidth(64)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            b.clicked.connect(slot)
        self.frame_caption = QLabel("")
        self.frame_caption.setStyleSheet(f"color:{theme.MUTED};")
        self.frame_caption.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        nav.addWidget(self.frame_prev)
        nav.addWidget(self.frame_next)
        nav.addWidget(self.frame_caption, 1)
        self.frame_nav = QWidget()
        self.frame_nav.setLayout(nav)
        nav.setContentsMargins(0, 0, 0, 0)
        self.frame_nav.hide()
        sl.addWidget(self.frame_nav)
        self.frame_note = QLabel("")           # why there is no picture, in words (wrapped here: see layers_note)
        self.frame_note.setStyleSheet(f"color:{theme.WARN};")
        self.frame_note.hide()
        sl.addWidget(self.frame_note)
        side.addWidget(sel, 1)
        self._frames: list[ObjectView | pb.Keyframe] = []      # the frames of what is selected (an object's views, a station's keyframes)
        self._frame_i = 0
        self._frame_object: pb.MapObject | None = None
        self.frame_url = ""
        self.canvas.station_clicked.connect(self._show_station)

        sidew = QWidget()
        sidew.setLayout(side)
        side.setContentsMargins(0, 0, 0, 0)
        # The panel scrolls when the window is too short for all of it, so it never makes the window's minimum taller.
        self.side_scroll = QScrollArea()
        self.side_scroll.setWidgetResizable(True)
        self.side_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.side_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.side_scroll.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.side_scroll.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }")
        self.side_scroll.setWidget(sidew)
        self.side_scroll.setFixedWidth(SIDE_W)
        body.addWidget(self.side_scroll)
        root.addLayout(body, 1)
        self._refresh_mapper()
        self._refresh_layers()
        self.set_cameras({})

    # -- messages ---------------------------------------------------------------------------------------
    def _available(self) -> None:
        if not self._announced and self.model.has_data:
            self._announced = True
            self._refresh_mapper()          # Go home needs a map: it can work from now
            self.first_data.emit()

    def show_pose(self, msg: pb.PoseEstimate) -> None:
        switched = self.model.apply_pose(msg)
        if msg.HasField("map_pose"):             # without one it is no pose: the last one goes stale
            self._pose_rx = self.clock()
        if switched:
            self._new_map()
        self.canvas.follow_pose()
        self._update_cone()
        self.canvas.inset.update_fade()          # translucent while the robot is under it; it never moves
        self._header()
        self.canvas.update()
        self._available()

    def show_tiles(self, msg: pb.MapTiles) -> None:
        dirty = self.model.apply_tiles(msg)
        if dirty is None:
            self._new_map()
            dirty = self.model.tile_keys()
        if dirty:
            self.canvas.atlas.paint(self.model, dirty, self.canvas.layers)
        self.canvas.refit_live()
        self.canvas.update()
        self._refresh_layers()
        self._header()
        if self.model.needs_full and self.clock() - self._last_full_request >= FULL_REQUEST_EVERY_S:
            self._last_full_request = self.clock()
            self.full_requested.emit()
        self._available()

    def show_stations(self, msg: pb.MapStations) -> None:
        before = self.model.map_id
        changed = self.model.apply_stations(msg)
        if self.model.map_id != before:
            self._new_map()
        if changed:
            self.canvas.refit_live()
            self.canvas.update()
            self._header()
        self._available()

    def show_trail(self, msg: pb.MapTrail) -> None:
        """The robot's own path history (a push, or the answer to a query): drawn in place of what this console drew itself up to
        the trail's last point; the poses heard after that go on from its end."""
        before = self.model.map_id
        changed = self.model.apply_trail(msg)
        if self.model.map_id != before:
            self._new_map()
        if changed:
            self.canvas.update()
        self._available()

    def _ask_for_trail(self) -> None:
        """A console that joined mid-run holds no history: it asks (a query like the tiles') once it knows the map, and again
        every TRAIL_REQUEST_EVERY_S while nothing came, at most TRAIL_REQUESTS_MAX times for a map."""
        mid = self.model.map_id
        if not mid or self.model.trail_stamp_ns or self._trail_requests.get(mid, 0) >= TRAIL_REQUESTS_MAX:
            return
        if self.clock() - self._last_trail_request >= TRAIL_REQUEST_EVERY_S:
            self._last_trail_request = self.clock()
            self._trail_requests[mid] = self._trail_requests.get(mid, 0) + 1
            self.trail_requested.emit()

    def show_keyframe(self, msg: pb.Keyframe) -> None:
        self.model.apply_keyframe(msg)
        if self.canvas.selected:
            self._show_object(self.canvas.selected)
        if self.canvas.hovered:
            self._refresh_peek()

    # -- the operator's edits of the objects (objectedits.py; the labeller does them, the result is the next MapObjects) ----
    def show_edit_ack(self, ack: pb.ObjectEditAck) -> None:
        self.edits.on_ack(ack)

    def show_edit_log(self, log: pb.ObjectEditLog) -> None:
        self.edits.set_map(self.model.map_id or log.map_id)
        self.edits.on_log(log)

    def _single_selected(self) -> pb.MapObject | None:
        sel = self.canvas.selection
        return self.model.objects.get(next(iter(sel))) if len(sel) == 1 else None

    def refresh_edit_actions(self) -> None:
        """Which of the three edits may be made now: none while one waits for its answer."""
        n = len(self.canvas.selection)
        can = self.edits.can_send()
        wait = "" if can else ("waiting for the labeller's answer to the last edit" if self.edits.waiting else "no map yet")
        one = self._single_selected()
        newest = self.edits.newest()
        self.combine_action.setText(f"Combine {n} objects" if n >= 2 else "Combine objects")
        self.combine_action.setEnabled(can and n >= 2)
        self.combine_action.setToolTip(wait or ("" if n >= 2 else "select two or more objects"))
        self.separate_action.setEnabled(can and one is not None and len(one.keyframe_ids) >= 2)
        self.separate_action.setToolTip(wait or ("" if one is not None else "select one object"))
        # (Ctrl+Z while B is being placed would undo an object edit that is not on the screen)
        self.undo_action.setEnabled(can and newest is not None and not self.canvas.placing)
        self.undo_action.setToolTip(wait or ("" if newest is not None else "no edit in force"))
        self.edits_panel.show_log(self.edits.log, can)

    def _selection_changed(self) -> None:
        self.refresh_edit_actions()
        self._header()

    def _edits_changed(self) -> None:
        self.refresh_edit_actions()
        self._header()

    def _context_menu(self, global_pos) -> None:
        n = len(self.canvas.selection)
        self.refresh_edit_actions()
        menu = QMenu(self)
        if n >= 2:
            menu.addAction(self.combine_action)
        elif n == 1:
            menu.addAction(self.separate_action)
        menu.addAction(self.undo_action)
        if self.context_menu is not None:
            self.context_menu.deleteLater()
        self.context_menu = menu
        menu.popup(global_pos)           # not exec(): this returns at once, the GUI thread is never held in the menu's own loop

    def _combine_triggered(self, _checked: bool = False) -> None:
        self.edits.combine(sorted(self.canvas.selection))

    def _separate_triggered(self, _checked: bool = False) -> None:
        o = self._single_selected()
        if o is None or not self.edits.can_send():
            return
        dlg = self.separate_dialog = SeparateDialog(o, self.model, self.images, self._ref, self)
        dlg.accepted.connect(self._separate_accepted)
        dlg.open()

    def _separate_accepted(self) -> None:
        dlg = self.separate_dialog
        if dlg is not None:
            self.edits.separate(dlg.obj.id, dlg.picked())

    def _undo_triggered(self, _checked: bool = False) -> None:
        self.edits.undo()

    def _undo_edit_clicked(self, edit_id: int) -> None:
        self.edits.undo(edit_id)

    def _undo_split_clicked(self, split_id: int) -> None:
        self.edits.undo_split(split_id)

    def show_objects(self, msg: pb.MapObjects) -> None:
        before = self.model.map_id
        if self.model.apply_objects(msg):
            if self.model.map_id != before:
                self._new_map()
            self.edits.set_map(self.model.map_id)
            if self.canvas.selection - self.model.objects.keys():          # an object that is gone leaves the selection
                self.canvas.set_selection(self.canvas.selection & self.model.objects.keys())
                if self.canvas.selected not in self.model.objects:
                    self.canvas.selected = 0
            self._objects_rx = self.clock()
            self.canvas.update()
            self.refresh_edit_actions()
            self._header()
            if self.canvas.selected:
                self._show_object(self.canvas.selected)
            if self.canvas.hovered:
                self._refresh_peek()

    def show_lab_pose(self, msg: pb.LabPose) -> None:
        self.model.apply_lab_pose(msg)
        who = "twin (true pose)" if self.canvas.simulated else "lab cameras"
        text = f"{who}: {msg.x_m:.2f}, {msg.y_m:.2f} m  {msg.yaw_deg:+.0f} deg"
        if self.model.align is None:
            text += "\nnot on the map: its frame is the lab's"
        self.lab_text.setText(text)
        self.align_button.setEnabled(self.model.pose is not None)
        if self.model.align is not None:
            self.canvas.update()

    def forget_sensors(self) -> None:
        """Another robot answers: the range sensor is to give a real echo again before its cone is drawn."""
        self._echo_t = None
        if self._update_cone():
            self.canvas.update()

    def show_state(self, st: pb.State) -> None:
        self._state = st
        if MapModel.echo_cm(st, self.d.geometry) is not None:
            self._echo_t = self.clock()
        if self._update_cone():
            self.canvas.update()

    def set_simulated(self, simulated: bool) -> None:
        self.canvas.simulated = simulated

    # -- the hovered object's picture --------------------------------------------------------------------------
    def _hovered(self, _oid: int, at: QPointF) -> None:
        self._hover_at = at
        self._refresh_peek()

    def _refresh_peek(self) -> None:
        o = self.model.objects.get(self.canvas.hovered)
        if o is None:
            self.peek.hide()
            return
        view = self.model.object_view(o)
        image, note = None, ""
        if view is None:
            note = "no picture: no keyframe of it received" if o.keyframe_ids else "no picture: seen in no keyframe"
        else:
            url = view.keyframe.image_url
            image = self.images.get(url, self._ref(view.keyframe))
            if image is None:
                note = "loading the picture" if self.images.pending(url) else f"no picture: {self.images.problem(url)}"
            else:
                note = self.images.note(url)
        if o.operator_edited:        # said in the hover too: this object is the operator's work
            note = (note + "  ·  " if note else "") + "operator-edited" + (
                f", combined from {', '.join('#%d' % i for i in o.merged_from)}" if o.merged_from else "")
        self.peek.set(o, view, image, note)
        self.peek.place(self._hover_at)
        self.peek.show()
        self.peek.raise_()

    def _ref(self, kf: pb.Keyframe) -> tuple[str, str, int]:
        """Which keyframe this is, for the lab server's copy: this robot, the map the keyframe belongs to, its id."""
        return (self.d.id, kf.map_id, kf.id)

    def _image_loaded(self, url: str) -> None:
        if self.peek.isVisible() and url == self.peek.url:
            self._refresh_peek()
        if url == self.frame_url:
            self._show_frame()
        if self.separate_dialog is not None:
            try:
                self.separate_dialog.refresh_pictures()
            except RuntimeError:             # the dialog was closed and freed
                self.separate_dialog = None

    def close_images(self) -> None:
        self.images.close()

    # -- the camera inset: one of the robot's cameras over the map's corner ------------------------------------
    def set_cameras(self, views: dict[str, CameraView]) -> None:
        """The robot's cameras, as the views that already read them: the inset shows one of these, so it opens no
        stream of its own."""
        names = sorted(views, key=lambda n: (n != "mast", n))
        self.cameras = dict(views)
        if names != [self.camera_combo.itemText(i) for i in range(self.camera_combo.count())]:
            self.camera_combo.blockSignals(True)
            self.camera_combo.clear()
            self.camera_combo.addItems(names)
            if self._inset_camera in names:
                self.camera_combo.setCurrentText(self._inset_camera)
            self.camera_combo.blockSignals(False)
        has = bool(names)
        self.camera_box.setEnabled(has)
        self.camera_combo.setEnabled(has)
        if has and not self._inset_saved and not self._inset_default_done:
            # no choice saved: a robot with a camera shows it (the operator's own toggle, saved, wins from then on)
            self._inset_default_done = True
            self.camera_box.blockSignals(True)
            self.camera_box.setChecked(True)
            self.camera_box.blockSignals(False)
        why = "" if has else "the robot announced no cameras"
        self.camera_box.setToolTip(why or "show a camera in the map's corner")
        self.camera_combo.setToolTip(why or "which camera the inset shows")
        self._apply_inset()
        if self._update_cone():
            self.canvas.update()

    def set_tof_state(self, state) -> None:
        """Share the range sensor's switch and store (tof.TofState) with the inset and the map."""
        self.tof_state = state
        self.canvas.inset.tof_state = state
        self.tof_box.blockSignals(True)
        self.tof_box.setChecked(state.enabled)
        self.tof_box.blockSignals(False)
        self.tof_box.setVisible(self._tof_box_wanted())

        def changed(on: bool) -> None:
            self.tof_box.blockSignals(True)
            self.tof_box.setChecked(on)
            self.tof_box.blockSignals(False)
            self._update_cone()
            self.canvas.inset.update()
            self.canvas.update()

        def frames() -> None:
            self.tof_box.setVisible(self._tof_box_wanted())
            if self.canvas.isVisible() and self._update_cone():
                self.canvas.update()
        state.on_change(changed)
        state.on_frames(frames)

    def _tof_toggled(self, on: bool) -> None:
        if self.tof_state is not None:
            self.tof_state.set_enabled(on)

    def set_overlay_state(self, state) -> None:
        """Share the rover's-view switch and store (camera_overlay.OverlayState) with the inset."""
        self.overlay_state = state
        self.canvas.inset.overlay_state = state
        self.overlay_box.blockSignals(True)
        self.overlay_box.setChecked(state.enabled)
        self.overlay_box.blockSignals(False)

        def changed(on: bool) -> None:
            self.overlay_box.blockSignals(True)
            self.overlay_box.setChecked(on)
            self.overlay_box.blockSignals(False)
            self.canvas.inset.update()

        def present() -> None:
            self.overlay_box.setVisible(state.present())
            self.canvas.inset.update()
        self.overlay_box.setVisible(state.present())
        state.on_change(changed)
        state.on_present(present)

    def _inset_changed(self, *_args) -> None:
        self._inset_saved = True
        if self.camera_combo.currentText():
            self._inset_camera = self.camera_combo.currentText()
        self._apply_inset()
        self._emit_inset()

    def _inset_placed(self, place: dict) -> None:
        """The operator dragged the inset to a corner or chose its size: remember it with the rest of the choice."""
        self._inset_saved = True
        self._inset_place = dict(place)
        self._emit_inset()

    def _emit_inset(self) -> None:
        saved = {"shown": self.camera_box.isChecked(), "camera": self._inset_camera or self.camera_combo.currentText()}
        if self._inset_place["corner"] or self._inset_place["size"]:
            saved.update(corner=self.canvas.inset.corner, size=self.canvas.inset.size_name)
        self.camera_inset_changed.emit(saved)

    def _apply_inset(self) -> None:
        inset = self.canvas.inset
        source = self.cameras.get(self.camera_combo.currentText()) if self.camera_box.isChecked() else None
        inset.mirror(source)
        if source is None:
            inset.hide()
        else:
            inset.place()
            inset.show()
            inset.raise_()

    # -- the mapper: explore, stop, new map, save (docs/interfaces.md section 10) ----------------------------
    # -- the frontiers the mapper offers (robo-control#124) ---------------------------------------------
    def show_candidates(self, msg: pb.ExploreCandidates) -> None:
        """The offer of a decision: its frontiers replace the last offer's; those not offered now stay, faint, by number."""
        self.board.apply_candidates(msg)
        self._frontiers_changed()

    def show_choice(self, msg: pb.ExploreChoice) -> None:
        self.board.apply_choice(msg)
        self._frontiers_changed()

    def _frontiers_changed(self) -> None:
        n, old = len(self.board.current()), len(self.board.earlier())
        tip = FRONTIER_TIP_OFFLINE
        if self.board.decision:
            tip = (f"Decision {self.board.decision}: {n} frontier(s) offered" + (f", {old} remembered from earlier" if old else "")
                   + (", for information" if self.board.informational else "") + ". Hover or click a marker for its numbers.")
        self.frontier_box.setToolTip(tip)
        self.canvas.update()

    def _frontiers_toggled(self, on: bool) -> None:
        self.canvas.frontiers_on = on
        self.canvas.hovered_frontier = self.canvas.selected_frontier = 0
        self.frontiers_shown_changed.emit(on)
        self.canvas.update()

    def _objects_mode_changed(self, _i: int) -> None:
        self.canvas.objects_mode = self.objects_combo.currentData()
        self.objects_mode_changed.emit(self.canvas.objects_mode)
        self.canvas.update()
        self._header()

    def _home_toggled(self, on: bool) -> None:
        self.canvas.home_on = on
        self.home_shown_changed.emit(on)
        self.canvas.update()

    def _refresh_home(self, msg: pb.MapStatus) -> None:
        self.canvas.home_info = msg
        self.home_box.setToolTip(HOME_TIP_MAP if msg.home_map else HOME_TIP_NONE)
        self.canvas.update()

    def _show_frontier(self, fid: int) -> None:
        if not fid:
            return
        self.selected_text.setText(self._wrapped(self.board.describe(fid)))
        self.selected_text.setStyleSheet(f"color:{theme.TEXT};")
        self._set_frames([], None)

    def show_status(self, msg: pb.MapStatus) -> None:
        """The robot's mapper says what it is doing; its answer to a command is in it too."""
        self.board.apply_status(msg)
        self.model.set_hand_driven("driven by hand" in msg.end_text)    # (the rover's own words: docs/slam.md, rover-bot)
        self._refresh_home(msg)
        self._ask_for_trail()           # not only from tick(): that runs only while this tab is the one shown
        self.control.apply_status(msg)
        if self._join_id and msg.reply_to == self._join_id:
            self._join_answer, self._join_refusal = self.control.last_reply, msg.reply_refusal
        self._refresh_mapper()
        self._header()                  # a restart is in the header too
        self._available()

    def set_control_context(self, online: bool, control: pb.ControlState | None, holds_control: bool) -> None:
        """Whether the robot is online, its ControlState and whether this console holds control: the window says it
        about ten times a second. What can be done depends on them."""
        ctx = (online, control, holds_control)
        if ctx != self._ctx:
            self._ctx = ctx
            self._refresh_mapper()

    def _limits(self) -> tuple[pb.ExploreLimits, str]:
        """The limits the fields say, and what is wrong with them ('' when nothing)."""
        lim = pb.ExploreLimits(time_limit_s=self.time_limit.value(), speed_cap_mps=self.speed_cap.value(),
                               director=self.director_combo.currentData())
        box, why = mapcontrol.parse_box(self.box_edit.text())
        if why:
            return lim, why
        if box is not None:
            lim.has_box = True
            lim.box_min_x_m, lim.box_min_y_m, lim.box_max_x_m, lim.box_max_y_m = box
        return lim, mapcontrol.limits_problem(lim)

    def waiting_text(self) -> str:
        """What the empty picture waits for: the mapper itself, or its first pose and map. A simulator whose launcher left
        the mapper out (not built on that machine) never has one, and the picture says so."""
        if self.control.present():
            return "mapper up, no map yet"
        if self.mapper_left_out:
            return f"mapper not available on this machine ({self.mapper_left_out})"
        return "no mapper heard"

    def _refresh_waiting(self) -> None:
        text = self.waiting_text()
        if text != self.canvas.waiting:
            self.canvas.waiting = text
            self.canvas.update()

    def _refresh_mapper(self) -> None:
        self._refresh_waiting()
        online, control, holds = self._ctx
        limits, problem = self._limits()
        pose = self.model.pose
        lost = self._pose_lost()
        can = self.control.availability(online=online, control=control, holds_control=holds,
                                        name=self.map_name.text(), limits=limits, map_loaded=self.model.has_data, pose_lost=lost)
        if problem and can.explore.ok:
            can = mapcontrol.Availability(mapcontrol.Can(False, problem), can.stop, can.new_map, can.save, can.mark,
                                          can.load, can.go_home, can.confirm_pose, can.load_at_home)
        for button, c in ((self.explore_button, can.explore), (self.stop_button, can.stop),
                          (self.new_map_button, can.new_map), (self.save_button, can.save),
                          (self.load_button, can.load), (self.go_home_button, can.go_home),
                          (self.confirm_pose_button, can.confirm_pose)):
            button.setEnabled(c.ok and not self.control.pending)
            button.setToolTip(c.why if c.ok or not c.why else f"Not now: {c.why}")
        # Shown only while the mapper says the position was never checked (a continued map), so a verified map has no such button.
        # (and while the pose is LOST: the same word finds it again, with the robot standing still, rover-bot#46)
        show_confirm = self.control.unverified or (lost and self.control.present())
        self.confirm_pose_button.setVisible(show_confirm)
        self.confirm_at_home.setVisible(show_confirm)
        self.confirm_at_home.setEnabled(can.confirm_pose.ok and not self.control.pending)
        self.load_at_home.setEnabled(can.load_at_home.ok and not self.control.pending)
        self.load_at_home.setToolTip(can.load_at_home.why if can.load_at_home.ok or not can.load_at_home.why
                                     else f"Not now: {can.load_at_home.why}")
        self._refresh_off_limits(can.mark)
        line = self.control.status_line()
        if self.mapper_left_out and not self.control.present():
            line = f"mapper: not available on this machine ({self.mapper_left_out})"
        self.mapper_status.setText(line)
        self.mapper_status.setToolTip(line)           # the line can be longer than the room it has
        self._refresh_sensors()
        self.box_note.setText(problem)
        self.box_note.setVisible(bool(problem))
        force = self.control.limits_in_force() if not self.control.restart()[0] else ""
        self.force_note.setText(force)
        self.force_note.setVisible(bool(force) and not problem)
        self.box_edit.setStyleSheet(f"border: 1px solid {theme.WARN};" if problem else "")
        s = self.control.status
        in_force = None
        if s is not None and self.control.exploring and s.limits.has_box and not self.control.restart()[0]:
            in_force = (round(s.limits.box_min_x_m, 4), round(s.limits.box_min_y_m, 4),
                        round(s.limits.box_max_x_m, 4), round(s.limits.box_max_y_m, 4))
        draft = None
        if limits.has_box and not problem and not self.control.exploring:
            draft = mapcontrol.parse_box(self.box_edit.text())[0]
        if (in_force, draft) != (self.canvas.explore_box, self.canvas.explore_box_draft):
            self.canvas.explore_box, self.canvas.explore_box_draft = in_force, draft
            self.canvas.update()
        reply = self.control.last_reply
        quiet = reply is None or (reply[0] and self.control.last_reply_kind in (
            pb.MAP_COMMAND_EXPLORE, pb.MAP_COMMAND_STOP_EXPLORING, pb.MAP_COMMAND_GO_HOME)) or \
            self.control.last_reply_kind == pb.MAP_COMMAND_SET_OFF_LIMITS   # the status line says what a start or stop
        # did, and the Off limits panel what became of a change to the rectangles
        said = "" if quiet or reply is None else (reply[1] if reply[0] else f"{self.control.refused_as}: {reply[1]}")
        # wrapped here (a wrapping label is clipped in a scrolling panel), so that a refusal is shown whole, not cut at the strip's end
        self.mapper_note.setText("\n".join(textwrap.wrap(said, 70)))
        self.mapper_note.setToolTip(said)
        self.mapper_note.setStyleSheet(f"color:{theme.MUTED if reply is None or reply[0] else theme.WARN};")
        if s is not None and s.map_name and not self.map_name.hasFocus() and not self.map_name.text():
            self.map_name.setPlaceholderText(f"saved as {s.map_name}")
        self._refresh_join(online)
        self._refresh_director()

    def _refresh_sensors(self) -> None:
        """One line per configured sensor as the mapper judges it (a problem in the warning colour), and a no-gyro run said plainly."""
        rows = sensorstate.lines(self.control.status)
        html = "<br>".join(f'<span style="color:{theme.WARN if bad else theme.MUTED};">{html_escape(text)}</span>' for text, bad in rows)
        if html != self.sensor_note.text():
            self.sensor_note.setText(html)
        self.sensor_note.setVisible(bool(rows))
        self.sensor_note.setToolTip("\n".join(text for text, _bad in rows))
        # The range overlay needs the mapper's word as well as the data's: a sensor it says is absent or failed is not drawn.
        self.tof_box.setVisible(self._tof_box_wanted())
        if self._update_cone():
            self.canvas.update()

    def _tof_box_wanted(self) -> bool:
        return self.tof_state is not None and self.tof_state.present() and sensorstate.usable(self.control.status, pb.SENSOR_TOF)

    # -- the explore director: instructions to it and what it holds ---------------------------------------
    def show_director(self, msg: pb.DirectorState) -> None:
        """The director says what it holds (docs/interfaces.md section 11)."""
        self.director.apply_state(msg)
        if msg.last_instruction != self._sent_marker:          # it has taken something since this console sent
            self._instruction_sent = ""
        self._refresh_director()

    def _director_external(self) -> bool:
        """The director is in use: External is selected, or the run on has an external director."""
        s = self.control.status
        running = s is not None and self.control.exploring and (s.director or s.limits.director) == pb.DIRECTOR_EXTERNAL
        return self.director_combo.currentData() == pb.DIRECTOR_EXTERNAL or running

    def _director_picked(self, _i: int) -> None:
        if self.director_combo.isEnabled():          # a person's choice for the next Explore (not the run's, shown below)
            self._director_choice = self.director_combo.currentData()
        self._refresh_director()

    def _sync_director_combo(self) -> None:
        """While a run is active the selector shows the RUN's director (MapStatus) and is disabled: changing it would send
        nothing. Idle, it is the free choice for the next Explore."""
        s = self.control.status
        running = s is not None and self.control.exploring
        if running:
            want = pb.DIRECTOR_EXTERNAL if (s.director or s.limits.director) == pb.DIRECTOR_EXTERNAL else pb.DIRECTOR_ONBOARD
            tip = (f"the run in progress uses the {'external' if want == pb.DIRECTOR_EXTERNAL else 'on-board'} director; "
                   "this choice applies to the next Explore")
        else:
            want = self._director_choice
            tip = ("Who chooses the frontier the robot drives to next: its own rule, or the explore director (a local model "
                   "on the lab server) that the robot waits a bounded time for. Applies to the next Explore.")
        i = self.director_combo.findData(want)
        if i >= 0 and i != self.director_combo.currentIndex():
            self.director_combo.blockSignals(True)
            self.director_combo.setCurrentIndex(i)
            self.director_combo.blockSignals(False)
        self.director_combo.setEnabled(not running)
        self.director_combo.setToolTip(tip)

    def _refresh_director(self) -> None:
        self._sync_director_combo()
        heard = self.director.heard()
        external = self._director_external()
        why = "" if external and heard else ("select External in the director selector" if not external else
                                              "no director heard: python -m robo.director is not running, or not on this bus")
        text = directorcontrol.normalised(self.instruction_edit.text())
        for button, needs_text, tip in (
                (self.set_goal_button, True, "Make this text the goal (replaces the goal sent from a console)"),
                (self.add_hint_button, True, "Add this text as a hint to the goal (at most 6 are kept)"),
                (self.clear_goal_button, False, "Drop the goal and the hints sent from a console (a goal from the "
                                                "director's file or argument applies again)")):
            button.setEnabled(not why and (bool(text) or not needs_text))
            button.setToolTip(f"Not now: {why}" if why else tip)
        self.instruction_edit.setEnabled(not why)
        self.instruction_edit.setToolTip(f"Not now: {why}" if why else
                                         "Enter sets the goal when the director holds none, else adds a hint")
        s = self.director.state
        goal, hints = self.director.goal_text(), self.director.hints_text()
        self.director_goal.setText(goal)
        self.director_goal.setToolTip(goal)
        self.director_goal.setStyleSheet(f"color:{theme.MUTED if heard else theme.DIM};")
        self.director_hints.setText(hints)
        self.director_hints.setVisible(bool(hints))
        self.director_hints.setToolTip(hints)
        stat = self.control.status
        choice = ""
        if stat is not None and self.control.present() and ((stat.director or stat.limits.director) == pb.DIRECTOR_EXTERNAL
                                                            or stat.last_choice_source not in (pb.CHOICE_SOURCE_UNSPECIFIED,
                                                                                               pb.CHOICE_ONBOARD)):
            choice = "director: " + mapcontrol.director_text(stat)       # the one place the robot's reason is shown
        self.director_choice.setText(choice)
        self.director_choice.setVisible(bool(choice))
        self.director_choice.setToolTip(choice)
        note = ""
        if text and heard and s is not None:
            # a text that is too long is cut by the director: say which part it will use, for each of the two buttons
            note = directorcontrol.cut_note(text)
        note = note or self._instruction_sent
        self.instruction_note.setText(note)
        self.instruction_note.setVisible(bool(note))
        self._refresh_question()

    # -- a question to the director (robo-control#173, docs/director.md "Questions") -----------------------------
    def _question_text_changed(self, _text: str) -> None:
        self._refresh_question()

    def _refresh_question(self) -> None:
        """The question row works when a director is heard (whichever director the run uses: a question is not part of it)."""
        heard = self.director.heard()
        why = "" if heard else "no director heard: python -m robo.director is not running, or not on this bus"
        text = directorcontrol.normalised(self.question_edit.text())
        self.ask_button.setEnabled(not why and bool(text))
        self.ask_button.setToolTip(f"Not now: {why}" if why else
                                   "Ask the director's local model about what the pictures show now. Its answer is an opinion "
                                   "from pictures, not a measurement; the robot's measured values are listed beside it.")
        self.question_edit.setEnabled(not why)
        self.question_edit.setToolTip(f"Not now: {why}" if why else
                                      f"Enter asks; at most {questions.QUESTION_MAX} characters are asked")

    def _ask_clicked(self) -> None:
        """Ask the field's text, with the pictures the selector says. The text is kept unless it is sent."""
        text = directorcontrol.normalised(self.question_edit.text())
        if not self.ask_button.isEnabled() or not text:
            return
        self._question_id = max(self._question_id + 1, time.time_ns() // 1000)
        q = pb.DirectorQuestion(sender=self.director.sender, question_id=self._question_id, text=text,
                                views=self.question_view.currentData() or [])
        self._asked[(q.sender, q.question_id)] = questions.clean_question(text)
        self.question_edit.clear()
        self.question_requested.emit(q)
        self._show_answers()

    def show_answer(self, a: pb.DirectorAnswer) -> None:
        """A director's answer, this console's or anyone's: listed once, newest first."""
        key = (a.sender, a.question_id)
        if key in self._answer_keys:
            return
        self._answer_keys.add(key)
        self._asked.pop(key, None)
        self._answers.insert(0, a)
        del self._answers[ANSWERS_KEPT:]
        self._show_answers()

    def answers_text(self) -> str:
        """What the answers box holds: this console's questions waiting, then each answer, newest first."""
        lines = [f"Q: {q}  (asking the director...)" for q in reversed(list(self._asked.values()))]
        for a in self._answers:
            who = "" if a.sender == self.director.sender else f" [{a.sender}]"
            lines.append(f"Q{who}: {a.question}")
            lines += ["  " + line for line in questions.answer_lines(a)]
        return "\n".join(lines)

    def _show_answers(self) -> None:
        text = self.answers_text()
        if text != self.answers_view.toPlainText():
            self.answers_view.setPlainText(text)
        self.answers_view.setVisible(bool(text))

    def _send_instruction(self, kind: int) -> bool:
        """The field's text as a goal or a hint, or a clear. The text is kept until it is sent: a button that cannot work
        sends nothing."""
        button = {pb.INSTRUCTION_GOAL: self.set_goal_button, pb.INSTRUCTION_HINT: self.add_hint_button,
                  pb.INSTRUCTION_CLEAR: self.clear_goal_button}[kind]
        if not button.isEnabled():
            return False
        if kind == pb.INSTRUCTION_CLEAR:
            self.director.clear()
            self._instruction_sent = "sent clear, waiting for the director to say it holds it"
        else:
            text = self.instruction_edit.text()
            sent = self.director.set_goal(text) if kind == pb.INSTRUCTION_GOAL else self.director.add_hint(text)
            if sent is None:
                return False
            self.instruction_edit.clear()
            self._instruction_sent = f"sent {'goal' if kind == pb.INSTRUCTION_GOAL else 'hint'}, waiting for the director to say it holds it"
        st = self.director.state
        self._sent_marker = st.last_instruction if st is not None else ""
        self._refresh_director()
        return True

    def _enter_instruction(self) -> None:
        """Enter in the field: the goal when the director holds none, else a hint."""
        self._send_instruction(self.director.enter_kind())

    def _explore(self) -> None:
        limits, problem = self._limits()
        if not problem:
            self.control.explore(limits)
            self._refresh_mapper()

    def _stop_exploring(self) -> None:
        self.control.stop_exploring()
        self._refresh_mapper()

    def _go_home(self) -> None:
        """Drive back to the map's origin and park on it: the run's time limit and speed cap are the fields' (the box is
        not used). The status line says "going home ..." and the result."""
        limits, _ = self._limits()
        self.control.go_home(limits)
        self._refresh_mapper()

    def _save(self) -> None:
        if not mapcontrol.name_problem(self.map_name.text()):
            self.control.save_map(self.map_name.text())
            self._refresh_mapper()

    def _new_map_clicked(self) -> None:
        self.control.new_map()
        self._refresh_mapper()

    def _load(self) -> None:
        if not mapcontrol.name_problem(self.map_name.text()):
            self.control.load_map(self.map_name.text(), at_home=self.load_at_home.isChecked())
            self.load_at_home.setChecked(False)  # a tick is for one load: it is never carried over to the next
            self._refresh_mapper()

    def _confirm_pose(self) -> None:
        """The operator's word that the robot is where the map says (rover-bot#46): ends 'unverified' on the robot."""
        self.control.confirm_pose(at_home=self.confirm_at_home.isChecked())
        self.confirm_at_home.setChecked(False)   # a tick is for one confirmation
        self._refresh_mapper()

    # -- off limits: drag on the map to mark a rectangle, Undo, Clear (docs/interfaces.md section 10) ------------
    def _off_limits_base(self) -> list[mapcontrol.Rect]:
        """The list a change starts from: one sent and not answered yet, else the robot's."""
        pending = self.control.pending_off_limits()
        return list(pending) if pending is not None else self.control.off_limits()

    def _send_off_limits(self, rects: list[mapcontrol.Rect], *, undoable: bool = True) -> bool:
        if mapcontrol.off_limits_problem(rects):
            return False
        if undoable:
            self._undo.append(self._off_limits_base())
        self.control.set_off_limits(rects)
        self._refresh_mapper()
        return True

    def _marking(self, on: bool) -> None:
        self.canvas.set_marking(on)
        self._refresh_mapper()

    def _marked(self, rect: mapcontrol.Rect) -> None:
        if not self.mark_button.isEnabled():
            return
        rects = self._off_limits_base() + [rect]
        problem = mapcontrol.off_limits_problem(rects)
        if problem:
            self.off_limits_note = f"not sent: {problem}"
            self._refresh_mapper()
            return
        self.off_limits_note = ""
        self._send_off_limits(rects)

    def _undo_mark(self) -> None:
        if self._undo:
            self._send_off_limits(self._undo.pop(), undoable=False)

    def _clear_marks(self) -> None:
        if self._off_limits_base():
            self._send_off_limits([])

    off_limits_note = ""

    def _refresh_off_limits(self, can: mapcontrol.Can) -> None:
        if self.canvas.preview is not None and can.ok:
            can = mapcontrol.Can(False, "close the join's preview first: the picture is not the live map")
        ok = can.ok
        self.mark_button.setEnabled(ok)
        self.mark_button.setToolTip(can.why if ok or not can.why else f"Not now: {can.why}")
        if not ok and self.mark_button.isChecked():
            self.mark_button.setChecked(False)
        base = self._off_limits_base()
        self.undo_button.setEnabled(ok and bool(self._undo))
        self.undo_button.setToolTip("take back the last change this console made to the off-limits rectangles")
        self.clear_marks_button.setEnabled(ok and bool(base))
        self.clear_marks_button.setToolTip("keep the robot out of no rectangle (Undo brings them back)")
        pending = self.control.pending_off_limits()
        robot = self.control.off_limits()
        if self.canvas.off_limits != robot or self.canvas.off_limits_pending != pending:
            self.canvas.off_limits, self.canvas.off_limits_pending = robot, pending
            self.canvas.update()
        n = len(robot)
        lines = [f"{n} rectangle{'' if n == 1 else 's'}" if n else "none"]
        lines += [mapcontrol.describe_rect(r) for r in robot[-3:]]
        if n > 3:
            lines.insert(1, f"(the last 3 of {n})")
        if pending is not None:
            lines.append("sent, waiting for the robot")
        reply = self.control.last_reply
        if reply is not None and not reply[0] and self.control.last_reply_kind == pb.MAP_COMMAND_SET_OFF_LIMITS:
            lines.append(f"refused: {reply[1]}")
        elif self.off_limits_note:
            lines.append(self.off_limits_note)
        elif self.mark_button.isChecked():
            lines.append("drag on the map; right-click drops a drag")
        self.off_limits_text.setText("\n".join(lines))
        s = self.control.status
        names = list(s.saved_maps) if s is not None else []
        if names != self._saved_names.stringList():
            self._saved_names.setStringList(names)
            self.map_name.setToolTip("saved maps: " + ", ".join(names) if names else "")

    def _pose_lost(self) -> bool:
        pose = self.model.pose
        return pose is not None and ("LOST" in pose.flags or pose.state == pb.POSE_LOST)

    # -- joining two saved maps (rover-bot#164) ------------------------------------------------------------
    def _join_picks(self) -> tuple[str, str, str]:
        return self.join_a.currentText(), self.join_b.currentText(), self.join_name.text()

    def _join_inputs_changed(self, *_args) -> None:
        self._refresh_join(self._ctx[0])

    def _refresh_join(self, online: bool) -> None:
        if not hasattr(self, "join_text"):          # (the panel is still being built)
            return
        s = self.control.status
        names = list(s.saved_maps) if s is not None else []
        if [self.join_a.itemText(k) for k in range(self.join_a.count())] != names:
            picks = []
            for i, combo in enumerate((self.join_a, self.join_b)):
                was = combo.currentText()
                combo.blockSignals(True)
                combo.clear()
                combo.addItems(names)
                pick = was if was in names else names[min(i, len(names) - 1)] if names else ""
                if i == 1 and pick == picks[0] and len(names) > 1:     # (B was A's only choice before: another now)
                    pick = next(n for n in names if n != picks[0])
                picks.append(pick)
                combo.setCurrentIndex(names.index(pick) if pick in names else -1)
                combo.blockSignals(False)
        a, b, name = self._join_picks()
        self.join_name.setPlaceholderText(mapcontrol.join_default_name(a, b) if a and b else "joined map's name")
        preview_can, join_can = self.control.join_can(a, b, name, online=online)
        pv = self.canvas.preview
        if pv is not None:
            if (a, b) != (pv.a, pv.b):             # a placement is of one pair of maps: it goes with a change of A or B
                self._drop_placement(pv)
            self._refresh_preview(pv)
            if pv.join_problem() and join_can.ok:
                join_can = mapcontrol.Can(False, pv.join_problem())
            elif pv.placed is not None and join_can.ok:
                join_can = mapcontrol.Can(True, f"{join_can.why}; sent with your placement, {join_place.pose_text(pv.placed)}")
        pose = self.model.pose
        continue_can = self.control.continue_can(a, name, online=online, pose_known=pose is not None, pose_lost=self._pose_lost())
        if continue_can.ok and self._continue_placement(a) is not None and pv.join_problem():
            continue_can = mapcontrol.Can(False, pv.join_problem())
        self._refresh_place(pv, (a, b), preview_can)
        for button, c in ((self.preview_button, preview_can), (self.join_button, join_can), (self.join_load_button, join_can),
                          (self.continue_button, continue_can)):
            button.setEnabled(c.ok and not self.control.pending)
            button.setToolTip(c.why if c.ok or not c.why else f"Not now: {c.why}")
        if join_can.ok:
            self.join_load_button.setToolTip(join_can.why + ", then go on with it (the mapper restarts)")
        self.close_preview_button.setVisible(pv is not None)
        # The words: this console's join (its report, or the refusal that came without one), else the robot's newest join (anyone's).
        report = self.control.join_report(self._join_id) if self._join_id else None
        if report is None:
            report = self._join_held
        lines: list[str] = []
        if report is not None:
            lines = mapcontrol.join_lines(report)
            if not report.running and not report.joined and self._join_answer is not None and not self._join_answer[0]:
                lines.insert(1, f"refused: {self._join_answer[1]}")
        elif self._join_answer is not None and not self._join_answer[0]:
            lines = [f"join refused: {self._join_answer[1]}"]
        elif self._join_id and self.control.joining:
            lines = ["join sent, waiting for the robot"]
        elif s is not None and s.HasField("join"):
            lines = mapcontrol.join_lines(s.join)
        refused_at_once = report is None and self._join_answer is not None and not self._join_answer[0]
        if self._join_align is not None and (refused_at_once or (report is not None and not report.running)):
            own = pv.own[1] if pv is not None and pv.own is not None else ""
            kind, words = join_place.outcome(report, self._join_refusal, self._join_answer[1] if self._join_answer is not None else "", own)
            if kind not in join_place.WOULD_JOIN:           # (join_lines says those)
                lines.append(words)
            if pv is not None and pv.request_id == self._join_id and pv.unchecked():
                lines.append("(B was moved since: this is the verdict of where it was)")
        if pv is not None and pv.note:
            lines.append(pv.note)
        text = self._wrapped("\n".join(lines), 30) if lines else ""
        if text != self.join_text.text():
            self.join_text.setText(text)
        self.join_text.setVisible(bool(text))
        refused = (report is not None and not report.running and not report.joined) or refused_at_once
        self.join_text.setStyleSheet(f"color:{theme.WARN if refused else theme.MUTED};")

    def _refresh_place(self, pv: JoinPreview | None, pair: tuple[str, str], preview_can: mapcontrol.Can) -> None:
        """The controls that place B by hand (shown with the preview), and the placement as numbers."""
        placing = self.canvas.placing
        self.place_button.blockSignals(True)
        self.place_button.setChecked(placing)
        self.place_button.blockSignals(False)
        if any(k.isEnabled() != placing for k in self.place_keys):
            for k in self.place_keys:
                k.setEnabled(placing)
            self.refresh_edit_actions()
        for w in self.place_buttons:
            w.setVisible(pv is not None)
        if pv is None:
            self.place_text.hide()
            return
        kind, _words = pv.outcome()
        answer, placed = pv.answer(), pv.placed
        none = "B was not placed by hand"
        place = check = take = ""
        if pair != (pv.a, pv.b):
            place = check = take = f"the preview is of {pv.a!r} and {pv.b!r}: press Preview for the maps picked now"
        else:
            if pv.known("a") is None or pv.known("b") is None:
                place = pv.note or "waiting for the grids of A and B"
            if placed is None:
                check = take = none
            elif answer is None:
                take = "the robot has no answer of its own for this pair"
            elif kind in join_place.WOULD_JOIN or placed == answer:
                take = "B is drawn there already"
            if not preview_can.ok:
                check = preview_can.why
            elif placed is not None:
                check = mapcontrol.align_problem(placed)
        for button, why, tip in (
                (self.place_button, place, f"Put B by hand where its walls lie on A's: {PLACE_HINT.replace('   ·   ', '; ')}; a right click "
                                           "drops a drag. Decimetres and a few degrees are enough. Nothing is sent before Check or Join"),
                (self.check_button, check, "a dry run with B where you put it: the robot checks it against the matches, saves nothing"),
                (self.robot_answer_button, take, "Take the robot's answer (dashed) as the placement"),
                (self.clear_place_button, none if placed is None else "", "Drop the placement: the robot's own verdict again, and a Join without one")):
            button.setEnabled(not why and not (button is self.check_button and self.control.pending))
            button.setToolTip(f"Not now: {why}" if why else tip)
        shown = placed if placed is not None else pv.shown(True) if placing else None
        if shown is None:
            self.place_text.hide()
            return
        state = (("not moved yet: the robot's answer" if answer is not None else "not moved yet: its middle on A's") if placed is None
                 else "placed by hand, not checked" if pv.unchecked() else "placed by hand, being checked" if pv.computing()
                 else "placed by hand, would join" if kind in join_place.WOULD_JOIN else f"placed by hand, {kind}")
        self.place_text.setText(f"B at x {shown[0]:+.2f} m, y {shown[1]:+.2f} m\nturned {math.degrees(shown[2]):+.1f} deg\n" + self._wrapped(state, 30))
        self.place_text.setStyleSheet(f"color:{theme.MUTED if placed is None else theme.TEXT};")
        self.place_text.show()

    def _refresh_preview(self, pv: JoinPreview) -> None:
        """The open preview takes the dry run's report and words as they come, and asks for A's and B's grids until they are whole."""
        changed = False
        report = self.control.join_report(pv.request_id) if pv.request_id else None
        if report is not None and (pv.report is None or report.SerializeToString() != pv.report.SerializeToString()):
            pv.report = pb.MapJoinReport()
            pv.report.CopyFrom(report)
            changed = True
        if self._join_id == pv.request_id and self._join_answer is not None and not self._join_answer[0] \
                and pv.refusal != self._join_answer[1]:
            pv.refusal, pv.refusal_code = self._join_answer[1], self._join_refusal
            changed = True
        pv.note_own()
        note = ""
        if self.saved_grids.old_mapper:
            note = OLD_MAPPER_TEXT
        else:
            for key, name in (("a", pv.a), ("b", pv.b)):
                if self.saved_grids.grid(name) is not None:
                    if key not in pv.pictures:
                        note = f"the saved map {name!r} has no occupancy grid"
                elif self.saved_grids.to_ask(name):
                    self.saved_map_requested.emit(name)
                elif self.saved_grids.given_up(name):
                    note = f"no grid of {name!r} came from the robot (asked {self.saved_grids.asked[name][1]} times)"
        if note != pv.note:
            pv.note = note
            changed = True
        if changed:
            self.canvas.preview_changed()

    def saved_map_fetching(self, name: str, on: bool) -> None:
        """The bridge began (on) or ended a fetch of a saved map's grid: only a fetch begun counts as an asking."""
        if on:
            self.saved_grids.started(name)
        else:
            self.saved_grids.ended(name)
            if self.canvas.preview is not None:
                self._refresh_preview(self.canvas.preview)

    def show_saved_tiles(self, msg: pb.MapTiles) -> None:
        """A part of a saved map's grid, asked for by name for the preview (the bridge's answer to saved_map_requested)."""
        name = self.saved_grids.apply(msg)
        pv = self.canvas.preview
        if pv is None:
            return
        if name in (pv.a, pv.b):
            key = "a" if name == pv.a else "b"
            mirror = self.saved_grids.grid(name)
            got = occupancy_rgba(mirror, A_RGB if key == "a" else B_RGB) if mirror is not None else None
            if got is not None:
                pv.pictures[key] = (got[0], got[1], got[2], mirror.cell_m)
            else:
                pv.pictures.pop(key, None)
        self._refresh_preview(pv)
        self.canvas.preview_changed()
        self._refresh_join(self._ctx[0])

    def _preview_clicked(self) -> None:
        a, b, _name = self._join_picks()
        if not self.preview_button.isEnabled():
            return
        cmd = self.control.join_maps(a, b, dry_run=True)
        self._join_sent(cmd.request_id, None)
        self.saved_grids.reset(a, b)           # asked again: either may have been saved again since
        self.saved_grids.old_mapper = False
        if self.mark_button.isChecked():
            self.mark_button.setChecked(False)
        self.canvas.set_preview(JoinPreview(a, b, request_id=cmd.request_id))
        self._refresh_mapper()

    def _close_preview(self) -> None:
        self.canvas.set_preview(None)
        self._refresh_mapper()

    def _join_sent(self, request_id: int, align: join_place.Pose | None) -> None:
        """A join (or a dry run) went out, with this placement of B or none: the words are about it from now on."""
        self._join_id, self._join_align = request_id, align
        self._join_answer, self._join_refusal, self._join_held = None, 0, None

    # -- placing B by hand (rover-bot#164): the gestures are the canvas's, here are the buttons, the keys and what is sent --------------------
    def _place_toggled(self, on: bool) -> None:
        if on and self.join_name.hasFocus():
            self.join_name.clearFocus()             # (a text field takes Alt+arrows on macOS)
        self.canvas.set_placing(on)
        self._refresh_join(self._ctx[0])

    def _place_key(self, _checked: bool = False) -> None:
        action = self.sender()
        if isinstance(action, QAction):
            right, down, turn = action.data()
            if turn:
                self.canvas.turn_b(turn)
            else:
                self.canvas.nudge_b(right, down)

    def _check_clicked(self) -> None:
        pv = self.canvas.preview
        self._refresh_join(self._ctx[0])
        if pv is None or pv.placed is None or not self.check_button.isEnabled():
            return
        cmd = self.control.join_maps(pv.a, pv.b, dry_run=True, align=pv.placed)
        pv.check_sent(cmd.request_id)
        self._join_sent(cmd.request_id, pv.placed)
        self.canvas.preview_changed()
        self._refresh_mapper()

    def _robot_answer_clicked(self) -> None:
        pv = self.canvas.preview
        if pv is not None and pv.placed is not None and pv.answer() is not None:
            pv.placed = pv.answer()
            self.canvas.preview_changed()
            self._refresh_join(self._ctx[0])

    def _clear_place_clicked(self) -> None:
        pv = self.canvas.preview
        if pv is not None:
            self._drop_placement(pv)
            self._refresh_join(self._ctx[0])

    def _drop_placement(self, pv: JoinPreview) -> None:
        """No placement any more: the preview, the words and the next Join are the robot's own again."""
        self.canvas.set_placing(False)
        if pv.placed is None and pv.asked is None:
            return
        ours = pv.asked is not None and self._join_id == pv.request_id        # the words are about the check that is dropped
        pv.clear_placement()
        if ours:
            self._join_sent(0, None)
            self._join_held = pv.report
            if pv.refusal:
                self._join_answer, self._join_refusal = (False, pv.refusal), pv.refusal_code
        self.canvas.preview_changed()

    def _join_only_clicked(self) -> None:
        self._join_clicked(load=False)

    def _join_and_load_clicked(self) -> None:
        self._join_clicked(load=True)

    def _join_clicked(self, load: bool) -> None:
        a, b, name = self._join_picks()
        if not (self.join_load_button if load else self.join_button).isEnabled():
            return
        pv = self.canvas.preview
        align = pv.placed if pv is not None and (pv.a, pv.b) == (a, b) else None     # (the numbers Check sent: join_problem)
        cmd = self.control.join_maps(a, b, name, load=load, align=align)
        self._join_sent(cmd.request_id, align)
        if load and self.canvas.preview is not None:
            self.canvas.set_preview(None)       # the joined map comes up as the live one
        self._refresh_mapper()

    def _continue_placement(self, a: str) -> join_place.Pose | None:
        """The placement by hand that goes with "Continue A from here": the open preview's, when it is of A and the map the robot is on."""
        pv = self.canvas.preview
        return pv.placed if pv is not None and (pv.a, pv.b) == (a, self.control.here_name()) else None

    def _continue_clicked(self) -> None:
        a, _b, name = self._join_picks()
        if not self.continue_button.isEnabled():
            return
        align = self._continue_placement(a)
        cmd = self.control.join_and_continue(a, name=name, align=align)
        self._join_sent(cmd.request_id, align)
        if self.canvas.preview is not None:
            self.canvas.set_preview(None)       # the joined map comes up as the live one
        self._refresh_mapper()

    def tick(self) -> None:
        """Called by the window a few times a second: marks a pose that stopped arriving, and repaints a stalled
        camera inset so its frame age keeps counting (a live one repaints per frame)."""
        self._header()
        self._refresh_mapper()
        self._ask_for_trail()
        if self._update_cone():
            self.canvas.update()
        inset = self.canvas.inset
        age = inset.age_s()
        if inset.isVisible() and (age is None or age > 0.2):
            inset.update()

    # -- the view ---------------------------------------------------------------------------------------
    def _update_cone(self) -> bool:
        g = self.d.geometry
        # The sonar is drawn only while it works: the firmware reports no echo (999) for a sensor that is gone as well,
        # and a cone for a sensor that sees nothing says nothing true.
        echoing = self._echo_t is not None and self.clock() - self._echo_t <= ECHO_RECENT_S
        new = self.model.sonar_cone(g, self._state, self.d.actuator("pan") is not None,
                                    self.d.sensor("range") is not None and echoing)
        changed = new != self.canvas.cone
        self.canvas.cone = new
        wedge = None
        if self.view_box.isChecked() and (self.cameras or float(g.get("mast_fov_deg") or 0) > 0):
            wedge = self.model.view_wedge(g, self._state, self.d.actuator("pan") is not None, self.view_range.value())
        if wedge != self.canvas.wedge:
            changed = True
            self.canvas.wedge = wedge
        fan = None
        if self.tof_state is not None and self.model.pose is not None and sensorstate.usable(self.control.status, pb.SENSOR_TOF):
            mp = self.model.pose.map_pose
            fan = self.tof_state.fan(mp.x_m, mp.y_m, mp.yaw_rad,
                                     MapModel.pan_rad(g, self._state, self.d.actuator("pan") is not None))
        if fan != self.canvas.tof_fan:
            changed = True
            self.canvas.tof_fan = fan
        return changed

    def _wedge_changed(self, *_args) -> None:
        self._update_cone()
        self.canvas.update()
        self.view_wedge_changed.emit({"shown": self.view_box.isChecked(), "range_m": self.view_range.value()})

    def _new_map(self) -> None:
        """The robot is on another map: nothing drawn of the last one remains."""
        self.canvas.atlas.reset()
        self._undo.clear()                      # the rectangles of the old map were in its frame
        self.canvas.selected = self.canvas.hovered = self.canvas.selected_station = 0
        self.canvas.selection = set()
        self.canvas.selected_frontier = self.canvas.hovered_frontier = 0
        if self.model.map_id and self.board.map_id != self.model.map_id:     # the frontiers were of the last map
            self.board.reset(self.model.map_id)
        self.peek.hide()
        self._set_frames([], None)
        self.selected_text.setText("click an object or a station")
        self.canvas.set_live_auto_fit(not self.canvas.live_follow())
        self._objects_rx = None
        self._refresh_layers()
        if self.model.lab is not None:          # the lab pose does not belong to the new map's frame: not aligned now
            self.show_lab_pose(self.model.lab)
            self.align_button.setText("Draw on the map")

    def _header(self) -> None:
        m = self.model
        pose = m.pose
        stale = pose is not None and self._pose_rx is not None and self.clock() - self._pose_rx > STALE_S
        restart, restart_s, _kind = self.control.restart()
        if restart == "restarting":          # the mapper is being started again for a new or loaded map: not a lost robot
            self.state_pill.set("RESTARTING", theme.INFO)
            stale = True
        elif restart == "overdue":
            self.state_pill.set("NO MAPPER", theme.BAD)
            stale = True
        elif pose is None:
            self.state_pill.set("NO POSE", theme.DIM, filled=False)
        elif stale:
            self.state_pill.set("STALE", theme.WARN)
        else:
            text, colour = STATE_PILLS.get(pose.state, ("POSE", theme.DIM))
            self.state_pill.set(text, colour)
        active = set(m.flags()) if pose is not None and not stale else set()
        for flag, pill in self.flag_pills.items():
            if flag in active:
                pill.set(flag, FLAG_COLOURS[flag])
            else:
                pill.set(flag, theme.DIM, filled=False)
        if pose is not None:
            mp = pose.map_pose
            text = f"x {mp.x_m:+.2f} m   y {mp.y_m:+.2f} m   heading {math.degrees(mp.yaw_rad):+.0f} deg"
            extra = sorted(f for f in active if f not in FLAG_ORDER)
            if extra:
                text += "   " + " ".join(extra)
            self.pose_text.setText(text)
        else:
            self.pose_text.setText("")
        shown, total = self.canvas.object_counts()
        bits = [f"map {m.map_id or '?'}", f"revision {m.revision}", f"{len(m.stations)} stations",
                f"{total} objects" if shown == total else f"{shown} shown of {total} objects"
                + (", the rest faint" if self.canvas.objects_mode == "established" else "")]
        if restart == "restarting":
            bits.append(f"mapper restarting ({restart_s:.0f} s): the pose and map come back with it")
        elif restart == "overdue":
            bits.append(f"mapper silent for {restart_s:.0f} s after its restart")
        elif pose is not None:
            bits.append("from " + ("+".join(pose.sources) if pose.sources else "nothing this frame"))   # what it says
        if m.needs_full:
            bits.append("waiting for the whole map")
        waiting, named = m.backlog
        if waiting or named:
            bits.append(f"labelling: {waiting} waiting, {named} named")
        if self.canvas.selection:
            bits.append(f"{len(self.canvas.selection)} selected")
        if self.edits.status:
            bits.append(self.edits.status)
        if self._objects_rx is not None and self.clock() - self._objects_rx > LABELLER_SILENT_S:
            bits.append(f"labels last updated {self.clock() - self._objects_rx:.0f} s ago (labeller silent?)")
        self.info_text.setText("   ·   ".join(bits))

    def _set_follow(self, on: bool) -> None:
        if self.canvas.preview is not None:          # (the live view's: taken up when the preview closes)
            self.canvas.keep_live_follow(on)
            return
        self.canvas.follow = on
        if on:
            self.canvas.auto_fit = False
            self.canvas.follow_pose()
        self.canvas.update()

    def _orientation_changed(self, _i: int) -> None:
        key = self.orientation_combo.currentData()
        self.canvas.set_orientation(key)
        self.orientation_changed.emit(key)

    def _sync_follow(self) -> None:
        if self.follow_box.isChecked() and not self.canvas.follow:
            self.follow_box.setChecked(False)

    def _fit(self) -> None:
        if self.canvas.preview is not None:          # Fit map frames the preview; the live view is left as it was
            self.canvas._preview_fit = True
            self.canvas.fit()
            return
        self.follow_box.setChecked(False)
        self.canvas.auto_fit = True
        self.canvas.fit()

    def _refresh_layers(self) -> None:
        """A layer the mapper does not publish is greyed, with the reason beside the boxes and in the box's tooltip,
        never left to draw nothing silently; one it publishes with no cell yet says so."""
        absent, empty = [], []
        for name, box in self.layer_boxes.items():
            state = self.model.layer_state(name)
            box.setEnabled(state != "absent")
            tip = {"absent": "this robot's mapper does not publish this layer",
                   "empty": "published, but no cell of it is set yet",
                   "unknown": "the mapper has not described its layers yet"}.get(state, "")
            box.setToolTip(tip)
            if state == "absent":
                absent.append(LAYER_LABELS[name])
            elif state == "empty":
                empty.append(LAYER_LABELS[name])
        text = []                  # wrapped here, not by the label: a wrapping label is clipped in a scrolling panel
        if absent:
            text += textwrap.wrap("not published by this mapper (so far): " + ", ".join(absent), 30)
        if empty:
            text += textwrap.wrap("nothing in it yet: " + ", ".join(empty), 30)
        self.layers_note.setText("\n".join(text))
        self.layers_note.setVisible(bool(text))

    def _explore_box_toggled(self, on: bool) -> None:
        self.canvas.show_explore_box = on
        self.canvas.update()

    def _layers_changed(self) -> None:
        on = frozenset(n for n, b in self.layer_boxes.items() if b.isChecked())
        self.canvas.layers = on
        self.canvas.atlas.paint(self.model, self.model.tile_keys(), on)
        self.canvas.update()

    def _align(self) -> None:
        if self.model.align_lab():
            self.show_lab_pose(self.model.lab)
            self.align_button.setText("Draw on the map (again)")
            self.canvas.update()

    def _show_object(self, oid: int) -> None:
        o = self.model.objects.get(oid)
        if o is None:
            if not self.canvas.selected_station:
                self.selected_text.setText("click an object or a station")
                self.selected_text.setStyleSheet(f"color:{theme.MUTED};")
                self._set_frames([], None)
        else:
            self.selected_text.setText(self._wrapped(self.model.describe_object(o)))
            self.selected_text.setStyleSheet(f"color:{theme.TEXT};")
            if self._frame_object is None or o.id != self._frame_object.id:
                self._set_frames(self.model.object_views(o), o)
            else:                                   # the same object, republished: keep the frame being looked at
                self._frames, self._frame_object = self.model.object_views(o), o
                self._frame_i = min(self._frame_i, max(len(self._frames) - 1, 0))
                self._show_frame()

    @staticmethod
    def _wrapped(text: str, width: int = 24) -> str:
        """The text in lines of at most `width` characters, a long address broken where it must be: a label cannot wrap
        a word, and one long line would widen the whole side panel."""
        return "\n".join(textwrap.fill(line, width, subsequent_indent="  ", break_long_words=True) or " "
                         for line in text.splitlines())

    def _show_station(self, sid: int) -> None:
        s = self.model.stations.get(sid)
        if s is None:
            return
        where = f"{s.pose.x_m:.2f}, {s.pose.y_m:.2f} m" if s.HasField("pose") else "place not known"
        self.selected_text.setText(f"station {s.id}: {where}, "
                                   f"{len(self.model.station_keyframes(s))} picture(s)")
        self.selected_text.setStyleSheet(f"color:{theme.TEXT};")
        self._set_frames([ObjectView(kf, None) for kf in self.model.station_keyframes(s)], None)

    # -- the frame behind what is selected ---------------------------------------------------------------------
    def _set_frames(self, frames: list, obj: pb.MapObject | None) -> None:
        self._frames, self._frame_i, self._frame_object = frames, 0, obj
        self._show_frame()
        if frames:       # the side panel scrolls on a short window: bring the new selection's picture into view
            QTimer.singleShot(0, self._reveal_frame)

    def _reveal_frame(self) -> None:
        try:          # vertically only: never slide the panel sideways
            bar = self.side_scroll.verticalScrollBar()
            top = self.frame_panel.mapTo(self.side_scroll.widget(), QPoint(0, 0)).y()
            bar.setValue(max(0, top - self.selected_text.sizeHint().height() // 2))
        except RuntimeError:         # the tab was closed first
            pass

    # Slots for the tab's own widgets. They are bound methods and not lambdas that capture `self` on purpose: PyQt keeps a lambda
    # alive on the sender, so a lambda over `self` connected to a child of `self` is a reference cycle, the tab then outlives
    # its last name until the cyclic collector runs, and that can be in the middle of the tab's own paint (the canvas is
    # deleted under paintEvent: RuntimeError, then a segmentation fault, in gates of 2026-12-11). A bound method of a QObject
    # holds no reference to it. tests/test_console_map_lifetime.py checks that the tab is freed when its last name goes.
    def _set_goal_clicked(self, _checked: bool = False) -> None:
        self._send_instruction(pb.INSTRUCTION_GOAL)

    def _add_hint_clicked(self, _checked: bool = False) -> None:
        self._send_instruction(pb.INSTRUCTION_HINT)

    def _clear_goal_clicked(self, _checked: bool = False) -> None:
        self._send_instruction(pb.INSTRUCTION_CLEAR)

    def _instruction_text_changed(self, _text: str = "") -> None:
        self._refresh_director()

    def _mapper_inputs_changed(self, _value: object = None) -> None:
        self._refresh_mapper()

    def _overlay_toggled(self, on: bool) -> None:
        if self.overlay_state is not None:
            self.overlay_state.set_enabled(on)

    def _previous_frame_clicked(self, _checked: bool = False) -> None:
        self._step_frame(-1)

    def _next_frame_clicked(self, _checked: bool = False) -> None:
        self._step_frame(1)

    def _step_frame(self, d: int) -> None:
        if self._frames:
            self._frame_i = (self._frame_i + d) % len(self._frames)
            self._show_frame()

    def _show_frame(self) -> None:
        """The current frame of the selection: its picture (fetched once, kept), the object's box, a caption; or why
        there is no picture."""
        n = len(self._frames)
        sel = bool(self.canvas.selected or self.canvas.selected_station)
        self.frame_nav.setVisible(n > 1)
        if not n:
            self.frame_panel.hide()
            self.frame_caption.setText("")
            self.frame_panel.set(None, None, False)
            self.frame_url = ""
            if sel and (self.canvas.selected or self.canvas.selected_station):
                self.frame_note.setText("no picture: no keyframe of it received")
                self.frame_note.show()
            else:
                self.frame_note.hide()
            return
        view = self._frames[self._frame_i]
        kf = view.keyframe
        self.frame_url = kf.image_url
        image = self.images.get(kf.image_url, self._ref(kf))
        self.frame_panel.show()
        self.frame_panel.set(image, view, True)
        self.frame_caption.setText(f"{self._frame_i + 1}/{n}  kf {kf.id}")
        if image is not None:
            held = self.images.note(kf.image_url)         # where it came from, when that is the lab server's copy
            self.frame_note.setStyleSheet(f"color:{theme.MUTED};")
            self.frame_note.setText(held)
            self.frame_note.setVisible(bool(held))
        else:
            note = ("loading the picture" if self.images.pending(kf.image_url)
                    else f"no picture: {self.images.problem(kf.image_url)}")
            self.frame_note.setStyleSheet(f"color:{theme.WARN};")
            self.frame_note.setText("\n".join(textwrap.wrap(note, 26)))
            self.frame_note.show()
