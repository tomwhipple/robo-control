"""What the robot believes it sees, drawn over its video (docs/interfaces.md section 14, docs/console.md "The rover's view").

The robot publishes a `CameraView` for some of its camera frames: per column band where the floor ended, how far it
was followed, the range it reads that row as, the body's corridor and the stop rule in force, all as picture pixels and
millimetres. Nothing here knows the robot's camera: every row drawn, and every distance labelled, comes from the
message. The picture does the scaling (the message's picture size to the widget's).

Three parts, none of which needs a window except the last:
  * the geometry (`band_points`, `floor_end_segments`, `corridor_lines`, `range_ticks`, `nearest_foot`, ...): message in,
    picture-pixel numbers out, unit-tested;
  * the matching (`CameraViewStore.pick`): which message may be drawn over the frame on the screen. It is a statement
    about ONE frame, so it is drawn over that frame (the video's exposure time within MATCH_TOL_S of the message's),
    or, when the head has not been moving, over the pictures taken a moment later, fading out with age and gone by
    STALE_S. While the head sweeps, a message of another time is never drawn;
  * the painting (`paint_camera_view`).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Callable, Iterable

import robo_v1_pb2 as pb

MATCH_TOL_S = 0.07        # a message describes the frame on screen when their exposure times are this close
STALE_S = 0.5             # no message older than this is drawn, whatever the head did
PAN_STEADY_RAD = 0.02     # the head counts as still when the pans of the messages around a frame differ by less (1.1 degrees)
FRESH_FADE_S = 0.15       # a steady-head overlay of this age or less is drawn as strongly as an exact match
TICKS_MM = (600, 1000, 1500, 2000)    # the corridor's range ticks that are labelled
STOP_SHOWN_MS = 4000      # the verdict stays in its corner this long after the decision

BAND_NOT_DECIDED = pb.CAMERA_BAND_NOT_DECIDED
BAND_UNKNOWN = pb.CAMERA_BAND_UNKNOWN
BAND_CLEAR = pb.CAMERA_BAND_CLEAR
BAND_FOOT = pb.CAMERA_BAND_FOOT
FLAG_IN_CORRIDOR = 1
FLAG_AT_BOTTOM = 2
FLAG_DRIFT = 4


# ---- geometry: the message's numbers, as picture-pixel primitives ---------------------------------------------------
@dataclass(frozen=True)
class BandPoint:
    band: int
    state: int
    u: float          # the band's centre column
    u0: float         # its left and right edges
    u1: float
    row: float        # foot or reach row (0 when the state has none)
    range_mm: int     # -1: past what the camera places; 0: none
    lateral_mm: int
    in_corridor: bool
    bound: bool       # a foot in the nearest row: a bound ("at or inside the blind strip"), not a place
    by_drift: bool


def band_points(msg: pb.CameraView) -> list[BandPoint]:
    """One entry per band the message describes (as many as its arrays hold)."""
    n = min(msg.bands, len(msg.band_state), len(msg.band_row))
    out = []
    for b in range(n):
        flags = msg.band_flags[b] if b < len(msg.band_flags) else 0
        u0 = msg.band_x0 + b * msg.band_width
        out.append(BandPoint(
            band=b, state=msg.band_state[b], u=u0 + 0.5 * msg.band_width, u0=float(u0), u1=float(u0 + msg.band_width),
            row=float(msg.band_row[b]),
            range_mm=msg.band_range_mm[b] if b < len(msg.band_range_mm) else 0,
            lateral_mm=msg.band_lateral_mm[b] if b < len(msg.band_lateral_mm) else 0,
            in_corridor=bool(flags & FLAG_IN_CORRIDOR), bound=bool(flags & FLAG_AT_BOTTOM), by_drift=bool(flags & FLAG_DRIFT)))
    return out


def floor_end_segments(points: Iterable[BandPoint]) -> list[tuple[float, float, float, float, int]]:
    """The line across the bands where the floor ends or stops being followed: a segment between the centres of two
    neighbouring decided bands, (u0, v0, u1, v1, state), the state of the band on the right unless one of the two is a
    foot (a foot shows). Unknown and undecided bands break the line."""
    segs = []
    prev: BandPoint | None = None
    for p in points:
        if p.state not in (BAND_CLEAR, BAND_FOOT):
            prev = None
            continue
        if prev is not None:
            state = BAND_FOOT if BAND_FOOT in (prev.state, p.state) else BAND_CLEAR
            segs.append((prev.u, prev.row, p.u, p.row, state))
        prev = p
    return segs


def corridor_lines(msg: pb.CameraView) -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    """The body's corridor's two edges as polylines of picture points, nearest first."""
    def pairs(flat) -> list[tuple[float, float]]:
        return [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat) - 1, 2)]
    return pairs(msg.corridor_left), pairs(msg.corridor_right)


def range_ticks(msg: pb.CameraView, wanted: Iterable[int] = TICKS_MM) -> list[tuple[int, tuple[float, float], tuple[float, float]]]:
    """The labelled ticks along the corridor: (range_mm, left point, right point) for each wanted range the message
    gives a point for."""
    left, right = corridor_lines(msg)
    out = []
    for i, r in enumerate(msg.corridor_range_mm):
        if r in wanted and i < len(left) and i < len(right):
            out.append((r, left[i], right[i]))
    return out


def nearest_foot(msg: pb.CameraView) -> tuple[float, float, int] | None:
    """The nearest foot in the corridor, as the stop rule has it: (u, v, range_mm) at its band's centre, or None."""
    s = msg.stop
    if not s.foot or not (0 <= s.foot_band < min(msg.bands, len(msg.band_row))):
        return None
    return (msg.band_x0 + (s.foot_band + 0.5) * msg.band_width, float(msg.band_row[s.foot_band]), s.foot_range_mm)


def line_points(flat) -> tuple[float, float, float, float] | None:
    return (float(flat[0]), float(flat[1]), float(flat[2]), float(flat[3])) if len(flat) >= 4 else None


def metres(mm: int) -> str:
    return f"{mm / 1000:.2f} m"


def short_metres(mm: int) -> str:
    return f"{mm / 1000:g}"


def frame_time(msg: pb.CameraView) -> float:
    return msg.frame_ns / 1e9


# ---- matching ---------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class Pick:
    msg: pb.CameraView
    alpha: float       # 1 = as strong as drawn gets, 0 = not drawn
    exact: bool        # the message describes this very frame
    age_s: float       # |exposure - frame time|


class CameraViewStore:
    """The robot's recent CameraViews, and which of them may be drawn over the frame on the screen."""

    def __init__(self, keep: int = 24) -> None:
        self.msgs: deque[pb.CameraView] = deque(maxlen=keep)
        self.camera = ""

    def add(self, msg: pb.CameraView) -> None:
        if self.msgs and msg.frame_ns < self.msgs[-1].frame_ns:
            if msg.frame_seq and msg.frame_seq < self.msgs[-1].frame_seq:    # the robot's program restarted: forget the old
                self.msgs.clear()
            else:
                return
        if self.msgs and self.msgs[-1].frame_seq == msg.frame_seq and msg.frame_seq:
            self.msgs[-1] = msg           # the same frame again (a stop decision's message): the newer says more
        else:
            self.msgs.append(msg)
        self.camera = msg.camera or self.camera

    def clear(self) -> None:
        self.msgs.clear()

    def pick(self, exposure_t: float | None, approx: bool = False) -> Pick | None:
        """The message to draw over a frame exposed at `exposure_t` (the video's X-Timestamp-Ns, UTC seconds). With
        `approx`, the time is only the frame's arrival (no exposure time in the stream): it is then never an exact match
        and the head must have been still."""
        if exposure_t is None or not self.msgs:
            return None
        best = min(self.msgs, key=lambda m: abs(frame_time(m) - exposure_t))
        dt = abs(frame_time(best) - exposure_t)
        if not approx and dt <= MATCH_TOL_S:
            return Pick(best, 1.0, True, dt)
        if dt > STALE_S:
            return None
        if not self._head_still(best, exposure_t):
            return None
        fade = 1.0 if dt <= FRESH_FADE_S else max(0.0, 1.0 - (dt - FRESH_FADE_S) / (STALE_S - FRESH_FADE_S))
        return Pick(best, 0.75 * fade, False, dt) if fade > 0.0 else None

    def _head_still(self, best: pb.CameraView, exposure_t: float) -> bool:
        """Every message within STALE_S of the frame has the pan of `best`, and the frame is not past the newest message
        by more than that (a head that moved since cannot be known to have been still)."""
        lo, hi = min(frame_time(best), exposure_t), max(frame_time(best), exposure_t)
        neighbours = [m for m in self.msgs if lo - 0.3 <= frame_time(m) <= hi + 0.3]
        if len(neighbours) < 2 and hi - frame_time(self.msgs[-1]) > 0.35:
            return False        # nothing after it to say the head stayed
        return all(abs(m.pan_rad - best.pan_rad) <= PAN_STEADY_RAD for m in neighbours)


class OverlayState:
    """One switch and one store for every place the rover's video is shown (the Current state tab and the map's inset)."""

    def __init__(self, enabled: bool = True) -> None:
        self.enabled = bool(enabled)
        self.store = CameraViewStore()
        self.heard = False                # a CameraView has arrived from this robot
        self._listeners: list[Callable[[bool], None]] = []
        self._on_present: list[Callable[[], None]] = []

    def on_change(self, fn: Callable[[bool], None]) -> None:
        self._listeners.append(fn)

    def on_present(self, fn: Callable[[], None]) -> None:
        """`fn` is called when `present()` changes: at the first message, and at `reset`."""
        self._on_present.append(fn)

    def present(self) -> bool:
        """The robot says what it sees: a CameraView has been heard from it. Until then there is nothing the switch
        could show, and the console shows no switch."""
        return self.heard

    def reset(self) -> None:
        """Forget every message, for when another robot answers."""
        self.store = CameraViewStore()
        if self.heard:
            self.heard = False
            for fn in list(self._on_present):
                fn()

    def set_enabled(self, on: bool) -> None:
        on = bool(on)
        if on == self.enabled:
            return
        self.enabled = on
        for fn in list(self._listeners):
            fn(on)

    def add(self, msg: pb.CameraView) -> None:
        self.store.add(msg)
        if not self.heard:
            self.heard = True
            for fn in list(self._on_present):
                fn()

    def applies_to(self, camera_name: str) -> bool:
        return self.enabled and bool(self.store.camera) and camera_name == self.store.camera


# ---- painting ---------------------------------------------------------------------------------------------------
def paint_camera_view(p, box, msg: pb.CameraView, alpha: float = 1.0, compact: bool = False, exact: bool = True,
                      age_s: float = 0.0) -> None:
    """Draws `msg` over the picture that fills `box` (a QRectF, in the painter's coordinates). Everything is scaled from the
    message's picture size, so the overlay follows the widget."""
    from PyQt6.QtCore import QPointF, QRectF, Qt
    from PyQt6.QtGui import QFont, QPainter, QPen, QPolygonF

    from robo.console import theme

    if msg.image_width <= 0 or msg.image_height <= 0 or alpha <= 0:
        return
    sx, sy = box.width() / msg.image_width, box.height() / msg.image_height

    def P(u: float, v: float) -> QPointF:
        return QPointF(box.x() + u * sx, box.y() + v * sy)

    FOOT_C, CLEAR_C, UNKNOWN_C, CORRIDOR_C, STOP_C, MEM_C = "#ff6b3d", theme.OK, "#9aa3b5", theme.WARN, theme.BAD, "#5ad1ff"
    unit = 0.75 if compact else 1.0
    used = msg.used
    p.save()
    p.setClipRect(box)
    p.setOpacity(max(0.0, min(1.0, alpha)) * (1.0 if used else 0.55))
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    pts = band_points(msg)

    # the floor it certifies, lightly shaded: from the floor-end line down to the picture's bottom
    p.setPen(Qt.PenStyle.NoPen)
    for b in pts:
        if b.state in (BAND_CLEAR, BAND_FOOT):
            p.setBrush(theme.qc(FOOT_C if b.state == BAND_FOOT else CLEAR_C, 38))
            top = max(0.0, b.row)
            p.drawRect(QRectF(P(b.u0, top), P(b.u1, msg.image_height)))

    # the corridor: two lines converging up the picture
    left, right = corridor_lines(msg)
    pen = QPen(theme.qc(CORRIDOR_C, 230), 2.0 * unit)
    pen.setCosmetic(True)
    p.setPen(pen)
    p.setBrush(Qt.BrushStyle.NoBrush)
    for line in (left, right):
        if len(line) >= 2:
            p.drawPolyline(QPolygonF([P(u, v) for u, v in line]))

    # the floor-end line
    for u0, v0, u1, v1, state in floor_end_segments(pts):
        pen = QPen(theme.qc(FOOT_C if state == BAND_FOOT else CLEAR_C), (3.0 if state == BAND_FOOT else 2.0) * unit)
        pen.setCosmetic(True)
        p.setPen(pen)
        p.drawLine(P(u0, v0), P(u1, v1))
    for b in pts:
        if b.state == BAND_UNKNOWN:      # no floor model or no floor in view: a grey bar along the picture's bottom
            pen = QPen(theme.qc(UNKNOWN_C), 3.0 * unit)
            pen.setCosmetic(True)
            p.setPen(pen)
            y = msg.image_height - 5
            p.drawLine(P(b.u0 + 1, y), P(b.u1 - 1, y))
        elif b.state in (BAND_CLEAR, BAND_FOOT):
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(theme.qc(FOOT_C if b.state == BAND_FOOT else CLEAR_C))
            r = (2.6 if b.in_corridor else 1.6) * unit
            p.drawEllipse(P(b.u, b.row), r, r)
            if b.bound:
                p.setBrush(Qt.BrushStyle.NoBrush)
                pen = QPen(theme.qc(FOOT_C), 1.5 * unit)
                pen.setCosmetic(True)
                p.setPen(pen)
                p.drawEllipse(P(b.u, b.row), r + 3, r + 3)
    p.setBrush(Qt.BrushStyle.NoBrush)

    font = QFont()
    font.setPixelSize(int(round((10 if compact else 12) * 1.0)))
    font.setBold(True)
    p.setFont(font)

    def label(point: QPointF, text: str, colour: str, align_right: bool = False, below: bool = False) -> None:
        fm = p.fontMetrics()
        w, h = fm.horizontalAdvance(text) + 8, fm.height() + 2
        x = point.x() - (w if align_right else 0)
        y = point.y() + (2 if below else -h - 2)
        rect = QRectF(x, y, w, h)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(theme.qc("#000000", 150))
        p.drawRoundedRect(rect, 3, 3)
        p.setPen(theme.qc(colour))
        p.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)

    # the blind strip's edge and the horizon
    if msg.blind_row > 0:
        pen = QPen(theme.qc(UNKNOWN_C, 200), 1.0)
        pen.setStyle(Qt.PenStyle.DashLine)
        pen.setCosmetic(True)
        p.setPen(pen)
        p.drawLine(P(0, msg.blind_row), P(msg.image_width, msg.blind_row))
        if msg.blind_range_mm > 0 and not compact:
            label(P(0, min(msg.blind_row, msg.image_height - 1)), f"blind strip: nearer than {metres(msg.blind_range_mm)}", UNKNOWN_C)

    # range ticks along the corridor
    if not compact:
        for r, (ul, vl), (ur, vr) in range_ticks(msg):
            pen = QPen(theme.qc(CORRIDOR_C), 1.5)
            pen.setCosmetic(True)
            p.setPen(pen)
            p.drawLine(P(ur, vr), P(ur + 14 / sx, vr))
            label(P(ur + 14 / sx, vr), f"{short_metres(r)} m", CORRIDOR_C, below=False)

    s = msg.stop
    # the stop line across the corridor
    sl = line_points(s.stop_line)
    if sl is not None:
        pen = QPen(theme.qc(STOP_C), 3.0 * unit)
        pen.setCosmetic(True)
        p.setPen(pen)
        p.drawLine(P(sl[0], sl[1]), P(sl[2], sl[3]))
        label(P(min(sl[0], sl[2]), (sl[1] + sl[3]) / 2), f"stop {metres(s.stop_range_mm)}", STOP_C, align_right=True, below=True)
    # remembered feet (the near rule's memory)
    for m in s.remembered:
        ml = line_points(m.line)
        if m.visible and ml is not None:
            pen = QPen(theme.qc(MEM_C), 2.5 * unit)
            pen.setStyle(Qt.PenStyle.DashLine)
            pen.setCosmetic(True)
            p.setPen(pen)
            p.drawLine(P(ml[0], ml[1]), P(ml[2], ml[3]))
            if not compact:
                label(P(min(ml[0], ml[2]), (ml[1] + ml[3]) / 2), f"remembered {metres(m.range_mm)}", MEM_C, align_right=True)
    # the nearest foot in the corridor
    nf = nearest_foot(msg)
    if nf is not None:
        u, v, r = nf
        label(P(u, v), metres(r), FOOT_C if s.foot_trusted else UNKNOWN_C)
        pen = QPen(theme.qc("#ffffff"), 1.5)
        pen.setCosmetic(True)
        p.setPen(pen)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawEllipse(P(u, v), 5 * unit, 5 * unit)

    p.setOpacity(max(0.0, min(1.0, alpha)))
    # the verdict, when the rule is stopping the rover
    if s.stopping and s.verdict and s.verdict_age_ms < STOP_SHOWN_MS:
        text = s.verdict
        fm = p.fontMetrics()
        maxw = box.width() - 16
        if fm.horizontalAdvance(text) + 14 > maxw:
            text = fm.elidedText(text, Qt.TextElideMode.ElideRight, int(maxw - 14))
        w, h = fm.horizontalAdvance(text) + 14, fm.height() + 8
        rect = QRectF(box.x() + 8, box.y() + 8 + (26 if compact else 32), w, h)   # under the camera's name tag
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(theme.qc("#7f1d1d", 215))
        p.drawRoundedRect(rect, 4, 4)
        p.setPen(theme.qc("#ffffff"))
        p.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)
    # what the layer did with the frame, and the floor model
    if not compact:
        bits = []
        if not used:
            bits.append(f"not used: {msg.status}" if msg.status else "not used")
        if msg.floor_model:
            bits.append(msg.floor_model)
        if not exact:
            bits.append(f"{age_s * 1000:.0f} ms from this frame")
        if bits:
            fm = p.fontMetrics()
            text = "  |  ".join(bits)
            w, h = fm.horizontalAdvance(text) + 14, fm.height() + 6
            rect = QRectF(box.right() - 8 - w, box.bottom() - 8 - h, w, h)   # bottom right (the blind strip's label is bottom left)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(theme.qc("#000000", 150))
            p.drawRoundedRect(rect, 4, 4)
            p.setPen(theme.qc(theme.MUTED if used else theme.WARN))
            p.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)
    p.restore()
