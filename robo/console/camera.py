"""Camera streams: an MJPEG-over-HTTP reader on a worker thread, and the widget that shows a stream."""
from __future__ import annotations

import threading
import time
import urllib.request

from PyQt6.QtCore import QObject, QRectF, Qt, pyqtSignal
from PyQt6.QtGui import QFont, QImage, QPainter
from PyQt6.QtWidgets import QSizePolicy, QWidget

from robo.console import theme

RECONNECT_S = 1.0
READ_TIMEOUT_S = 3.0


class MjpegReader(QObject):
    """Reads multipart/x-mixed-replace JPEG frames, decodes them off the GUI thread, reconnects forever.

    `frame(QImage, capture_time, rx_time)`: wall-clock seconds; capture_time comes from the part's
    X-Timestamp header when the camera sends one, else it equals rx_time.
    """

    frame = pyqtSignal(QImage, float, float)
    # The next `frame`'s exposure start (UTC seconds, the part's X-Timestamp-Ns), 0 when the camera does not say; emitted just
    # before that frame, from the same thread, so a queued receiver gets them in that order.
    exposure = pyqtSignal(float)
    status = pyqtSignal(str)

    def __init__(self, url: str, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.url = url
        self._stop = threading.Event()
        self._resp = None
        self._thread = threading.Thread(target=self._run, name=f"mjpeg {url}", daemon=True)
        self.frames = 0

    def start(self) -> "MjpegReader":
        self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        resp = self._resp
        if resp is not None:
            try:
                resp.close()
            except Exception:
                pass

    def _emit_status(self, text: str) -> None:
        try:
            self.status.emit(text)
        except RuntimeError:
            self._stop.set()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._emit_status("connecting")
                self._resp = urllib.request.urlopen(self.url, timeout=READ_TIMEOUT_S)
                ctype = self._resp.headers.get("Content-Type", "")
                boundary = None
                for part in ctype.split(";"):
                    part = part.strip()
                    if part.startswith("boundary="):
                        boundary = part[len("boundary="):].strip('"')
                self._emit_status("live")
                self._read_parts(self._resp, boundary)
            except Exception as err:
                if self._stop.is_set():
                    return
                self._emit_status(f"no signal ({self._kind(err)}), retrying")
            finally:
                if self._resp is not None:
                    try:
                        self._resp.close()
                    except Exception:
                        pass
                    self._resp = None
            self._stop.wait(RECONNECT_S)

    @staticmethod
    def _kind(err: Exception) -> str:
        """What went wrong, in a word: a refused connection says there is no camera service at that address."""
        cause = getattr(err, "reason", err)
        if isinstance(cause, ConnectionRefusedError):
            return "connection refused"
        return type(err).__name__

    def _read_parts(self, resp, boundary: str | None) -> None:
        marker = b"--" + boundary.encode() if boundary else None
        while not self._stop.is_set():
            line = resp.readline()
            if not line:
                raise ConnectionError("stream ended")
            if marker is not None and not line.startswith(marker):
                continue
            headers: dict[str, str] = {}
            while True:
                h = resp.readline()
                if not h:
                    raise ConnectionError("stream ended")
                h = h.strip()
                if not h:
                    break
                k, _, v = h.decode("latin-1").partition(":")
                headers[k.strip().lower()] = v.strip()
            n = int(headers.get("content-length", "0") or 0)
            data = resp.read(n) if n else self._read_until_eoi(resp)
            rx = time.time()
            try:
                cap = float(headers["x-timestamp"])
            except (KeyError, ValueError):
                cap = rx
            img = QImage.fromData(data, "JPEG")
            if img.isNull():
                continue
            self.frames += 1
            try:
                exposure = int(headers["x-timestamp-ns"]) / 1e9
            except (KeyError, ValueError):
                exposure = 0.0
            try:
                self.exposure.emit(exposure)
                self.frame.emit(img, cap, rx)
            except RuntimeError:
                return

    @staticmethod
    def _read_until_eoi(resp) -> bytes:
        buf = bytearray()
        while True:
            chunk = resp.read(4096)
            if not chunk:
                raise ConnectionError("stream ended")
            buf += chunk
            end = buf.find(b"\xff\xd9")
            if end >= 0:
                return bytes(buf[: end + 2])


class CameraView(QWidget):
    """One stream, letterboxed, with name, frame age and an optional overlay line.

    A view either reads a stream (`set_url`) or shows another view's (`mirror`), so a second place that shows a camera
    costs no second connection to it. `frame_shown` and `status_changed` pass on what this view receives."""

    frame_shown = pyqtSignal(QImage, float)
    status_changed = pyqtSignal(str)

    def __init__(self, name: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.name = name
        self.image: QImage | None = None
        self.capture_t = 0.0
        self.status = "no stream"
        self.reason = ""        # why there is no picture, when the window can know (camera_why.py)
        self.overlay = ""
        self.overlay_colour = theme.TEXT
        self.compact = False
        self.align_top = False
        self.reader: MjpegReader | None = None
        self.url = ""
        self.source: CameraView | None = None
        # What the robot believes it sees, drawn over this video (camera_overlay.py); None: nothing to draw
        self.overlay_state = None
        # The range sensor's zones, drawn over this video (tof.TofState); None: nothing to draw
        self.tof_state = None
        self.exposure_t: float | None = None      # the shown frame's exposure start (UTC s), when the stream says
        self._next_exposure = 0.0
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(160, 120)

    def set_url(self, url: str) -> None:
        if url == self.url:
            return
        if self.reader:
            self.reader.close()
            self.reader.deleteLater()
        self.url = url
        self.image = None
        self.reader = MjpegReader(url, self)
        self.reader.exposure.connect(self._on_exposure)
        self.reader.frame.connect(self._on_frame)
        self.reader.status.connect(self._on_status)
        self.reader.start()

    def close_stream(self) -> None:
        if self.reader:
            self.reader.close()

    def mirror(self, source: "CameraView | None") -> None:
        """Show what `source` shows, frame for frame, without a stream of this view's own (None: show nothing)."""
        if source is self.source:
            return
        if self.source is not None:
            self.source.frame_shown.disconnect(self._on_shown)
            self.source.status_changed.disconnect(self._on_status)
        self.source = source
        self.name = source.name if source is not None else self.name
        self.image = source.image if source is not None else None
        self.capture_t = source.capture_t if source is not None else 0.0
        self.status = source.status if source is not None else "no stream"
        if source is not None:
            source.frame_shown.connect(self._on_shown)
            source.status_changed.connect(self._on_status)
        self.update()

    def _on_exposure(self, t: float) -> None:
        self._next_exposure = t

    def _on_frame(self, img: QImage, cap: float, _rx: float) -> None:
        self.exposure_t, self._next_exposure = (self._next_exposure or None), 0.0
        self._on_shown(img, cap)
        self.frame_shown.emit(img, cap)

    def _on_shown(self, img: QImage, cap: float) -> None:
        self.image, self.capture_t = img, cap
        if self.isVisible():
            self.update()

    def _on_status(self, text: str) -> None:
        self.status = text
        if text != "live":
            self.image = None
        self.update()
        self.status_changed.emit(text)

    def age_s(self) -> float | None:
        return None if self.image is None else max(0.0, time.time() - self.capture_t)

    def set_reason(self, text: str) -> None:
        """Why there is no picture (shown under the status while there is none)."""
        if text != self.reason:
            self.reason = text
            self.update()

    def set_overlay(self, text: str, colour: str) -> None:
        if (text, colour) != (self.overlay, self.overlay_colour):
            self.overlay, self.overlay_colour = text, colour
            self.update()

    def paintEvent(self, _ev) -> None:
        p = QPainter(self)
        r = QRectF(self.rect())
        p.fillRect(r, theme.qc("#0b0c0f"))
        f = QFont()
        box = r
        if self.image is not None:
            iw, ih = self.image.width(), self.image.height()
            s = min(r.width() / iw, r.height() / ih)
            y = r.y() if self.align_top else r.y() + (r.height() - ih * s) / 2
            box = QRectF(r.x() + (r.width() - iw * s) / 2, y, iw * s, ih * s)
            p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, not self.compact)
            p.drawImage(box, self.image)
            self._paint_tof(p, box)
            self._paint_rover_view(p, box)
        else:
            f.setPixelSize(13)
            p.setFont(f)
            p.setPen(theme.qc(theme.MUTED))
            lines = f"{self.name}\n{self.status}" + (f"\n{self.reason}" if self.reason else "")
            flags = Qt.AlignmentFlag.AlignCenter.value | Qt.TextFlag.TextWordWrap.value
            p.drawText(r.adjusted(8, 0, -8, 0), flags, lines)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        f.setPixelSize(11 if self.compact else 12)
        f.setBold(True)
        p.setFont(f)
        self._tag(p, box.x() + 8, box.y() + 8, self.name.upper(), theme.TEXT, left=True)
        age = self.age_s()
        if age is not None:
            colour = theme.OK if age < 0.3 else theme.WARN if age < 1.5 else theme.BAD
            text = f"{age * 1000:.0f} ms" if age < 10 else f"{age:.0f} s"
            self._tag(p, box.right() - 8, box.y() + 8, f"age {text}", colour, left=False)
        if self.overlay:
            f.setPixelSize(14 if not self.compact else 11)
            p.setFont(f)
            h = p.fontMetrics().height() + 6
            self._tag(p, box.x() + 8, box.bottom() - 8 - h, self.overlay, self.overlay_colour, left=True)

    def _paint_tof(self, p: QPainter, box: QRectF) -> None:
        """The range sensor's zones (tof.py): only over the camera it sits beside, only when switched on, and only a
        frame young enough. It is the newest frame, not one matched to this picture: both ride the head, so a pan does
        not misplace the zones."""
        state = self.tof_state
        if state is None or not state.applies_to(self.name):
            return
        frame = state.store.fresh()
        if frame is not None and box.height() > 0:
            from robo.console import tof
            tof.paint_zones(p, box, frame, state.mount(), state.lens(box.width() / box.height()), self.compact)

    def _paint_rover_view(self, p: QPainter, box: QRectF) -> None:
        """What the robot believes it sees, over the frame it describes (camera_overlay.py): only over this camera, only when
        switched on, and only a message that matches the frame on the screen."""
        state = self.overlay_state
        if state is None or not state.applies_to(self.name):
            return
        src = self.source if self.source is not None else self
        t, approx = src.exposure_t, False
        if t is None and src.capture_t:
            t, approx = src.capture_t, True       # no exposure time in the stream: the arrival time, never an exact match
        pick = state.store.pick(t, approx)
        if pick is not None:
            from robo.console import camera_overlay
            camera_overlay.paint_camera_view(p, box, pick.msg, pick.alpha, self.compact, pick.exact, pick.age_s)

    @staticmethod
    def _tag(p: QPainter, x: float, y: float, text: str, colour: str, left: bool) -> None:
        fm = p.fontMetrics()
        w, h = fm.horizontalAdvance(text) + 14, fm.height() + 6
        rect = QRectF(x if left else x - w, y, w, h)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(theme.qc("#000000", 150))
        p.drawRoundedRect(rect, 4, 4)
        p.setPen(theme.qc(colour))
        p.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)
