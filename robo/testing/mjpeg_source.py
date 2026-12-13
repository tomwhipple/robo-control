"""A test-only MJPEG-over-HTTP source (multipart/x-mixed-replace) serving generated frames."""
from __future__ import annotations

import io
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable

from PIL import Image, ImageDraw

BOUNDARY = "robo-frame"

Painter = Callable[[ImageDraw.ImageDraw, int, int, int], None]


def test_pattern(name: str) -> Painter:
    bars = [(192, 192, 192), (192, 192, 0), (0, 192, 192), (0, 192, 0), (192, 0, 192), (192, 0, 0), (0, 0, 192)]

    def paint(d: ImageDraw.ImageDraw, w: int, h: int, n: int) -> None:
        bw = w // len(bars)
        for i, c in enumerate(bars):
            d.rectangle([i * bw, 0, (i + 1) * bw, int(h * 0.66)], fill=c)
        d.rectangle([0, int(h * 0.66), w, h], fill=(24, 24, 28))
        x = (n * 6) % w
        d.rectangle([x, int(h * 0.7), x + 40, int(h * 0.78)], fill=(240, 240, 240))
        d.text((16, int(h * 0.84)), f"{name}  frame {n}  {time.strftime('%H:%M:%S')}", fill=(230, 230, 230))

    return paint


class MjpegSource:
    """Serves frames from paint(draw, w, h, frame_no) at `fps` on 127.0.0.1:<port>/stream."""

    def __init__(self, paint: Painter, port: int = 0, fps: float = 15.0, size: tuple[int, int] = (640, 480),
                 quality: int = 80, stamps: bool = True, capture_lag_s: float = 0.0, path: str = "") -> None:
        """`stamps=False` sends no X-Timestamp headers, as the bench camera relay (tools/cam_relay.py) does.
        `capture_lag_s` puts the capture time (X-Timestamp-Ns) that much before the frame's X-Timestamp, as the rover's
        rovercam does: its X-Timestamp is when the frame reached it, its X-Timestamp-Ns the exposure.
        `path` (e.g. a unique one): the stream is served, and counted in `connections`, only there (the URL's path); any
        other path gets a 404 and is noted in `strays`. For a test that counts its readers: the port is one the kernel
        handed out before, and a client of that earlier server, still retrying, is not a reader of this one."""
        self.paint, self.fps, self.size, self.quality = paint, fps, size, quality
        self.capture_lag_s = capture_lag_s
        self.path = path
        self.strays: list[str] = []
        self._frame: bytes = b""
        self._cond = threading.Condition()
        self._n = 0
        self._stop = threading.Event()
        self._cuts = 0       # cut() drops every connection open at the time; clients may connect again
        self.connections = 0
        source = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args) -> None:
                pass

            def do_GET(self) -> None:
                if source.path and urllib.parse.urlsplit(self.path).path != source.path:
                    with source._cond:
                        source.strays.append(f"GET {self.path[:80]} ({self.headers.get('User-Agent', 'no User-Agent')})")
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                seen = -1
                with source._cond:
                    cuts = source._cuts
                    source.connections += 1
                try:
                    while not source._stop.is_set() and source._cuts == cuts:
                        with source._cond:
                            source._cond.wait_for(lambda: source._n != seen or source._stop.is_set()
                                                  or source._cuts != cuts, 1.0)
                            frame, seen, t = source._frame, source._n, source._t
                        if not frame or source._cuts != cuts:
                            continue
                        cap = int((t - source.capture_lag_s) * 1e9)
                        stamp = f"X-Timestamp: {t:.6f}\r\nX-Timestamp-Ns: {cap}\r\n" if stamps else ""
                        self.wfile.write(
                            f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(frame)}\r\n"
                            f"{stamp}\r\n".encode())
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self._t = 0.0
        self.server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        self.url = f"http://127.0.0.1:{self.port}{path or '/stream'}"
        self._threads = [threading.Thread(target=self.server.serve_forever, daemon=True, name="mjpeg-http"),
                         threading.Thread(target=self._render, daemon=True, name="mjpeg-render")]

    def start(self) -> "MjpegSource":
        for t in self._threads:
            t.start()
        return self

    def _render(self) -> None:
        img = Image.new("RGB", self.size)
        draw = ImageDraw.Draw(img)
        buf = io.BytesIO()
        n = 0
        period = 1.0 / self.fps
        next_t = time.monotonic()
        while not self._stop.is_set():
            n += 1
            self.paint(draw, self.size[0], self.size[1], n)
            buf.seek(0)
            buf.truncate()
            img.save(buf, "JPEG", quality=self.quality)
            with self._cond:
                self._frame, self._n, self._t = buf.getvalue(), n, time.time()
                self._cond.notify_all()
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))

    def cut(self) -> None:
        """Drop the connections open now, as a camera relay that restarts does; the source keeps serving."""
        with self._cond:
            self._cuts += 1
            self._cond.notify_all()

    def close(self) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        self.server.shutdown()
        self.server.server_close()


class JpegListSource:
    """Serves the given JPEGs one after another, round and round, at `fps` on 127.0.0.1:<port>/stream, each stamped
    `X-Timestamp-Ns` with the time it is sent (or no stamp, as the bench relay). `sent` maps each stamp (or, without
    stamps, nothing) to the index of the JPEG it went with, so a test knows which frame a time belongs to."""

    def __init__(self, jpegs: list[bytes], fps: float = 10.0, stamps: bool = True, path: str = "") -> None:
        """`path`: as for MjpegSource, the stream is served and counted only there; any other path is a 404 in `strays`."""
        self.jpegs, self.fps, self.stamps = jpegs, fps, stamps
        self.path = path
        self.strays: list[str] = []
        self.sent: dict[int, int] = {}
        self.clients = 0
        self.connections = 0
        self._stop = threading.Event()
        self._lock = threading.Lock()
        source = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args) -> None:
                pass

            def do_GET(self) -> None:
                if source.path and urllib.parse.urlsplit(self.path).path != source.path:
                    with source._lock:
                        source.strays.append(f"GET {self.path[:80]} ({self.headers.get('User-Agent', 'no User-Agent')})")
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
                self.end_headers()
                with source._lock:
                    source.clients += 1
                    source.connections += 1
                n = 0
                try:
                    while not source._stop.is_set():
                        i = n % len(source.jpegs)
                        t = time.time_ns()
                        with source._lock:
                            source.sent[t] = i
                        stamp = f"X-Timestamp-Ns: {t}\r\n" if source.stamps else ""
                        frame = source.jpegs[i]
                        self.wfile.write(f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(frame)}\r\n"
                                         f"{stamp}\r\n".encode() + frame + b"\r\n")
                        self.wfile.flush()
                        n += 1
                        source._stop.wait(1.0 / source.fps)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    with source._lock:
                        source.clients -= 1

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.daemon_threads = True
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}{path or '/stream'}"
        threading.Thread(target=self.server.serve_forever, daemon=True, name="jpeg-list-http").start()

    def close(self) -> None:
        self._stop.set()
        self.server.shutdown()
        self.server.server_close()


if __name__ == "__main__":
    src = MjpegSource(test_pattern("test")).start()
    print(src.url, flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        src.close()
