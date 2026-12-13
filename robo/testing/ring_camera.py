"""A fake rovercam for tests: an MJPEG camera that numbers its frames and keeps a ring of them (docs/interfaces.md §6,
"Frame numbers and catching up"; rover-bot README, rovercam).

Every part carries `X-Frame-Seq` (from 1), `X-Stream-Id` (the server's start, microseconds UTC), `X-Timestamp-Ns` (the
exposure, UTC) and `X-Sensor-Boot-Ns` (the same on a boot clock). The ring holds the last `ring_s` seconds of frames.

- `GET /mast.mjpg`: the newest frame each time (a console's read).
- `GET /mast.mjpg?from=<seq>&stream=<id>`: every frame from seq on, in order, out of the ring and then live. The
  response's head has `X-Stream-Id`, `X-Ring-Oldest`, `X-First-Seq` and `X-From-Status` (`asked`, `older-than-ring`,
  `other-stream`, `future`); a reader more than the ring behind jumps to the oldest frame held.

`restart()` is a new stream (seq from 1 again, the ring emptied). The frames are tiny JPEG-shaped byte strings
(`frame_bytes(seq)`), so a test knows each frame by its bytes. Put a GapProxy (robo/testing/gap_proxy.py) in front of
it for a link that goes away.
"""
from __future__ import annotations

import threading
import time
import urllib.parse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

BOUNDARY = "robo-frame"
BOOT0_NS = 3_600_000_000_000


def frame_bytes(seq: int, stream: int = 0) -> bytes:
    """A frame's JPEG: SOI, its stream and seq, EOI (no 0xFF inside, so the markers are the only ones)."""
    return b"\xff\xd8" + f"frame {stream} {seq} ".encode() * 20 + b"\xff\xd9"


class RingCamera:
    def __init__(self, fps: float = 15.0, ring_s: float = 180.0, camera: str = "mast") -> None:
        self.fps, self.ring_s, self.camera = fps, ring_s, camera
        self._cond = threading.Condition()
        self._ring: deque[tuple[int, int, int, bytes]] = deque()     # (seq, capture_ns, boot_ns, jpeg)
        self._seq = 0
        self.stream = time.time_ns() // 1000
        self._stop = threading.Event()
        self.requests: list[str] = []                 # each GET's path and query, in order
        source = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args) -> None:
                pass

            def do_GET(self) -> None:
                u = urllib.parse.urlparse(self.path)
                with source._cond:
                    source.requests.append(self.path)
                if u.path != f"/{source.camera}.mjpg":
                    self.send_error(404)
                    return
                q = urllib.parse.parse_qs(u.query)
                try:
                    start = int(q["from"][0]) if "from" in q else None
                    stream = int(q["stream"][0]) if "stream" in q else None
                except ValueError:
                    self.send_error(400)
                    return
                self.send_response(200)
                self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
                self.send_header("Cache-Control", "no-cache")
                with source._cond:
                    sid = source.stream
                    oldest = source._ring[0][0] if source._ring else source._seq + 1
                    if start is None:
                        nxt, status = None, ""
                    elif stream is not None and stream != sid:
                        nxt, status = oldest, "other-stream"
                    elif start < oldest:
                        nxt, status = oldest, "older-than-ring"
                    elif start > source._seq + 1:
                        nxt, status = source._seq + 1, "future"
                    else:
                        nxt, status = start, "asked"
                self.send_header("X-Stream-Id", str(sid))
                if start is not None:
                    self.send_header("X-Ring-Oldest", str(oldest))
                    self.send_header("X-First-Seq", str(nxt))
                    self.send_header("X-From-Status", status)
                self.end_headers()
                try:
                    if start is None:
                        source._send_newest(self.wfile, sid)
                    else:
                        source._send_from(self.wfile, sid, nxt)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        self.url = f"http://127.0.0.1:{self.port}/{camera}.mjpg"
        self._threads = [threading.Thread(target=self.server.serve_forever, daemon=True, name="ring-cam-http"),
                         threading.Thread(target=self._capture, daemon=True, name="ring-cam-capture")]

    def start(self) -> "RingCamera":
        for t in self._threads:
            t.start()
        return self

    @property
    def newest(self) -> int:
        with self._cond:
            return self._seq

    def frames(self) -> list[tuple[int, int, int, bytes]]:
        """What the ring holds now: (seq, capture_ns, boot_ns, jpeg)."""
        with self._cond:
            return list(self._ring)

    def restart(self) -> None:
        """A new stream: as rovercam restarted."""
        with self._cond:
            self.stream = time.time_ns() // 1000
            self._seq = 0
            self._ring.clear()
            self._cond.notify_all()

    def _capture(self) -> None:
        period = 1.0 / self.fps
        next_t = time.monotonic()
        while not self._stop.is_set():
            now = time.time_ns()
            with self._cond:
                self._seq += 1
                boot = BOOT0_NS + int(time.monotonic() * 1e9)
                self._ring.append((self._seq, now - 20_000_000, boot - 20_000_000, frame_bytes(self._seq, self.stream)))
                while self._ring and self._ring[0][1] < now - self.ring_s * 1e9:
                    self._ring.popleft()
                self._cond.notify_all()
            next_t += period
            self._stop.wait(max(0.0, next_t - time.monotonic()))

    def _part(self, sid: int, f: tuple[int, int, int, bytes]) -> bytes:
        seq, cap, boot, jpeg = f
        return (f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\nX-Frame-Seq: {seq}\r\n"
                f"X-Stream-Id: {sid}\r\nX-Timestamp-Ns: {cap}\r\nX-Sensor-Boot-Ns: {boot}\r\n\r\n").encode() + jpeg + b"\r\n"

    def _send_newest(self, out, sid: int) -> None:
        seen = 0
        while not self._stop.is_set():
            with self._cond:
                self._cond.wait_for(lambda: (self._ring and self._ring[-1][0] != seen) or self._stop.is_set()
                                    or self.stream != sid, 1.0)
                if self.stream != sid:
                    return
                if not self._ring or self._ring[-1][0] == seen:
                    continue
                f = self._ring[-1]
            seen = f[0]
            out.write(self._part(sid, f))
            out.flush()

    def _send_from(self, out, sid: int, nxt: int) -> None:
        while not self._stop.is_set():
            with self._cond:
                self._cond.wait_for(lambda: self._seq >= nxt or self._stop.is_set() or self.stream != sid, 1.0)
                if self.stream != sid:
                    return
                if self._seq < nxt or not self._ring:
                    continue
                oldest = self._ring[0][0]
                nxt = max(nxt, oldest)                 # more than the ring behind: on from the oldest held
                f = self._ring[nxt - oldest]
            out.write(self._part(sid, f))
            out.flush()
            nxt += 1

    def close(self) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        self.server.shutdown()
        self.server.server_close()
