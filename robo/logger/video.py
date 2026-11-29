"""Camera-side recording: each camera of a robot records itself into the running session.

`python -m robo.logger.video` is what stands beside a camera (docs/recording.md, "Video"). It follows
`<ns>/session/state`: while the logger is recording it opens each camera's MJPEG stream and writes
`video/<robot>-<camera>-<n>.mjpg` (the JPEGs as received, back to back) and `.frames.csv` (one row per frame
with its capture time) into the session directory, and reports the file on
`<ns>/robot/<id>/camera/<name>/video` (`VideoRecording`) so the logger lists it in the manifest. When
recording pauses or the session ends the files are closed; the next segment starts the next file.

Frames are capped at `--max-fps` (5), recording stops when the disk has under `--min-free-gb` (2) free, and the
files are created at a camera's first frame. Only cameras of simulated robots are recorded unless `--include-real`.
"""
from __future__ import annotations

import argparse
import re
import shutil
import signal
import sys
import threading
import time
import urllib.request
from pathlib import Path
from typing import Any

import robo_v1_pb2 as pb
from robo import bus as robo_bus

FORMAT = "mjpeg-concat"
FRAMES_HEADER = "index,capture_ns,rx_ns,offset,length\n"
REPORT_PERIOD_S = 2.0
DEFAULT_MAX_FPS = 5.0
DEFAULT_MIN_FREE_GB = 2.0
RECONNECT_MAX_S = 10.0
DISK_CHECK_S = 1.0
STATE_STALE_S = 3.0
RECONNECT_S = 1.0  # first retry; doubles up to RECONNECT_MAX_S
READ_TIMEOUT_S = 3.0
POLL_S = 0.1


def _safe(s: str) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]", "_", s)


def parse_parts(resp: Any, boundary: str | None, stop: threading.Event):
    """Yield `(jpeg, headers, rx_ns)` for each part of a multipart/x-mixed-replace stream."""
    marker = b"--" + boundary.encode() if boundary else None
    while not stop.is_set():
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
        if not n:
            continue
        data = resp.read(n)
        if len(data) != n:
            raise ConnectionError("stream ended")
        yield data, headers, time.time_ns()


def capture_ns(headers: dict[str, str]) -> int | None:
    """The camera's capture time (UTC ns), from `X-Timestamp-Ns` only; None otherwise.

    A bare `X-Timestamp` (rovercam) is the time it sent the frame, not the capture, so it counts as no stamp."""
    try:
        return int(headers["x-timestamp-ns"])
    except (KeyError, ValueError):
        return None


def _log_once(seen: set[str], what: str, exc: BaseException) -> None:
    kind = f"{what}:{type(exc).__name__}"
    if kind not in seen:
        seen.add(kind)
        print(f"video: {what}: {exc!r} (further errors of this kind are not logged)", file=sys.stderr, flush=True)


class CameraRecording:
    """One camera writing one file pair for one segment of a session.

    The files are created, and the recording reported, at the first frame: a camera that sends nothing leaves
    no empty file and no entry."""

    def __init__(self, bus: robo_bus.Bus, session_id: str, session_dir: Path, robot: str, camera: str,
                 url: str, n: int, max_fps: float = DEFAULT_MAX_FPS,
                 min_free_bytes: int = int(DEFAULT_MIN_FREE_GB * 1e9)) -> None:
        self.bus, self.session_id, self.robot, self.camera, self.url = bus, session_id, robot, camera, url
        self.session_dir = session_dir
        stem = f"{_safe(robot)}-{_safe(camera)}-{n}"
        self.rel = f"video/{stem}.mjpg"
        self.frames_rel = f"video/{stem}.frames.csv"
        self.min_interval_ns = int(1e9 / max_fps) if max_fps > 0 else 0
        self.min_free_bytes = min_free_bytes
        self._video: Any = None
        self._frames: Any = None
        self._stop = threading.Event()
        self._resp: Any = None
        self._errors: set[str] = set()
        self.frames = 0
        self.start_ns = 0
        self.end_ns = 0
        self.source = "camera"
        self.halted = False   # stopped for lack of disk space
        self._offset = 0
        self._last_report = 0.0
        self._last_disk = 0.0
        self._thread = threading.Thread(target=self._run, name=f"video {robot}/{camera}", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        resp = self._resp
        if resp is not None:
            try:
                resp.close()
            except Exception:
                pass
        self._thread.join(timeout=5)
        for f in (self._video, self._frames):
            try:
                if f is not None:
                    f.close()
            except OSError:
                pass
        if self.frames:
            self._report(False)

    def _report(self, active: bool) -> None:
        self._last_report = time.monotonic()
        try:
            self.bus.publish(robo_bus.camera_video_key(self.robot, self.camera), pb.VideoRecording(
                session_id=self.session_id, camera=self.camera, path=self.rel, frames_path=self.frames_rel,
                start_ns=self.start_ns, end_ns=self.end_ns, frames=self.frames, active=active, format=FORMAT,
                timestamp_source=self.source))
        except Exception as exc:
            _log_once(self._errors, "report failed", exc)

    def _run(self) -> None:
        delay = RECONNECT_S
        while not self._stop.is_set() and not self.halted:
            got = self.frames
            try:
                self._resp = urllib.request.urlopen(self.url, timeout=READ_TIMEOUT_S)
                boundary = None
                for part in self._resp.headers.get("Content-Type", "").split(";"):
                    part = part.strip()
                    if part.startswith("boundary="):
                        boundary = part[len("boundary="):].strip('"')
                for jpeg, headers, rx in parse_parts(self._resp, boundary, self._stop):
                    self._write(jpeg, capture_ns(headers), rx)
                    if self.halted:
                        break
            except Exception as exc:
                if self._stop.is_set():
                    return
                _log_once(self._errors, f"{self.robot}/{self.camera} {self.url}", exc)
            finally:
                if self._resp is not None:
                    try:
                        self._resp.close()
                    except Exception:
                        pass
                    self._resp = None
            delay = RECONNECT_S if self.frames > got else min(delay * 2, RECONNECT_MAX_S)
            self._stop.wait(delay)

    def _open(self) -> None:
        (self.session_dir / "video").mkdir(exist_ok=True)
        self._video = open(self.session_dir / self.rel, "wb")
        self._frames = open(self.session_dir / self.frames_rel, "w")
        self._frames.write(FRAMES_HEADER)
        self._frames.flush()

    def _disk_low(self) -> bool:
        now = time.monotonic()
        if self.frames and now - self._last_disk < DISK_CHECK_S:
            return False
        self._last_disk = now
        return shutil.disk_usage(self.session_dir).free < self.min_free_bytes

    def _write(self, jpeg: bytes, cap: int | None, rx: int) -> None:
        if cap is None:
            # No capture time from the camera: recorded at receipt, and the entry says so.
            cap, self.source = rx, "receipt"
        if cap <= self.end_ns or cap - self.end_ns < self.min_interval_ns:
            return  # frame-rate cap; capture times only go forward (a repeated or reordered frame is dropped)
        if self._disk_low():
            self.halted = True
            print(f"video: {self.robot}/{self.camera}: free disk space below "
                  f"{self.min_free_bytes / 1e9:.1f} GB, recording stopped", file=sys.stderr, flush=True)
            return
        first = self._video is None
        if first:
            self._open()
        self._video.write(jpeg)
        self._video.flush()
        self._frames.write(f"{self.frames},{cap},{rx},{self._offset},{len(jpeg)}\n")
        self._frames.flush()
        self._offset += len(jpeg)
        self.frames += 1
        self.start_ns = self.start_ns or cap
        self.end_ns = cap
        if first or time.monotonic() - self._last_report >= REPORT_PERIOD_S:
            self._report(True)


class VideoRecorder:
    def __init__(self, bus: robo_bus.Bus, include_real: bool = False, max_fps: float = DEFAULT_MAX_FPS,
                 min_free_gb: float = DEFAULT_MIN_FREE_GB) -> None:
        self.bus = bus
        self.include_real = include_real
        self.max_fps = max_fps
        self.min_free_bytes = int(min_free_gb * 1e9)
        self._lock = threading.Lock()
        self._cameras: dict[tuple[str, str], str] = {}
        self._state: tuple[float, pb.SessionState] | None = None
        self._active: dict[tuple[str, str], CameraRecording] = {}
        self._session_id = ""
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="video-recorder", daemon=True)

    def start(self) -> None:
        ns = robo_bus.namespace()
        self.bus.subscribe(f"{ns}/robot/*/info", self._on_info)
        self.bus.subscribe(robo_bus.session_key("state"), self._on_state)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=15)

    def _on_info(self, key: str, msg: Any) -> None:
        rid = robo_bus.topic_of(key)[0]
        if not rid or (not msg.simulated and not self.include_real):
            return
        with self._lock:
            for k in [k for k in self._cameras if k[0] == rid]:
                del self._cameras[k]
            for name, url in msg.cameras.items():
                self._cameras[(rid, name)] = url

    def _on_state(self, key: str, msg: Any) -> None:
        with self._lock:
            self._state = (time.monotonic(), msg)

    def _run(self) -> None:
        while not self._stop.wait(POLL_S):
            try:
                self._step()
            except Exception as exc:
                print(f"video: {exc!r}", file=sys.stderr, flush=True)
        self._close_all()

    def _close_all(self) -> None:
        for rec in list(self._active.values()):
            rec.close()
        self._active.clear()

    def _step(self) -> None:
        with self._lock:
            state = self._state
            cameras = dict(self._cameras)
        want = (state is not None and time.monotonic() - state[0] < STATE_STALE_S and state[1].recording
                and bool(state[1].path))
        if not want or state is None:
            self._close_all()
            return
        s = state[1]
        if s.session_id != self._session_id:
            self._close_all()
            self._session_id = s.session_id
        session_dir = Path(s.path)
        if not session_dir.is_dir():
            return
        for (rid, name), url in cameras.items():
            if (rid, name) not in self._active:
                n = len(list((session_dir / "video").glob(f"{_safe(rid)}-{_safe(name)}-*.mjpg"))) + 1 \
                    if (session_dir / "video").is_dir() else 1
                self._active[(rid, name)] = CameraRecording(self.bus, s.session_id, session_dir, rid, name, url, n,
                                                        self.max_fps, self.min_free_bytes)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.logger.video", description=__doc__.split("\n\n")[0])
    ap.add_argument("--include-real", action="store_true", help="also record cameras of robots that are not simulated")
    ap.add_argument("--max-fps", type=float, default=DEFAULT_MAX_FPS, help="most frames per second recorded per camera")
    ap.add_argument("--min-free-gb", type=float, default=DEFAULT_MIN_FREE_GB,
                    help="stop recording when the session's disk has less free space than this")
    args = ap.parse_args(argv)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    bus = robo_bus.Bus()
    rec = VideoRecorder(bus, include_real=args.include_real, max_fps=args.max_fps,
                        min_free_gb=args.min_free_gb)
    rec.start()
    print(f"video: ns={robo_bus.namespace()}", file=sys.stderr, flush=True)
    stop.wait()
    rec.stop()
    bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
