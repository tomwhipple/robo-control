"""Camera-side recording: each camera of a robot records itself into the running session.

`python -m robo.logger.video` is what stands beside a camera (docs/recording.md, "Video"). It follows
`<ns>/session/state`: while the logger is recording it opens each camera's MJPEG stream and writes
`video/<robot>-<camera>-<n>.mjpg` (the JPEGs as received, back to back) and `.frames.csv` (one row per frame
with its capture time) into the session directory, and reports the file on
`<ns>/robot/<id>/camera/<name>/video` (`VideoRecording`) so the logger lists it in the manifest. When
recording pauses or the session ends the files are closed; the next segment starts the next file.

Only cameras of simulated robots are recorded unless `--include-real`.
"""
from __future__ import annotations

import argparse
import re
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
STATE_STALE_S = 3.0
RECONNECT_S = 1.0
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
    """The camera's capture time (UTC ns) from X-Timestamp-Ns, or X-Timestamp (s); None if it sent neither."""
    try:
        return int(headers["x-timestamp-ns"])
    except (KeyError, ValueError):
        pass
    try:
        return int(float(headers["x-timestamp"]) * 1e9)
    except (KeyError, ValueError):
        return None


class CameraRecording:
    """One camera writing one file pair for one segment of a session."""

    def __init__(self, bus: robo_bus.Bus, session_id: str, session_dir: Path, robot: str, camera: str,
                 url: str, n: int) -> None:
        self.bus, self.session_id, self.robot, self.camera, self.url = bus, session_id, robot, camera, url
        stem = f"{_safe(robot)}-{_safe(camera)}-{n}"
        self.rel = f"video/{stem}.mjpg"
        self.frames_rel = f"video/{stem}.frames.csv"
        (session_dir / "video").mkdir(exist_ok=True)
        self._video = open(session_dir / self.rel, "wb")
        self._frames = open(session_dir / self.frames_rel, "w")
        self._frames.write(FRAMES_HEADER)
        self._frames.flush()
        self._stop = threading.Event()
        self._resp: Any = None
        self.frames = 0
        self.start_ns = 0
        self.end_ns = 0
        self.source = "camera"
        self._offset = 0
        self._last_report = 0.0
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
                f.close()
            except OSError:
                pass
        self._report(False)

    def _report(self, active: bool) -> None:
        self._last_report = time.monotonic()
        try:
            self.bus.publish(robo_bus.camera_video_key(self.robot, self.camera), pb.VideoRecording(
                session_id=self.session_id, camera=self.camera, path=self.rel, frames_path=self.frames_rel,
                start_ns=self.start_ns, end_ns=self.end_ns, frames=self.frames, active=active, format=FORMAT,
                timestamp_source=self.source))
        except Exception as exc:
            print(f"video: report failed: {exc!r}", file=sys.stderr, flush=True)

    def _run(self) -> None:
        self._report(True)
        while not self._stop.is_set():
            try:
                self._resp = urllib.request.urlopen(self.url, timeout=READ_TIMEOUT_S)
                boundary = None
                for part in self._resp.headers.get("Content-Type", "").split(";"):
                    part = part.strip()
                    if part.startswith("boundary="):
                        boundary = part[len("boundary="):].strip('"')
                for jpeg, headers, rx in parse_parts(self._resp, boundary, self._stop):
                    self._write(jpeg, capture_ns(headers), rx)
            except Exception:
                if self._stop.is_set():
                    return
            finally:
                if self._resp is not None:
                    try:
                        self._resp.close()
                    except Exception:
                        pass
                    self._resp = None
            self._stop.wait(RECONNECT_S)

    def _write(self, jpeg: bytes, cap: int | None, rx: int) -> None:
        if cap is None:
            # A camera that sends no capture time is recorded at receipt, and the entry says so.
            cap, self.source = rx, "receipt"
        if cap <= self.end_ns:
            return  # capture times only go forward; a repeated or reordered frame is dropped
        self._video.write(jpeg)
        self._video.flush()
        self._frames.write(f"{self.frames},{cap},{rx},{self._offset},{len(jpeg)}\n")
        self._frames.flush()
        self._offset += len(jpeg)
        self.frames += 1
        self.start_ns = self.start_ns or cap
        self.end_ns = cap
        if time.monotonic() - self._last_report >= REPORT_PERIOD_S:
            self._report(True)


class VideoRecorder:
    def __init__(self, bus: robo_bus.Bus, include_real: bool = False) -> None:
        self.bus = bus
        self.include_real = include_real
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
                self._active[(rid, name)] = CameraRecording(self.bus, s.session_id, session_dir, rid, name, url, n)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.logger.video", description=__doc__.split("\n\n")[0])
    ap.add_argument("--include-real", action="store_true", help="also record cameras of robots that are not simulated")
    args = ap.parse_args(argv)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    bus = robo_bus.Bus()
    rec = VideoRecorder(bus, include_real=args.include_real)
    rec.start()
    print(f"video: ns={robo_bus.namespace()}", file=sys.stderr, flush=True)
    stop.wait()
    rec.stop()
    bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
