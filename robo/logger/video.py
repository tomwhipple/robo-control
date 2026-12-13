"""Camera-side recording: each camera of a robot records itself into the running session.

`python -m robo.logger.video` is what stands beside a camera (docs/recording.md, "Video"). It follows
`<ns>/session/state`: while the logger is recording it opens each camera's MJPEG stream and writes
`video/<robot>-<camera>-<n>.mjpg` (the JPEGs as received, back to back) and `.frames.csv` (one row per frame
with its capture time) into the session directory, and reports the file on
`<ns>/robot/<id>/camera/<name>/video` (`VideoRecording`) so the logger lists it in the manifest. When
recording pauses or the session ends the files are closed; the next segment starts the next file. A stream that
drops is reconnected into the same file, logged, and counted in `VideoRecording.drops`.

More than one logger may publish `session/state` (a console's own beside the lab's service logger): the recorder
follows one, a service logger first, among those recording into a directory on this machine, and keeps following
it while it records; the others' states do not touch its files.

Frames are capped at `--max-fps` (5), recording stops when the disk has under `--min-free-gb` (2) free, and the
files are created at a camera's first frame. Only cameras of simulated robots are recorded unless `--include-real`;
`--real-only` records only those of robots that are not simulated (a real robot's camera stream, stamped with its capture
times: the rover's `rovercam`).

A real robot's camera that numbers its frames (`X-Frame-Seq`, `X-Stream-Id`: the rover's rovercam) is read with
`?from=<seq>&stream=<id>` and every frame is kept, whatever `--max-fps`: from the pre-roll (`--preroll-s`, 5 s) before
the recording began, and after a drop from the last frame held + 1. A jump in `X-Frame-Seq` is a hole: it goes into
`VideoRecording.holes` and is published as a `RecordHole` on `session/hole`. A new `X-Stream-Id` (the camera restarted)
starts a new file. `frames.csv` gives each frame's `seq` and `sensor_boot_ns` (docs/recording.md, "The camera's video
with a gap"). A camera that numbers no frames is read as before.

Lab cameras (the bench cameras, which belong to no robot) are recorded under the robot id `lab`: `--camera NAME=URL`
names one, `--lab-cameras` takes the list in `cameras.json` (the external-cameras window's list, re-read at each new
session), and `--no-robots` records only these. The lab server runs that as a service (docs/recording.md, "Bench
cameras").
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
from typing import Any, Callable

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import record
from robo.mjpeg import boundary_of, capture_ns, parse_parts

FORMAT = "mjpeg-concat"
FRAMES_HEADER = "index,capture_ns,rx_ns,offset,length,seq,sensor_boot_ns\n"
DEFAULT_PREROLL_S = 5.0
PREROLL_ASK_FPS = 30   # a numbered camera is asked back this many frames a second of pre-roll; earlier ones are skipped
REPORT_PERIOD_S = 2.0
DEFAULT_MAX_FPS = 5.0
DEFAULT_MIN_FREE_GB = 2.0
RECONNECT_MAX_S = 10.0
DISK_CHECK_S = 1.0
STATE_STALE_S = 3.0
RECONNECT_S = 1.0  # first retry; doubles up to RECONNECT_MAX_S
READ_TIMEOUT_S = 3.0
POLL_S = 0.1
LAB_ID = "lab"  # the robot id lab cameras are recorded and reported under; no robot may use it


def _safe(s: str) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]", "_", s)


def _log(text: str) -> None:
    print(f"video: {text}", file=sys.stderr, flush=True)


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
                 min_free_bytes: int = int(DEFAULT_MIN_FREE_GB * 1e9), numbered: bool = False,
                 preroll_s: float = DEFAULT_PREROLL_S) -> None:
        """numbered: read the camera with `?from=` and keep every frame when it numbers its frames (a real robot's)."""
        self.bus, self.session_id, self.robot, self.camera, self.url = bus, session_id, robot, camera, url
        self.session_dir = session_dir
        self.n = n
        self._paths(n)
        self.min_interval_ns = int(1e9 / max_fps) if max_fps > 0 else 0
        self.numbered = numbered
        self.camera_stream = 0          # X-Stream-Id of the frames in this file; 0 until a numbered frame comes
        self.last_seq = 0               # the last X-Frame-Seq taken: a reconnect asks from the next one
        self.holes: list[tuple[int, int]] = []
        self._head = True               # nothing of the stream taken yet: frames before the first are not a hole
        self._head_from_ns = time.time_ns() - int(preroll_s * 1e9)
        self._preroll_frames = int(preroll_s * PREROLL_ASK_FPS)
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
        self.drops = 0        # the stream ended or failed after delivering into this file, and was reconnected
        self._lost_at = 0.0   # monotonic time of the last drop, until the stream is back
        self._offset = 0
        self._last_report = 0.0
        self._last_disk = 0.0
        self._thread = threading.Thread(target=self._run, name=f"video {robot}/{camera}", daemon=True)
        self._thread.start()

    def _paths(self, n: int) -> None:
        stem = f"{_safe(self.robot)}-{_safe(self.camera)}-{n}"
        self.rel = f"video/{stem}.mjpg"
        self.frames_rel = f"video/{stem}.frames.csv"

    def _url(self) -> str:
        """The camera's URL; for a numbered camera already read, every frame from the last one held + 1."""
        if not self.camera_stream:
            return self.url
        sep = "&" if "?" in self.url else "?"
        return f"{self.url}{sep}from={self.last_seq + 1}&stream={self.camera_stream}"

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
            _log(f"{self.robot}/{self.camera}: closed {self.rel}: {self.frames} frames, {self.drops} drops")

    def _report(self, active: bool) -> None:
        self._last_report = time.monotonic()
        try:
            self.bus.publish(robo_bus.camera_video_key(self.robot, self.camera), pb.VideoRecording(
                session_id=self.session_id, camera=self.camera, path=self.rel, frames_path=self.frames_rel,
                start_ns=self.start_ns, end_ns=self.end_ns, frames=self.frames, active=active, format=FORMAT,
                timestamp_source=self.source, drops=self.drops, camera_stream=self.camera_stream,
                holes=[pb.SeqRange(from_seq=a, to_seq=b) for a, b in self.holes]))
        except Exception as exc:
            _log_once(self._errors, "report failed", exc)

    def _run(self) -> None:
        delay = RECONNECT_S
        while not self._stop.is_set() and not self.halted:
            got = self.frames
            parts = 0
            again = False
            try:
                self._resp = urllib.request.urlopen(self._url(), timeout=READ_TIMEOUT_S)
                status = self._resp.headers.get("X-From-Status", "")
                if status not in ("", "asked", "future"):
                    _log(f"{self.robot}/{self.camera}: asked from frame {self.last_seq + 1}, the camera starts at "
                         f"{self._resp.headers.get('X-First-Seq', '?')} ({status})")
                boundary = boundary_of(self._resp.headers.get("Content-Type", ""))
                for jpeg, headers, rx in parse_parts(self._resp, boundary, self._stop):
                    parts += 1
                    if self._lost_at:
                        _log(f"{self.robot}/{self.camera}: stream back after {time.monotonic() - self._lost_at:.1f} s,"
                             f" recording on into {self.rel}")
                        self._lost_at = 0.0
                    if self.numbered and "x-frame-seq" in headers:
                        again = self._numbered(jpeg, headers, rx)
                        if again:
                            break
                    else:
                        self._write(jpeg, capture_ns(headers), rx)
                    if self.halted:
                        break
            except Exception as exc:
                if self._stop.is_set():
                    return
                if parts and self._video is not None:
                    # The stream was delivering into the open file and stopped (a relay restart, a network drop):
                    # the file stays open and the reconnect goes on writing it; the drop is logged and reported.
                    self.drops += 1
                    self._lost_at = time.monotonic()
                    _log(f"{self.robot}/{self.camera}: stream dropped after {self.frames} frames in {self.rel}"
                         f" ({exc!r}), reconnecting ({self.drops} drops in this file)")
                    self._report(True)
                else:
                    _log_once(self._errors, f"{self.robot}/{self.camera} {self.url}", exc)
            finally:
                if self._resp is not None:
                    try:
                        self._resp.close()
                    except Exception:
                        pass
                    self._resp = None
            if again:
                continue
            delay = RECONNECT_S if self.frames > got else min(delay * 2, RECONNECT_MAX_S)
            self._stop.wait(delay)

    def _numbered(self, jpeg: bytes, headers: dict[str, str], rx: int) -> bool:
        """A frame of a camera that numbers its frames: kept in seq order, every one; a jump is a hole. True to
        reconnect at once (the first frame, from the newest-only stream, says where to ask from)."""
        try:
            seq, sid = int(headers["x-frame-seq"]), int(headers.get("x-stream-id") or 0)
        except ValueError:
            self._write(jpeg, capture_ns(headers), rx)
            return False
        if not self.camera_stream:
            # The newest frame: ask again from about the pre-roll before the recording began.
            self.camera_stream, self.last_seq = sid, max(0, seq - self._preroll_frames - 1)
            return True
        if sid != self.camera_stream:
            self._new_stream(sid)
        if seq <= self.last_seq:
            return False                                  # one already held
        cap = capture_ns(headers)
        if self._head:
            if cap is not None and cap < self._head_from_ns:
                self.last_seq = seq                       # before the pre-roll: not wanted
                return False
            self._head = False
        elif seq > self.last_seq + 1:
            self._hole(self.last_seq + 1, seq - 1, cap or rx)
        self.last_seq = seq
        try:
            boot = int(headers.get("x-sensor-boot-ns") or 0)
        except ValueError:
            boot = 0
        self._write(jpeg, cap, rx, seq=seq, boot_ns=boot)
        return False

    def _hole(self, a: int, b: int, to_ns: int) -> None:
        """Frames the camera's ring could no longer give: in VideoRecording.holes and a RecordHole on session/hole."""
        self.holes.append((a, b))
        _log(f"{self.robot}/{self.camera}: frames {a} to {b} of stream {self.camera_stream} are lost (hole)")
        try:
            self.bus.publish(robo_bus.session_hole_key(), record.hole(
                robo_bus.robot_key(self.robot, f"camera/{self.camera}"), self.camera_stream, a, b, record.OUT_OF_THE_RING,
                session_id=self.session_id, from_ns=self.end_ns, to_ns=to_ns))
        except Exception as exc:
            _log_once(self._errors, "hole report failed", exc)
        if self._video is not None:
            self._report(True)

    def _new_stream(self, sid: int) -> None:
        """The camera restarted (a new X-Stream-Id): its frames go into a new file, counted from its own first."""
        _log(f"{self.robot}/{self.camera}: the camera restarted (stream {self.camera_stream} -> {sid}) after frame "
             f"{self.last_seq}; a new file follows")
        if self._video is not None:
            for f in (self._video, self._frames):
                try:
                    f.close()
                except OSError:
                    pass
            self._report(False)
            self._video = self._frames = None
            video_dir = self.session_dir / "video"
            self.n = len(list(video_dir.glob(f"{_safe(self.robot)}-{_safe(self.camera)}-*.mjpg"))) + 1
            self._paths(self.n)
            self.frames = self._offset = self.start_ns = self.drops = 0
            self.holes = []
        self.camera_stream, self.last_seq, self._head = sid, 0, False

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

    def _write(self, jpeg: bytes, cap: int | None, rx: int, seq: int = 0, boot_ns: int = 0) -> None:
        if cap is None:
            # No capture time from the camera: recorded at receipt, and the entry says so.
            cap, self.source = rx, "receipt"
        if cap <= self.end_ns or (not seq and cap - self.end_ns < self.min_interval_ns):
            # Frame-rate cap (not for a numbered camera's frames: every one is kept); capture times only go forward
            # (a repeated or reordered frame is dropped).
            return
        if self._disk_low():
            self.halted = True
            print(f"video: {self.robot}/{self.camera}: free disk space below "
                  f"{self.min_free_bytes / 1e9:.1f} GB, recording stopped", file=sys.stderr, flush=True)
            return
        first = self._video is None
        if first:
            self._open()
            _log(f"{self.robot}/{self.camera}: recording {self.rel} in session {self.session_id}")
        self._video.write(jpeg)
        self._video.flush()
        self._frames.write(f"{self.frames},{cap},{rx},{self._offset},{len(jpeg)},{seq or ''},{boot_ns or ''}\n")
        self._frames.flush()
        self._offset += len(jpeg)
        self.frames += 1
        self.start_ns = self.start_ns or cap
        self.end_ns = cap
        if first or time.monotonic() - self._last_report >= REPORT_PERIOD_S:
            self._report(True)


class VideoRecorder:
    """Records the cameras of the robots on the bus (`robots`) and the lab's own cameras (`lab_cameras`: name -> URL,
    or a function returning that, called at each new session) into the logger's running session."""

    def __init__(self, bus: robo_bus.Bus, include_real: bool = False, max_fps: float = DEFAULT_MAX_FPS,
                 min_free_gb: float = DEFAULT_MIN_FREE_GB, robots: bool = True,
                 lab_cameras: dict[str, str] | Callable[[], dict[str, str]] | None = None,
                 real_only: bool = False, preroll_s: float = DEFAULT_PREROLL_S) -> None:
        self.bus = bus
        self.preroll_s = preroll_s
        self._real: set[tuple[str, str]] = set()      # cameras of robots that are not simulated: read with ?from=
        self.include_real = include_real or real_only
        self.real_only = real_only
        self.robots = robots
        self._lab_source = lab_cameras if callable(lab_cameras) else (lambda: dict(lab_cameras or {}))
        self._lab: dict[str, str] = {}
        self.max_fps = max_fps
        self.min_free_bytes = int(min_free_gb * 1e9)
        self._lock = threading.Lock()
        self._cameras: dict[tuple[str, str], str] = {}
        self._states: dict[tuple, tuple[float, pb.SessionState]] = {}  # per logger: when heard, its last state
        self._active: dict[tuple[str, str], CameraRecording] = {}
        self._following: tuple | None = None   # the logger whose session is being recorded
        self._session_id = ""
        self._noted: set[tuple] = set()          # other loggers' sessions already logged as not followed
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
        if not self.robots or not rid or rid == LAB_ID or (not msg.simulated and not self.include_real) \
                or (msg.simulated and self.real_only):
            return
        with self._lock:
            for k in [k for k in self._cameras if k[0] == rid]:
                del self._cameras[k]
                self._real.discard(k)
            for name, url in msg.cameras.items():
                self._cameras[(rid, name)] = url
                if not msg.simulated:
                    self._real.add((rid, name))

    def _on_state(self, key: str, msg: Any) -> None:
        with self._lock:
            self._states[_logger_of(msg)] = (time.monotonic(), msg)

    def _run(self) -> None:
        while not self._stop.wait(POLL_S):
            try:
                self._step()
            except Exception as exc:
                print(f"video: {exc!r}", file=sys.stderr, flush=True)
        self._close_all()

    def _load_lab(self) -> dict[str, str]:
        try:
            return dict(self._lab_source())
        except Exception as exc:
            print(f"video: cannot read the lab cameras: {exc!r}", file=sys.stderr, flush=True)
            return dict(self._lab)

    def _close_all(self) -> None:
        for rec in list(self._active.values()):
            rec.close()
        self._active.clear()

    def _choose(self, states: dict[tuple, pb.SessionState]) -> tuple[tuple, pb.SessionState] | None:
        """The logger to follow: one recording into a directory on this machine (the files must be where the
        session is), a service logger first, else the one already followed, else the first heard."""
        here = [(k, s) for k, s in states.items() if s.recording and s.path and Path(s.path).is_dir()]
        if not here:
            return None
        return max(here, key=lambda c: (c[1].service, c[0] == self._following))

    def _note_others(self, states: dict[tuple, pb.SessionState], chosen: tuple | None) -> None:
        for k, s in states.items():
            if k == chosen or not s.recording or (k, s.session_id) in self._noted:
                continue
            self._noted.add((k, s.session_id))
            why = "not a directory on this machine" if not (s.path and Path(s.path).is_dir()) else \
                "another logger's session is being recorded"
            _log(f"another logger on the bus ({_describe(s)}) records session {s.session_id} into {s.path}:"
                 f" not followed, {why}")

    def _step(self) -> None:
        now = time.monotonic()
        with self._lock:
            for k in [k for k, (t, _) in self._states.items() if now - t >= STATE_STALE_S]:
                del self._states[k]
            states = {k: s for k, (_, s) in self._states.items()}
            cameras = dict(self._cameras)
            real = set(self._real)
        chosen = self._choose(states)
        self._note_others(states, chosen[0] if chosen else None)
        if chosen is None:
            if self._following is not None:
                was = states.get(self._following)
                why = ("its state is over 3 s old" if was is None else
                       "the segment paused" if was.session_id == self._session_id else "the session ended")
                _log(f"stopped recording session {self._session_id}: {why}")
                self._following = None
            self._close_all()
            return
        key, s = chosen
        if (key, s.session_id) != (self._following, self._session_id) or self._following is None:
            if self._following is not None:
                _log(f"stopped recording session {self._session_id}: now following {_describe(s)}")
            self._close_all()
            self._following = key
            if s.session_id != self._session_id:
                self._session_id = s.session_id
                self._lab = self._load_lab()
            _log(f"recording session {s.session_id} of the logger {_describe(s)} into {s.path}")
        session_dir = Path(s.path)
        cameras.update({(LAB_ID, name): url for name, url in self._lab.items()})
        for (rid, name), url in cameras.items():
            if (rid, name) not in self._active:
                n = len(list((session_dir / "video").glob(f"{_safe(rid)}-{_safe(name)}-*.mjpg"))) + 1 \
                    if (session_dir / "video").is_dir() else 1
                self._active[(rid, name)] = CameraRecording(self.bus, s.session_id, session_dir, rid, name, url, n,
                                                        self.max_fps, self.min_free_bytes,
                                                        numbered=(rid, name) in real, preroll_s=self.preroll_s)


def _logger_of(s: pb.SessionState) -> tuple:
    """Which logger a SessionState comes from: its host, pid and sessions directory (a logger too old to send them
    is told by its session's directory)."""
    return (s.host, s.pid, s.sessions_dir or (str(Path(s.path).parent) if s.path else ""))


def _describe(s: pb.SessionState) -> str:
    who = f"{s.host} pid {s.pid}" if (s.host or s.pid) else "of unknown host and pid"
    return f"{who}{', service' if s.service else ''}"


def _camera_arg(text: str) -> tuple[str, str]:
    from robo.console.cameras import parse_camera
    return parse_camera(text)


def parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="python -m robo.logger.video", description=__doc__.split("\n\n")[0])
    ap.add_argument("--include-real", action="store_true", help="also record cameras of robots that are not simulated")
    ap.add_argument("--real-only", action="store_true",
                    help="record the cameras of robots that are not simulated, and none of the simulated ones'")
    ap.add_argument("--camera", action="append", default=[], type=_camera_arg, metavar="NAME=URL",
                    help=f"also record this lab camera (robot id '{LAB_ID}'); repeatable")
    ap.add_argument("--lab-cameras", action="store_true",
                    help="also record the cameras in cameras.json in the settings directory (re-read at each session)")
    ap.add_argument("--no-robots", action="store_true", help="record only lab cameras, not the robots' own")
    ap.add_argument("--max-fps", type=float, default=DEFAULT_MAX_FPS,
                    help="most frames per second recorded per camera (a real robot's camera that numbers its frames: "
                         "every frame, whatever this says)")
    ap.add_argument("--preroll-s", type=float, default=DEFAULT_PREROLL_S,
                    help="a real robot's numbered camera is recorded from about this long before the recording began")
    ap.add_argument("--min-free-gb", type=float, default=DEFAULT_MIN_FREE_GB,
                    help="stop recording when the session's disk has less free space than this")
    return ap


def main(argv: list[str] | None = None) -> int:
    ap = parser()
    args = ap.parse_args(argv)
    fixed = dict(args.camera)

    def lab_cameras() -> dict[str, str]:
        if not args.lab_cameras:
            return fixed
        from robo.console.cameras import load_cameras
        return {**load_cameras(), **fixed}

    if args.no_robots and not (fixed or args.lab_cameras):
        ap.error("--no-robots records nothing without --camera or --lab-cameras")
    if args.no_robots and args.real_only:
        ap.error("--real-only records robots' cameras, which --no-robots leaves out")
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    bus = robo_bus.Bus()
    rec = VideoRecorder(bus, include_real=args.include_real, max_fps=args.max_fps,
                        min_free_gb=args.min_free_gb, robots=not args.no_robots, lab_cameras=lab_cameras,
                        real_only=args.real_only, preroll_s=args.preroll_s)
    rec.start()
    lab = ", ".join(f"{n}={u}" for n, u in lab_cameras().items()) or "none"
    robots = "no" if args.no_robots else "real only" if args.real_only else "simulated and real" \
        if args.include_real else "simulated only"
    print(f"video: ns={robo_bus.namespace()} robots: {robots}; lab cameras: {lab}",
          file=sys.stderr, flush=True)
    stop.wait()
    rec.stop()
    bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
