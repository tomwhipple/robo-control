"""The tag service: each robot's pose relative to the lab's reference tags, from the lab cameras, on the bus.

    python -m robo.lab.tags --lab-cameras                 the cameras in cameras.json (the lab server's unit)
    python -m robo.lab.tags --camera emeet=http://HOST:8647/emeet --always

It follows `<ns>/session/state` as the bench recorder does (robo/logger/video.py): while the logger records, it
reads each lab camera's MJPEG stream, hands frames to a vision worker (`robo.lab.vision --worker`, under the
interpreter that has OpenCV, `robo.lab.vision_python`), and publishes what the worker found:

- `<ns>/lab/pose/<robot>` (`LabPose`): the robot's pose in the lab frame, per processed frame that showed its tags;
- `<ns>/lab/camera/<camera>/tags` (`LabTags`): every processed frame, what tags it showed and where the camera is.

Each message's source time is the frame's: the camera's capture time when the stream carries one
(`X-Timestamp-Ns`), else its receipt here. When the session pauses or ends it lets go of the cameras, as the
recorder does, so the relay can close them; `--always` reads them all the time instead. It never publishes a
command. Frames that arrive while the worker is busy are skipped (counted in `LabTags.skipped`); `--max-fps`
caps the rate. docs/lab-tags.md.
"""
from __future__ import annotations

import argparse
import json
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import lab
from robo.mjpeg import frames as mjpeg_frames

STATE_STALE_S = 3.0
POLL_S = 0.1
RECONNECT_S = 1.0
RECONNECT_MAX_S = 10.0
WORKER_START_S = 60.0
DEFAULT_MAX_FPS = 5.0


def _log(text: str) -> None:
    print(f"lab-tags: {text}", file=sys.stderr, flush=True)


class VisionWorker:
    """`python -m robo.lab.vision --worker` under the vision interpreter: one frame in, one JSON result out."""

    def __init__(self, python: str, config: dict[str, Any]) -> None:
        self.proc = subprocess.Popen([python, "-m", "robo.lab.vision", "--worker"], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, cwd=str(lab.REPO), env=lab.vision_env())
        self._send(json.dumps(config).encode() + b"\n")
        ready = self._readline(WORKER_START_S)
        if not ready.get("ready"):
            self.close()
            raise RuntimeError(f"vision worker did not start: {ready}")
        self.cv2_version = ready.get("cv2", "")

    def _send(self, data: bytes) -> None:
        assert self.proc.stdin is not None
        self.proc.stdin.write(data)
        self.proc.stdin.flush()

    def _readline(self, timeout_s: float) -> dict[str, Any]:
        assert self.proc.stdout is not None
        box: list[bytes] = []
        t = threading.Thread(target=lambda: box.append(self.proc.stdout.readline()), daemon=True)  # type: ignore
        t.start()
        t.join(timeout_s)
        if not box or not box[0]:
            raise RuntimeError("vision worker stopped answering" if not box else "vision worker exited")
        return json.loads(box[0])

    def process(self, jpeg: bytes, t_ns: int, timeout_s: float = 10.0) -> dict[str, Any]:
        self._send(json.dumps({"t_ns": t_ns, "len": len(jpeg)}).encode() + b"\n" + jpeg)
        return self._readline(timeout_s)

    def configure(self, config: dict[str, Any]) -> None:
        self._send(json.dumps({"config": config}).encode() + b"\n")

    def close(self) -> None:
        try:
            if self.proc.stdin:
                self.proc.stdin.close()
            self.proc.wait(timeout=5)
        except Exception:
            self.proc.kill()


def tags_message(camera: str, r: dict[str, Any], source: str, skipped: int) -> pb.LabTags:
    m = pb.LabTags(camera=camera, located=bool(r.get("located")), calibrated=bool(r.get("calibrated")),
                   width=r["size"][0], height=r["size"][1], process_ms=float(r.get("ms", 0.0)), skipped=skipped,
                   timestamp_source=source, reference_rms_px=float(r.get("reference_rms_px", 0.0)))
    for t in r.get("tags", []):
        m.tags.add(id=t["id"], role=t["role"], cx_px=t["cx"], cy_px=t["cy"], size_px=t["size_px"])
    if r.get("located"):
        m.camera_x_m, m.camera_y_m, m.camera_z_m = r["camera_xyz_m"]
    return m


def pose_message(camera: str, robot: str, p: dict[str, Any], r: dict[str, Any], source: str) -> pb.LabPose:
    x, y, z = p["xyz_m"]
    qw, qx, qy, qz = p["q"]
    return pb.LabPose(robot_id=robot, camera=camera, x_m=x, y_m=y, z_m=z, qw=qw, qx=qx, qy=qy, qz=qz,
                      yaw_deg=p["yaw_deg"], tag_ids=p["tag_ids"], rms_px=p["rms_px"], ambiguous=p["ambiguous"],
                      reference_ids=r.get("reference_ids", []), reference_age_s=r.get("reference_age_s", 0.0),
                      calibrated=bool(r.get("calibrated")), timestamp_source=source)


class CameraTagger:
    """One lab camera: a reader thread keeps the newest frame; a processing thread hands it to the worker and
    publishes the result. The worker outlives the reading, so the camera's reference fix survives a pause."""

    def __init__(self, bus: robo_bus.Bus, camera: str, url: str, worker: Callable[[], VisionWorker],
                 max_fps: float = DEFAULT_MAX_FPS) -> None:
        self.bus, self.camera, self.url = bus, camera, url
        self._make_worker = worker
        self._worker: VisionWorker | None = None
        self.min_interval_ns = int(1e9 / max_fps) if max_fps > 0 else 0
        self._cv = threading.Condition()
        self._latest: tuple[bytes, int, str] | None = None
        self._received = 0
        self._taken = 0
        self._read_stop = threading.Event()
        self._stop = threading.Event()
        self._errors: set[str] = set()
        self.processed = 0
        self.published_poses = 0
        self._reader: threading.Thread | None = None
        self._proc = threading.Thread(target=self._process_loop, name=f"tags {camera}", daemon=True)
        self._proc.start()

    def _log_once(self, what: str, exc: BaseException | str) -> None:
        kind = f"{what}:{type(exc).__name__ if isinstance(exc, BaseException) else exc}"
        if kind not in self._errors:
            self._errors.add(kind)
            _log(f"{self.camera}: {what}: {exc!r} (further errors of this kind are not logged)")

    # --- reading ---------------------------------------------------------------------------------------------

    def start_reading(self) -> None:
        if self._reader is not None:
            return
        self._read_stop = threading.Event()
        self._reader = threading.Thread(target=self._read_loop, args=(self._read_stop,),
                                        name=f"tags-read {self.camera}", daemon=True)
        self._reader.start()

    def stop_reading(self) -> None:
        """Let go of the stream (at its next frame, or its read timeout) and drop the frame not yet processed."""
        if self._reader is None:
            return
        self._read_stop.set()
        self._reader.join(timeout=5)
        self._reader = None
        with self._cv:
            self._latest = None

    @property
    def reading(self) -> bool:
        return self._reader is not None

    def _read_loop(self, stop: threading.Event) -> None:
        delay = RECONNECT_S
        last_t = 0
        while not stop.is_set():
            got = self._received
            try:
                for jpeg, cap, rx in mjpeg_frames(self.url, stop):
                    t, source = (cap, "camera") if cap is not None else (rx, "receipt")
                    if t <= last_t:
                        continue   # frame times only go forward
                    last_t = t
                    with self._cv:
                        self._latest = (jpeg, t, source)
                        self._received += 1
                        self._cv.notify_all()
            except Exception as exc:
                if stop.is_set():
                    return
                self._log_once(self.url, exc)
            delay = RECONNECT_S if self._received > got else min(delay * 2, RECONNECT_MAX_S)
            stop.wait(delay)

    # --- processing ------------------------------------------------------------------------------------------

    def _process_loop(self) -> None:
        last_t = 0
        retry_at = 0.0
        while not self._stop.is_set():
            with self._cv:
                def due() -> bool:
                    return self._latest is not None and self._latest[1] > last_t \
                        and self._latest[1] - last_t >= self.min_interval_ns
                self._cv.wait_for(lambda: self._stop.is_set() or due(), 0.5)
                if self._stop.is_set() or not due() or self._latest is None:
                    continue
                jpeg, t, source = self._latest
                skipped = max(0, self._received - self._taken - 1)
                self._taken = self._received
            last_t = t
            if self._worker is None:
                if time.monotonic() < retry_at:
                    continue
                try:
                    self._worker = self._make_worker()
                    _log(f"{self.camera}: vision worker up (OpenCV {self._worker.cv2_version})")
                except Exception as exc:
                    self._log_once("vision worker", exc)
                    retry_at = time.monotonic() + 10
                    continue
            try:
                r = self._worker.process(jpeg, t)
            except Exception as exc:
                self._log_once("vision worker failed", exc)
                self._worker.close()
                self._worker = None
                continue
            if "error" in r:
                self._log_once("frame", str(r["error"]))
                continue
            self._publish(r, t, source, skipped)

    def _publish(self, r: dict[str, Any], t: int, source: str, skipped: int) -> None:
        self.processed += 1
        key = robo_bus.lab_tags_key(self.camera)
        m = tags_message(self.camera, r, source, skipped)
        m.header.CopyFrom(self.bus.header(key))
        m.header.source_time_ns = t
        self.bus.publish(key, m)
        for robot, p in r.get("robots", {}).items():
            key = robo_bus.lab_pose_key(robot)
            pm = pose_message(self.camera, robot, p, r, source)
            pm.header.CopyFrom(self.bus.header(key))
            pm.header.source_time_ns = t
            self.bus.publish(key, pm)
            self.published_poses += 1

    def configure(self, config: dict[str, Any]) -> None:
        if self._worker is not None:
            try:
                self._worker.configure(config)
            except Exception as exc:
                self._log_once("vision worker", exc)

    def close(self) -> None:
        self.stop_reading()
        self._stop.set()
        with self._cv:
            self._cv.notify_all()
        self._proc.join(timeout=15)
        if self._worker is not None:
            self._worker.close()


class TagService:
    """Reads the lab cameras while the logger records (or always) and publishes the robots' lab poses."""

    def __init__(self, bus: robo_bus.Bus, cameras: dict[str, str] | Callable[[], dict[str, str]],
                 python: str, always: bool = False, max_fps: float = DEFAULT_MAX_FPS,
                 layout: Callable[[], dict[str, Any]] = lab.load_layout) -> None:
        self.bus = bus
        self._cameras_source = cameras if callable(cameras) else (lambda: dict(cameras))
        self.python = python
        self.always = always
        self.max_fps = max_fps
        self._layout_source = layout
        self._lock = threading.Lock()
        self._state: tuple[float, pb.SessionState] | None = None
        self._session_id: str | None = None
        self._taggers: dict[str, CameraTagger] = {}
        self._configs: dict[str, str] = {}
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="lab-tags", daemon=True)

    def start(self) -> None:
        self.bus.subscribe(robo_bus.session_key("state"), self._on_state)
        self._refresh()
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=20)
        for t in self._taggers.values():
            t.close()
        self._taggers.clear()

    def _on_state(self, key: str, msg: Any) -> None:
        with self._lock:
            self._state = (time.monotonic(), msg)

    def _config(self, camera: str, layout: dict[str, Any]) -> dict[str, Any]:
        return lab.worker_config(camera, layout)

    def _refresh(self) -> None:
        """Re-read cameras.json, the tag layout and the calibrations; start, stop or reconfigure taggers."""
        try:
            cameras = dict(self._cameras_source())
            layout = self._layout_source()
        except Exception as exc:
            _log(f"cannot read the configuration: {exc!r}")
            return
        for name in [n for n in self._taggers if n not in cameras or self._taggers[n].url != cameras[n]]:
            self._taggers.pop(name).close()
            self._configs.pop(name, None)
        for name, url in cameras.items():
            cfg = self._config(name, layout)
            text = json.dumps(cfg, sort_keys=True)
            if name not in self._taggers:
                self._taggers[name] = CameraTagger(self.bus, name, url,
                                                   lambda cfg=cfg: VisionWorker(self.python, cfg), self.max_fps)
            elif self._configs.get(name) != text:
                self._taggers[name].configure(cfg)
                self._taggers[name]._make_worker = lambda cfg=cfg: VisionWorker(self.python, cfg)
            self._configs[name] = text

    def _run(self) -> None:
        while not self._stop.wait(POLL_S):
            try:
                self._step()
            except Exception as exc:
                _log(repr(exc))

    def _step(self) -> None:
        with self._lock:
            state = self._state
        recording = (state is not None and time.monotonic() - state[0] < STATE_STALE_S and state[1].recording)
        want = self.always or recording
        if recording and state is not None and state[1].session_id != self._session_id:
            self._session_id = state[1].session_id
            self._refresh()   # cameras, layout and calibrations are re-read at each new session
        for t in self._taggers.values():
            if want and not t.reading:
                t.start_reading()
            elif not want and t.reading:
                t.stop_reading()


def parser() -> argparse.ArgumentParser:
    from robo.console.cameras import parse_camera
    ap = argparse.ArgumentParser(prog="python -m robo.lab.tags", description=__doc__.split("\n\n")[0])
    ap.add_argument("--camera", action="append", default=[], type=parse_camera, metavar="NAME=URL",
                    help="a lab camera to read (repeatable)")
    ap.add_argument("--lab-cameras", action="store_true",
                    help="also the cameras in cameras.json in the settings directory (re-read at each session)")
    ap.add_argument("--always", action="store_true", help="read the cameras all the time, not only while recording")
    ap.add_argument("--max-fps", type=float, default=DEFAULT_MAX_FPS, help="most frames processed per second per camera")
    ap.add_argument("--layout", type=Path, help="a tags layout file instead of lab/tags.json + the lab's measurements")
    return ap


def main(argv: list[str] | None = None) -> int:
    ap = parser()
    args = ap.parse_args(argv)
    fixed = dict(args.camera)
    if not (fixed or args.lab_cameras):
        ap.error("no cameras: give --camera NAME=URL or --lab-cameras")

    def cameras() -> dict[str, str]:
        if not args.lab_cameras:
            return fixed
        from robo.console.cameras import load_cameras
        return {**load_cameras(), **fixed}

    def layout() -> dict[str, Any]:
        return lab.load_layout(args.layout, override=Path("/nonexistent")) if args.layout else lab.load_layout()

    python = lab.vision_python()
    if python is None:
        _log("no Python with OpenCV (cv2.aruco) found: set ROBO_VISION_PYTHON (docs/lab-tags.md)")
        return 2
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    bus = robo_bus.Bus()
    svc = TagService(bus, cameras, python, always=args.always, max_fps=args.max_fps, layout=layout)
    svc.start()
    cams = ", ".join(f"{n}={u}" for n, u in cameras().items()) or "none"
    _log(f"ns={robo_bus.namespace()} vision={python} cameras: {cams} "
         f"({'always' if args.always else 'while the logger records'})")
    stop.wait()
    svc.stop()
    bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
