"""Tag detection and pose solving for one lab camera (OpenCV; runs under the vision interpreter).

    python -m robo.lab.vision --worker                         the tag service's worker (below)
    python -m robo.lab.vision FRAME.jpg [--camera emeet] [--layout tags.json] [--annotate out.jpg]
                                                               one frame: what it sees, as JSON

The method (docs/lab-tags.md): AprilTag 36h11 detection with OpenCV's aruco module, the biped's detector settings
(its tools/vision/tagdefs.py). The camera is fixed, so its pose in the lab frame comes from the reference tags'
corners averaged over the last frames that showed them, and is kept while a robot hides them. Each robot's pose
comes from its own tags' corners: one tag by planar PnP (IPPE), choosing between its two solutions by fit and
then by the robot being upright; several tags jointly. Everything is in metres; the published heading is the
robot's x axis on the floor, from lab x, counter-clockwise.

Worker protocol (stdin/stdout, one process per camera): the first stdin line is the configuration
(`robo.lab.worker_config`), answered by `{"ready": true, ...}`. Then each frame is a JSON line
`{"t_ns": <frame time>, "len": <n>}` followed by n bytes of JPEG, answered by one JSON line (`Tracker.process`).
A line `{"config": {...}}` replaces the configuration (no answer).
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import sys
import time
from typing import Any

from robo.lab import reexec_with_cv2

if __name__ == "__main__":
    reexec_with_cv2("robo.lab.vision")

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from robo.lab import geometry as g  # noqa: E402

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
REFINE = {"none": cv2.aruco.CORNER_REFINE_NONE, "subpix": cv2.aruco.CORNER_REFINE_SUBPIX,
          "contour": cv2.aruco.CORNER_REFINE_CONTOUR, "apriltag": cv2.aruco.CORNER_REFINE_APRILTAG}
CLOSE_FIT = (2.0, 0.5)     # a second solution within 2x + 0.5 px of the best fits as well
AMBIGUOUS_TILT_DEG = 15.0  # ... and if the two also tilt alike, being upright cannot tell them apart


def _params(refinement: str) -> cv2.aruco.DetectorParameters:
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = REFINE[refinement]
    # The biped's settings (tools/vision/tagdefs.py), measured there on synthetic renders down to 16 px tags.
    p.minMarkerPerimeterRate = 0.02
    p.adaptiveThreshWinSizeMax = 63
    p.adaptiveThreshWinSizeStep = 6
    p.errorCorrectionRate = 0.6
    p.perspectiveRemovePixelPerCell = 8
    p.perspectiveRemoveIgnoredMarginPerCell = 0.2
    return p


class Detector:
    """AprilTag 36h11 detection. `corner_refinement` "apriltag-roi" (the default) finds the tags without
    refinement over the whole frame, then refines each one's corners by the AprilTag method in a window around
    it: the corners of "apriltag" (the most accurate of OpenCV's methods on the synthetic tests) without its cost,
    about 100 ms per 720p frame whether or not a tag is in it."""

    def __init__(self, det: dict[str, Any] | None = None) -> None:
        det = det or {}
        self.refinement = det.get("corner_refinement", "apriltag-roi")
        self.upscale = int(det.get("upscale", 1))
        roi = self.refinement == "apriltag-roi"
        self.find = cv2.aruco.ArucoDetector(DICT, _params("none" if roi else self.refinement))
        self.refiner = cv2.aruco.ArucoDetector(DICT, _params("apriltag")) if roi else None

    def __call__(self, gray: np.ndarray) -> dict[int, np.ndarray]:
        """{id: 4x2 corners in detector order}, in pixels of `gray`."""
        if gray.ndim == 3:
            gray = cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
        img = gray
        if self.upscale != 1:
            img = cv2.resize(gray, None, fx=self.upscale, fy=self.upscale, interpolation=cv2.INTER_CUBIC)
        corners, ids, _ = self.find.detectMarkers(img)
        out: dict[int, np.ndarray] = {}
        if ids is None:
            return out
        for c, i in zip(corners, ids.ravel()):
            out[int(i)] = c.reshape(4, 2).astype(np.float64) / self.upscale
        if self.refiner is not None:
            for i, c in list(out.items()):
                out[i] = self._refined(gray, i, c)
        return out

    def _refined(self, gray: np.ndarray, tag_id: int, c: np.ndarray) -> np.ndarray:
        assert self.refiner is not None
        h, w = gray.shape[:2]
        lo, hi = c.min(axis=0), c.max(axis=0)
        pad = max(16.0, 0.5 * float(np.max(hi - lo)))
        x0, y0 = int(max(0, lo[0] - pad)), int(max(0, lo[1] - pad))
        x1, y1 = int(min(w, hi[0] + pad + 1)), int(min(h, hi[1] + pad + 1))
        crop = np.ascontiguousarray(gray[y0:y1, x0:x1])
        corners, ids, _ = self.refiner.detectMarkers(crop)
        if ids is not None:
            for rc, i in zip(corners, ids.ravel()):
                r = rc.reshape(4, 2).astype(np.float64) + [x0, y0]
                if int(i) == tag_id and float(np.abs(r - c).max()) < 0.25 * pad + 3:
                    return r
        return c   # the window did not find it again: keep the unrefined corners


def make_detector(det: dict[str, Any] | None = None) -> Detector:
    return Detector(det)


def detect(gray: np.ndarray, detector: Detector | None = None) -> dict[int, np.ndarray]:
    """{id: 4x2 corners in detector order}, in pixels of `gray`."""
    return (detector or Detector())(gray)


def edge_px(c: np.ndarray) -> float:
    return float(np.mean(np.linalg.norm(c - np.roll(c, -1, axis=0), axis=1)))


def nominal_matrix(w: int, h: int, diagonal_fov_deg: float) -> np.ndarray:
    f = 0.5 * math.hypot(w, h) / math.tan(math.radians(diagonal_fov_deg) / 2)
    return np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1.0]])


def camera_model(cfg: dict[str, Any], w: int, h: int) -> tuple[np.ndarray, np.ndarray, bool, str]:
    """(K, distortion, calibrated, note) for frames of w x h: the calibration file's, scaled when the stream has
    the same aspect at another size; else nominal, from the camera's diagonal field of view."""
    cal = cfg.get("calibration")
    if cal:
        cw, ch = cal["image_size"]
        K = np.array(cal["K"], dtype=float)
        dist = np.array(cal.get("dist", [0, 0, 0, 0, 0]), dtype=float)
        if (cw, ch) == (w, h):
            return K, dist, True, f"calibrated ({cal.get('method', '?')})"
        if abs(cw / ch - w / h) < 1e-3:
            s = w / cw
            K = K.copy()
            K[:2] *= s
            return K, dist, True, f"calibrated ({cal.get('method', '?')}) at {cw}x{ch}, scaled to {w}x{h}"
        note = f"calibration is for {cw}x{ch}, frames are {w}x{h}: nominal intrinsics"
    else:
        note = "no calibration: nominal intrinsics"
    fov = float(cfg.get("nominal", {}).get("diagonal_fov_deg", 90.0))
    return nominal_matrix(w, h, fov), np.zeros(5), False, note


def _T(rvec: np.ndarray, tvec: np.ndarray) -> np.ndarray:
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(3, 1))
    return g.from_rt(R, np.asarray(tvec, dtype=float).ravel())


def reprojection_rms(obj: np.ndarray, img: np.ndarray, T_cam_obj: np.ndarray, K: np.ndarray,
                     dist: np.ndarray) -> float:
    rvec, _ = cv2.Rodrigues(T_cam_obj[:3, :3])
    proj, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), rvec, T_cam_obj[:3, 3].reshape(3, 1), K, dist)
    return float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img.reshape(-1, 2)) ** 2, axis=1))))


def square_solutions(corners: np.ndarray, size_m: float, K: np.ndarray,
                     dist: np.ndarray) -> list[tuple[np.ndarray, float]]:
    """Both planar-PnP solutions for one square tag: [(T_cam_tag, rms px)], best first."""
    obj = g.square_corners(size_m)
    n, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, corners.reshape(-1, 1, 2), K, dist,
                                             flags=cv2.SOLVEPNP_IPPE_SQUARE)
    out = []
    for r, t in zip(rvecs[:n], tvecs[:n]):
        T = _T(r, t)
        out.append((T, reprojection_rms(obj, corners, T, K, dist)))
    return sorted(out, key=lambda s: s[1])


def refine(obj: np.ndarray, img: np.ndarray, T0: np.ndarray, K: np.ndarray,
           dist: np.ndarray) -> tuple[np.ndarray, float]:
    rvec, _ = cv2.Rodrigues(T0[:3, :3])
    tvec = T0[:3, 3].reshape(3, 1).copy()
    ok, rvec, tvec = cv2.solvePnP(obj.reshape(-1, 1, 3), img.reshape(-1, 1, 2), K, dist, rvec, tvec,
                                  useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
    T = _T(rvec, tvec) if ok else T0
    return T, reprojection_rms(obj, img, T, K, dist)


def _tags(section: dict[str, Any]) -> dict[int, dict[str, Any]]:
    return {int(k): v for k, v in section.get("tags", {}).items() if not str(k).startswith("_")}


class Tracker:
    """One fixed camera: detections, the camera's pose in the lab frame, and each robot's pose, frame by frame."""

    def __init__(self, cfg: dict[str, Any]) -> None:
        self.cfg = cfg
        layout = cfg["layout"]
        self.det = dict(layout.get("detector", {}))
        self.detector = make_detector(self.det)
        self.min_px = float(self.det.get("min_tag_px", 12.0))
        self.max_rms = float(self.det.get("max_tag_rms_px", 4.0))
        self.hold_ns = int(float(self.det.get("reference_hold_s", 60.0)) * 1e9)
        self.moved_px = float(self.det.get("reference_moved_px", 4.0))
        self.reference = _tags(layout.get("reference", {}))
        self.robots = {rid: _tags(r) for rid, r in layout.get("robots", {}).items() if not rid.startswith("_")}
        self.role: dict[int, str] = {i: "reference" for i in self.reference}
        for rid, tags in self.robots.items():
            for i in tags:
                self.role[i] = f"robot:{rid}"
        self.history: collections.deque[dict[int, np.ndarray]] = collections.deque(
            maxlen=int(self.det.get("reference_window", 30)))
        self.size: tuple[int, int] | None = None
        self.K = np.eye(3)
        self.dist = np.zeros(5)
        self.calibrated = False
        self.camera_note = ""
        self.T_cam_lab: np.ndarray | None = None
        self.reference_ids: list[int] = []
        self.reference_rms = 0.0
        self.reference_ns = 0
        self.last_detections: dict[int, np.ndarray] = {}

    # --- the camera in the lab frame -------------------------------------------------------------------------

    def _reference_mean(self) -> dict[int, np.ndarray]:
        acc: dict[int, list[np.ndarray]] = {}
        for obs in self.history:
            for i, c in obs.items():
                acc.setdefault(i, []).append(c)
        return {i: np.mean(cs, axis=0) for i, cs in acc.items()}

    def _update_reference(self, seen: dict[int, np.ndarray], t_ns: int) -> None:
        if not seen:
            return
        mean = self._reference_mean()
        if any(i in mean and float(np.abs(c - mean[i]).max()) > self.moved_px for i, c in seen.items()):
            self.history.clear()   # the camera (or a reference tag) moved: start averaging again
        self.history.append(seen)
        self.reference_ns = t_ns
        self._solve_camera(self._reference_mean())

    def _solve_camera(self, mean: dict[int, np.ndarray]) -> None:
        ids = sorted(mean)
        poses = {i: g.tag_entry_pose(self.reference[i]) for i in ids}
        sizes = {i: float(self.reference[i]["size"]) * g.MM for i in ids}
        obj = np.concatenate([g.transform(poses[i], g.square_corners(sizes[i])) for i in ids])
        img = np.concatenate([mean[i] for i in ids])
        first = max(ids, key=lambda i: edge_px(mean[i]))
        best: tuple[np.ndarray, float] | None = None
        for T_cam_tag, rms in square_solutions(mean[first], sizes[first], self.K, self.dist):
            T = T_cam_tag @ g.inv(poses[first])
            T, rms = refine(obj, img, T, self.K, self.dist) if len(ids) > 1 else (T, rms)
            if best is None or rms < best[1]:
                best = (T, rms)
        if best is not None:
            self.T_cam_lab, self.reference_rms, self.reference_ids = best[0], best[1], ids

    # --- robots ----------------------------------------------------------------------------------------------

    def _robot_pose(self, rid: str, seen: dict[int, np.ndarray], T_lab_cam: np.ndarray) -> dict[str, Any] | None:
        mounts = self.robots[rid]
        ids = sorted(seen)
        T_robot_tag = {i: g.tag_entry_pose(mounts[i]) for i in ids}
        sizes = {i: float(mounts[i]["size"]) * g.MM for i in ids}
        obj = np.concatenate([g.transform(T_robot_tag[i], g.square_corners(sizes[i])) for i in ids])
        img = np.concatenate([seen[i] for i in ids])
        cands: list[tuple[np.ndarray, float]] = []
        for i in ids:
            for T_cam_tag, rms in square_solutions(seen[i], sizes[i], self.K, self.dist):
                T_cam_robot = T_cam_tag @ g.inv(T_robot_tag[i])
                cands.append(refine(obj, img, T_cam_robot, self.K, self.dist) if len(ids) > 1 else (T_cam_robot, rms))
        if not cands:
            return None
        scored = sorted(((T_lab_cam @ T, rms) for T, rms in cands), key=lambda s: s[1])
        best, ambiguous = scored[0], False
        rivals = [s for s in scored[1:] if s[1] <= CLOSE_FIT[0] * best[1] + CLOSE_FIT[1]
                  and np.linalg.norm(s[0][:3, :3] - best[0][:3, :3]) > 1e-3]
        if rivals:
            # Fits alike: a robot stands upright on the floor, so take the solution that leans least.
            pick = min([best, *rivals], key=lambda s: g.tilt_deg(s[0][:3, :3]))
            other = [s for s in [best, *rivals] if s is not pick]
            ambiguous = len(ids) == 1 and any(
                abs(g.tilt_deg(o[0][:3, :3]) - g.tilt_deg(pick[0][:3, :3])) < AMBIGUOUS_TILT_DEG for o in other)
            best = pick
        T, rms = best
        if rms > self.max_rms:
            return {"rejected_rms_px": rms, "tag_ids": ids}
        R = T[:3, :3]
        return {"xyz_m": [float(v) for v in T[:3, 3]], "q": list(g.quaternion(R)), "yaw_deg": g.yaw_deg(R),
                "tilt_deg": g.tilt_deg(R), "tag_ids": ids, "rms_px": rms, "ambiguous": bool(ambiguous)}

    # --- a frame ---------------------------------------------------------------------------------------------

    def process(self, gray: np.ndarray, t_ns: int) -> dict[str, Any]:
        t0 = time.perf_counter()
        h, w = gray.shape[:2]
        if self.size != (w, h):
            self.size = (w, h)
            self.K, self.dist, self.calibrated, self.camera_note = camera_model(self.cfg, w, h)
            self.history.clear()
            self.T_cam_lab = None
        dets = self.last_detections = self.detector(gray)
        tags, usable = [], {}
        for i, c in sorted(dets.items()):
            e = edge_px(c)
            ctr = c.mean(axis=0)
            tags.append({"id": i, "role": self.role.get(i, "unknown"), "cx": float(ctr[0]), "cy": float(ctr[1]),
                         "size_px": e})
            if e >= self.min_px:
                usable[i] = c
        self._update_reference({i: c for i, c in usable.items() if i in self.reference}, t_ns)
        located = self.T_cam_lab is not None and t_ns - self.reference_ns <= self.hold_ns
        out: dict[str, Any] = {"size": [w, h], "tags": tags, "calibrated": self.calibrated,
                               "camera_note": self.camera_note, "located": located, "robots": {}}
        if located:
            assert self.T_cam_lab is not None
            T_lab_cam = g.inv(self.T_cam_lab)
            out.update(camera_xyz_m=[float(v) for v in T_lab_cam[:3, 3]], reference_ids=self.reference_ids,
                       reference_rms_px=self.reference_rms, reference_age_s=(t_ns - self.reference_ns) / 1e9)
            for rid, mounts in self.robots.items():
                seen = {i: usable[i] for i in mounts if i in usable}
                pose = self._robot_pose(rid, seen, T_lab_cam) if seen else None
                if pose is not None and "rejected_rms_px" in pose:
                    out.setdefault("rejected", {})[rid] = pose   # its tags fit no pose within max_tag_rms_px
                elif pose is not None:
                    out["robots"][rid] = pose
        out["ms"] = (time.perf_counter() - t0) * 1e3
        return out


def decode(jpeg: bytes) -> np.ndarray | None:
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)


def worker(stdin: Any = None, stdout: Any = None) -> int:
    stdin = stdin or sys.stdin.buffer
    stdout = stdout or sys.stdout
    cv2.setNumThreads(2)
    first = stdin.readline()
    if not first:
        return 0
    tracker = Tracker(json.loads(first))
    stdout.write(json.dumps({"ready": True, "cv2": cv2.__version__}) + "\n")
    stdout.flush()
    while True:
        line = stdin.readline()
        if not line:
            return 0
        msg = json.loads(line)
        if "config" in msg:
            tracker = Tracker(msg["config"])
            continue
        data = stdin.read(int(msg["len"]))
        gray = decode(data) if len(data) == int(msg["len"]) else None
        out = tracker.process(gray, int(msg["t_ns"])) if gray is not None else {"error": "undecodable frame"}
        out["t_ns"] = int(msg["t_ns"])
        stdout.write(json.dumps(out) + "\n")
        stdout.flush()


def annotate(img: np.ndarray, tracker: Tracker, out: dict[str, Any]) -> np.ndarray:
    """The frame with each tag outlined and labelled, and each robot's axes (x red, y green) drawn."""
    vis = img.copy() if img.ndim == 3 else cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    for c in tracker.last_detections.values():
        cv2.polylines(vis, [c.astype(np.int32)], True, (0, 255, 0), 2)
    for t in out["tags"]:
        cv2.putText(vis, f"{t['id']} {t['role']}", (int(t["cx"]) + 8, int(t["cy"]) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    if tracker.T_cam_lab is not None:
        rvec, _ = cv2.Rodrigues(tracker.T_cam_lab[:3, :3])
        cv2.drawFrameAxes(vis, tracker.K, tracker.dist, rvec, tracker.T_cam_lab[:3, 3], 0.1, 2)
        for rid, p in out["robots"].items():
            T_lab_robot = g.from_rt(np.eye(3), p["xyz_m"])
            w, x, y, z = p["q"]
            T_lab_robot[:3, :3] = np.array([
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            T = tracker.T_cam_lab @ T_lab_robot
            r, _ = cv2.Rodrigues(T[:3, :3])
            cv2.drawFrameAxes(vis, tracker.K, tracker.dist, r, T[:3, 3], 0.08, 2)
            cv2.putText(vis, f"{rid} ({p['xyz_m'][0]:+.3f}, {p['xyz_m'][1]:+.3f}) m {p['yaw_deg']:+.1f} deg",
                        (10, 30 + 28 * list(out["robots"]).index(rid)), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (0, 0, 255), 2)
    return vis


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.lab.vision", description=__doc__.split("\n\n")[0])
    ap.add_argument("--worker", action="store_true", help="run as the tag service's worker (stdin/stdout)")
    ap.add_argument("frames", nargs="*", help="JPEG/PNG frames to look at, in order (one camera)")
    ap.add_argument("--camera", default="emeet", help="lab camera name: its calibration and nominal field of view")
    ap.add_argument("--layout", help="a tags layout file to use instead of lab/tags.json + the lab's measurements")
    ap.add_argument("--annotate", help="write the last frame, annotated, here")
    args = ap.parse_args(argv)
    if args.worker:
        return worker()
    from pathlib import Path

    from robo.lab import load_layout, worker_config
    layout = load_layout(Path(args.layout), override=Path("/nonexistent")) if args.layout else load_layout()
    tracker = Tracker(worker_config(args.camera, layout))
    img = None
    out: dict[str, Any] = {}
    for n, path in enumerate(args.frames):
        img = cv2.imread(path)
        if img is None:
            sys.exit(f"cannot read {path}")
        out = tracker.process(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), n * 100_000_000)
        print(json.dumps({"frame": path, **out}))
    if args.annotate and img is not None:
        cv2.imwrite(args.annotate, annotate(img, tracker, out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
