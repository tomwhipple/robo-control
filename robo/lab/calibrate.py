"""A lab camera's intrinsics: focal length, principal point and lens distortion (OpenCV).

    python -m robo.lab.calibrate --camera emeet                 hold the printed ChArUco board in front of it
    python -m robo.lab.calibrate --camera emeet --frames a.jpg b.jpg ...   the same from saved frames
    python -m robo.lab.calibrate --camera emeet --mjpg SESSION/video/lab-emeet-1.mjpg
    python -m robo.lab.calibrate --camera emeet --from-reference           focal length only, from the reference tags

The result goes to `<settings>/lab-cameras/<camera>.json` (`--out` elsewhere), which the tag service reads at its
next session. Runs under the vision interpreter (re-executes itself there from robo-control's venv).

**ChArUco** (the method to use): the board from `python -m robo.lab.sheet` (page "camera calibration"), flat on
stiff card. Live from the camera's relay URL it keeps a view about every second when the board has moved since the
views it has, until `--views` (20). Move the board through the whole picture, near and far, tilted up to about
45 degrees each way, including the corners of the frame, where the lens distorts most. The printed scale does not
matter for the intrinsics (only the board's proportions do). Prints the RMS reprojection error: under 0.5 px is
good, over 1 px means blurred or bad views.

**From the reference tags**: no board needed, but only the focal length (square pixels, principal point at the
centre, no distortion) from the plane of at least two reference tags whose centres are measured in the lab
frame, spread across the picture; averaged over `--views` frames. Coarser; use it until the board is shown.
"""
from __future__ import annotations

import argparse
import datetime
import json
import math
import sys
import threading
import time
from pathlib import Path
from typing import Any, Iterable, Iterator

from robo.lab import reexec_with_cv2

if __name__ == "__main__":
    reexec_with_cv2("robo.lab.calibrate")

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from robo import mjpeg  # noqa: E402
from robo.lab import calibration_path, geometry as g, load_layout  # noqa: E402
from robo.lab.synth import charuco_board  # noqa: E402
from robo.lab.vision import decode, detect, make_detector  # noqa: E402

MIN_CORNERS = 8          # ChArUco corners a view needs
MOVED_PX = 0.06          # a new view: the board's centre moved this fraction of the image width, or
SCALE_CHANGE = 0.2       # its apparent size changed this much, from every view kept so far


def board_from_layout(layout: dict[str, Any]) -> cv2.aruco.CharucoBoard:
    b = layout["calibration_board"]
    return charuco_board(b["squares"], b["square"] * g.MM, b["marker"] * g.MM, b["first_id"])


def charuco_view(gray: np.ndarray, detector: cv2.aruco.CharucoDetector,
                 board: cv2.aruco.CharucoBoard) -> tuple[np.ndarray, np.ndarray] | None:
    """(object points, image points) of the board's chessboard corners seen in one frame, or None."""
    ch_corners, ch_ids, _, _ = detector.detectBoard(gray)
    if ch_ids is None or len(ch_ids) < MIN_CORNERS:
        return None
    obj, img = board.matchImagePoints(ch_corners, ch_ids)
    if obj is None or len(obj) < MIN_CORNERS:
        return None
    return obj.reshape(-1, 3).astype(np.float32), img.reshape(-1, 2).astype(np.float32)


def is_new(img: np.ndarray, kept: list[np.ndarray], width: int) -> bool:
    c = img.mean(axis=0)
    s = float(np.sqrt(np.prod(img.max(axis=0) - img.min(axis=0)) + 1e-9))
    for k in kept:
        ks = float(np.sqrt(np.prod(k.max(axis=0) - k.min(axis=0)) + 1e-9))
        if np.linalg.norm(c - k.mean(axis=0)) < MOVED_PX * width and abs(s / ks - 1) < SCALE_CHANGE:
            return False
    return True


def charuco_calibrate(frames: Iterable[np.ndarray], board: cv2.aruco.CharucoBoard, views: int,
                      every_s: float = 0.0, verbose: bool = True) -> dict[str, Any]:
    detector = cv2.aruco.CharucoDetector(board)
    objs: list[np.ndarray] = []
    imgs: list[np.ndarray] = []
    size: tuple[int, int] | None = None
    last = 0.0
    for gray in frames:
        if size is None:
            size = (gray.shape[1], gray.shape[0])
        if (gray.shape[1], gray.shape[0]) != size:
            raise ValueError("frames of different sizes")
        if every_s and time.monotonic() - last < every_s:
            continue
        view = charuco_view(gray, detector, board)
        if view is None or not is_new(view[1], imgs, size[0]):
            continue
        last = time.monotonic()
        objs.append(view[0])
        imgs.append(view[1])
        if verbose:
            print(f"view {len(objs)}/{views}: {len(view[0])} corners", file=sys.stderr, flush=True)
        if len(objs) >= views:
            break
    if size is None or len(objs) < 4:
        raise ValueError(f"only {len(objs)} usable views of the board (need at least 4, {views} asked)")
    rms, K, dist, _, _ = cv2.calibrateCamera(objs, imgs, size, None, None, flags=cv2.CALIB_FIX_K3)
    return {"image_size": list(size), "K": K.tolist(), "dist": dist.ravel().tolist(), "rms_px": float(rms),
            "views": len(objs), "method": "charuco"}


def focal_from_plane(H: np.ndarray, cx: float, cy: float) -> float | None:
    """f (px) of a camera with square pixels and principal point (cx, cy) from a plane-to-image homography: the
    plane's two axes must map to perpendicular rays of equal length (Zhang). None when the view is too frontal."""
    T = np.array([[1, 0, -cx], [0, 1, -cy], [0, 0, 1.0]])
    h = T @ H
    h1, h2 = h[:, 0], h[:, 1]
    rows, rhs = [], []
    # (h1x h2x + h1y h2y) / f^2 + h1z h2z = 0;  (h1x^2 + h1y^2 - h2x^2 - h2y^2) / f^2 + h1z^2 - h2z^2 = 0
    rows.append(h1[0] * h2[0] + h1[1] * h2[1])
    rhs.append(-h1[2] * h2[2])
    rows.append(h1[0] ** 2 + h1[1] ** 2 - h2[0] ** 2 - h2[1] ** 2)
    rhs.append(-(h1[2] ** 2 - h2[2] ** 2))
    a, b = np.array(rows), np.array(rhs)
    if float(a @ a) < 1e-18:
        return None
    inv_f2 = float(a @ b) / float(a @ a)   # least squares for 1/f^2 over the two equations
    if inv_f2 <= 0:
        return None
    return 1.0 / math.sqrt(inv_f2)


def reference_focal(frames: Iterable[np.ndarray], layout: dict[str, Any], views: int) -> dict[str, Any]:
    ref = {int(k): v for k, v in layout["reference"]["tags"].items()}
    detector = make_detector(layout.get("detector", {}))
    acc: dict[int, list[np.ndarray]] = {}
    size = None
    n = 0
    for gray in frames:
        size = (gray.shape[1], gray.shape[0])
        seen = {i: c for i, c in detect(gray, detector).items() if i in ref}
        if len(seen) >= 2:
            for i, c in seen.items():
                acc.setdefault(i, []).append(c)
            n += 1
            if n >= views:
                break
    if size is None or len(acc) < 2:
        raise ValueError("needs at least two reference tags with measured centres in view "
                         f"(saw {sorted(acc) or 'none'} of {sorted(ref)})")
    plane, img = [], []
    for i, cs in acc.items():
        T = g.tag_entry_pose(ref[i])
        if abs(T[2, 2]) < 0.999 or abs(T[2, 3]) > 1e-6:
            raise ValueError(f"reference tag {i} is not flat on the floor (z = 0, facing up): not one plane")
        plane.append(g.transform(T, g.square_corners(float(ref[i]["size"]) * g.MM))[:, :2])
        img.append(np.mean(cs, axis=0))
    H, _ = cv2.findHomography(np.concatenate(plane), np.concatenate(img))
    w, h = size
    cx, cy = (w - 1) / 2, (h - 1) / 2
    f = focal_from_plane(H, cx, cy)
    if f is None:
        raise ValueError("the reference plane is seen too square-on to give a focal length")
    return {"image_size": [w, h], "K": [[f, 0, cx], [0, f, cy], [0, 0, 1]], "dist": [0, 0, 0, 0, 0],
            "rms_px": None, "views": n, "method": "reference-plane", "reference_ids": sorted(acc)}


def gray_frames_from_url(url: str, stop: threading.Event) -> Iterator[np.ndarray]:
    while not stop.is_set():
        try:
            for jpeg, _, _ in mjpeg.frames(url, stop):
                img = decode(jpeg)
                if img is not None:
                    yield img
        except OSError as exc:
            print(f"calibrate: {url}: {exc!r}; retrying", file=sys.stderr, flush=True)
            time.sleep(1)


def gray_frames_from_files(paths: list[str]) -> Iterator[np.ndarray]:
    for p in paths:
        img = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise SystemExit(f"cannot read {p}")
        yield img


def gray_frames_from_mjpg(paths: list[str]) -> Iterator[np.ndarray]:
    for p in paths:
        for jpeg in mjpeg.split_jpegs(Path(p).read_bytes()):
            img = decode(jpeg)
            if img is not None:
                yield img


def camera_url(camera: str) -> str:
    from robo.lab import config_dir
    try:
        return json.loads((config_dir() / "cameras.json").read_text())["cameras"][camera]
    except (OSError, ValueError, KeyError):
        raise SystemExit(f"camera {camera!r} is not in cameras.json; give --url")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.lab.calibrate", description=__doc__.split("\n\n")[0])
    ap.add_argument("--camera", default="emeet", help="the lab camera (cameras.json name)")
    ap.add_argument("--url", help="its MJPEG URL (default: cameras.json)")
    ap.add_argument("--frames", nargs="+", help="saved frames instead of the live stream")
    ap.add_argument("--mjpg", nargs="+", help="recorded .mjpg files instead of the live stream")
    ap.add_argument("--from-reference", action="store_true", help="focal length only, from the reference tags")
    ap.add_argument("--views", type=int, default=20, help="views to collect (default 20)")
    ap.add_argument("--out", type=Path, help="where to write (default: <settings>/lab-cameras/<camera>.json)")
    ap.add_argument("--layout", type=Path, help="a tags layout instead of lab/tags.json + the lab's measurements")
    args = ap.parse_args(argv)
    layout = load_layout(args.layout, override=Path("/nonexistent")) if args.layout else load_layout()
    stop = threading.Event()
    if args.frames:
        frames: Iterable[np.ndarray] = gray_frames_from_files(args.frames)
    elif args.mjpg:
        frames = gray_frames_from_mjpg(args.mjpg)
    else:
        url = args.url or camera_url(args.camera)
        print(f"calibrate: reading {url}", file=sys.stderr, flush=True)
        frames = gray_frames_from_url(url, stop)
    live = not (args.frames or args.mjpg)
    try:
        if args.from_reference:
            result = reference_focal(frames, layout, args.views)
        else:
            result = charuco_calibrate(frames, board_from_layout(layout), args.views, every_s=1.0 if live else 0.0)
    except ValueError as exc:
        print(f"calibrate: {exc}", file=sys.stderr)
        return 2
    finally:
        stop.set()
    K = result["K"]
    w, h = result["image_size"]
    hfov = math.degrees(2 * math.atan(w / 2 / K[0][0]))
    dfov = math.degrees(2 * math.atan(math.hypot(w, h) / 2 / K[0][0]))
    result.update(camera=args.camera, created_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(
        timespec="seconds"), horizontal_fov_deg=round(hfov, 2), diagonal_fov_deg=round(dfov, 2))
    out = args.out or calibration_path(args.camera)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n")
    rms = f"{result['rms_px']:.3f} px" if result.get("rms_px") is not None else "n/a"
    print(f"{args.camera}: {result['method']}, {result['views']} views, f = {K[0][0]:.1f} / {K[1][1]:.1f} px, "
          f"centre ({K[0][2]:.1f}, {K[1][2]:.1f}), {w}x{h}, field of view {hfov:.1f} deg horizontal, "
          f"{dfov:.1f} diagonal; RMS {rms}\nwrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
