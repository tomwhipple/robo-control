"""Synthetic camera frames with tags at known poses (OpenCV; the tests' ground truth).

    python -m robo.lab.synth SCENES.json OUTDIR      one JPEG per scene: OUTDIR/<n>.jpg

A scene is `{"size": [w, h], "K": 3x3, "planes": [...], "blur": px, "noise": grey levels, "gain": 1.0,
"seed": n, "quality": 90}`; a plane is a printed square seen by the camera at `T_cam` (4x4, metres; plane x right,
y up, z out of its face): `{"kind": "tag", "id": 20, "size_m": 0.1}` (the black square's edge; a white quiet
zone of one module is printed around it) or `{"kind": "charuco", "squares": [5, 7], "square_m": 0.035,
"marker_m": 0.026, "first_id": 100}`. Later planes cover earlier ones. Rendered at 2x and reduced, so edges are
anti-aliased as a camera's are.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from robo.lab.vision import DICT

SUPER = 2


def tag_print(tag_id: int, px_per_module: int = 24) -> tuple[np.ndarray, float]:
    """The tag as printed, quiet zone included: (image, printed side / black square side)."""
    marker = cv2.aruco.generateImageMarker(DICT, tag_id, 8 * px_per_module, borderBits=1)
    return cv2.copyMakeBorder(marker, px_per_module, px_per_module, px_per_module, px_per_module,
                              cv2.BORDER_CONSTANT, value=255), 10 / 8


def charuco_board(squares: list[int], square_m: float, marker_m: float, first_id: int) -> cv2.aruco.CharucoBoard:
    n = (squares[0] * squares[1]) // 2
    return cv2.aruco.CharucoBoard((int(squares[0]), int(squares[1])), square_m, marker_m, DICT,
                                  np.arange(first_id, first_id + n))


def charuco_print(plane: dict[str, Any], px_per_square: int = 120) -> tuple[np.ndarray, float, float]:
    sx, sy = plane["squares"]
    board = charuco_board(plane["squares"], plane["square_m"], plane["marker_m"], plane["first_id"])
    img = board.generateImage((sx * px_per_square, sy * px_per_square), marginSize=0, borderBits=1)
    return img, sx * plane["square_m"], sy * plane["square_m"]


def _place(canvas: np.ndarray, src: np.ndarray, width_m: float, height_m: float, T_cam: np.ndarray,
           K: np.ndarray) -> None:
    """Paint `src`, a print of width_m x height_m centred on its plane's origin, where the camera sees it."""
    sh, sw = src.shape[:2]
    A = np.array([[width_m / sw, 0, -width_m / 2 + width_m / (2 * sw)],
                  [0, -height_m / sh, height_m / 2 - height_m / (2 * sh)],
                  [0, 0, 1.0]])
    H = K @ np.column_stack([T_cam[:3, 0], T_cam[:3, 1], T_cam[:3, 3]]) @ A
    size = (canvas.shape[1], canvas.shape[0])
    warped = cv2.warpPerspective(src.astype(np.float32), H, size, flags=cv2.INTER_LINEAR)
    mask = cv2.warpPerspective(np.ones_like(src, dtype=np.float32), H, size, flags=cv2.INTER_LINEAR)
    canvas[:] = canvas * (1 - mask) + warped * mask


def render(scene: dict[str, Any]) -> np.ndarray:
    w, h = scene["size"]
    rng = np.random.default_rng(int(scene.get("seed", 0)))
    K = np.array(scene["K"], dtype=float)
    Ks = K.copy()
    Ks[:2] *= SUPER
    Ks[0, 2] = (K[0, 2] + 0.5) * SUPER - 0.5
    Ks[1, 2] = (K[1, 2] + 0.5) * SUPER - 0.5
    # A floor of soft blotches: texture for realism, nothing tag-like.
    base = rng.normal(0, 1, (h // 16 + 2, w // 16 + 2)).astype(np.float32)
    floor = cv2.resize(base, (w * SUPER, h * SUPER), interpolation=cv2.INTER_CUBIC)
    canvas = (float(scene.get("background", 150)) + 18 * floor).astype(np.float32)
    for plane in scene.get("planes", []):
        T = np.array(plane["T_cam"], dtype=float)
        if T[2, 3] <= 0:
            continue
        if plane["kind"] == "tag":
            img, ratio = tag_print(int(plane["id"]))
            side = float(plane["size_m"]) * ratio
            _place(canvas, img, side, side, T, Ks)
        elif plane["kind"] == "charuco":
            img, wm, hm = charuco_print(plane)
            _place(canvas, img, wm, hm, T, Ks)
        else:
            raise ValueError(f"unknown plane kind {plane['kind']!r}")
    out = cv2.resize(canvas, (w, h), interpolation=cv2.INTER_AREA)
    out = out * float(scene.get("gain", 1.0))
    blur = float(scene.get("blur", 0.0))
    if blur > 0:
        out = cv2.GaussianBlur(out, (0, 0), blur)
    out = out + rng.normal(0, float(scene.get("noise", 0.0)), out.shape)
    return np.clip(out, 0, 255).astype(np.uint8)


def encode(img: np.ndarray, quality: int = 90) -> bytes:
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise RuntimeError("JPEG encoding failed")
    return buf.tobytes()


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 2:
        sys.exit(__doc__)
    scenes = json.loads(Path(argv[0]).read_text())
    out = Path(argv[1])
    out.mkdir(parents=True, exist_ok=True)
    for n, scene in enumerate(scenes):
        (out / f"{n}.jpg").write_bytes(encode(render(scene), int(scene.get("quality", 90))))
    print(len(scenes))
    return 0


if __name__ == "__main__":
    sys.exit(main())
