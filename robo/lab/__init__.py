"""Lab-server functions that look at the lab: tag-relative poses of the robots from the lab cameras.

`robo.lab.tags` is the service (it publishes on the bus); `robo.lab.vision`, `robo.lab.calibrate`,
`robo.lab.sheet` and `robo.lab.synth` do the image work with OpenCV and run under the vision interpreter
(`vision_python()`), which may be another venv than the bus side's. So this package's modules other than
`tags` import only the standard library, numpy, OpenCV and each other (docs/lab-tags.md).
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path
from typing import Any

REPO = Path(__file__).resolve().parent.parent.parent
TAGS_JSON = REPO / "lab" / "tags.json"
CV2_CHECK = "import cv2, numpy; cv2.aruco.ArucoDetector; cv2.aruco.CharucoDetector"


def config_dir() -> Path:
    """The settings directory (robo.console.settings.config_dir, without importing the console)."""
    return Path(os.environ.get("ROBO_CONFIG_DIR", Path.home() / ".config" / "robo-control"))


def calibration_path(camera: str) -> Path:
    return config_dir() / "lab-cameras" / f"{camera}.json"


def _has_cv2(python: str) -> bool:
    try:
        return subprocess.run([python, "-c", CV2_CHECK], capture_output=True, timeout=60).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def vision_python() -> str | None:
    """An interpreter with OpenCV (cv2.aruco): `ROBO_VISION_PYTHON` if set; else this one if it has it; else the
    biped repo's venv. robo-control's own venv has opencv-python-headless 5.1.0.95 since its dependency review
    (~/code/claude-runs/reviews/robo-control-69-opencv51.review.md on the lab server; docs/lab-tags.md)."""
    env = os.environ.get("ROBO_VISION_PYTHON")
    if env:
        return env if _has_cv2(env) else None
    candidates = [sys.executable]
    try:
        from robo.launch import robot_repo
        candidates.append(str(robot_repo("biped") / ".venv" / "bin" / "python"))
    except (Exception, SystemExit):
        pass
    for c in candidates:
        if Path(c).exists() and _has_cv2(c):
            return c
    return None


def vision_env() -> dict[str, str]:
    """The environment a vision module runs in: this repo first on the path, nothing else of ours."""
    env = dict(os.environ)
    env["PYTHONPATH"] = str(REPO)
    env.pop("PYTHONHOME", None)
    # Dependency review (#42) condition 2: the bundled FFmpeg has known CVEs and nothing here needs it; frames
    # arrive as JPEG over the relay. Keep OpenCV's video I/O off FFmpeg.
    env["OPENCV_VIDEOIO_PRIORITY_FFMPEG"] = "0"
    return env


def reexec_with_cv2(module: str) -> None:
    """Run `python -m <module> <argv>` under the vision interpreter when this one has no OpenCV."""
    try:
        import cv2  # noqa: F401
        return
    except ImportError:
        pass
    py = vision_python()
    if py is None:
        sys.exit("no Python with OpenCV found: set ROBO_VISION_PYTHON (docs/lab-tags.md)")
    os.execve(py, [py, "-m", module, *sys.argv[1:]], vision_env())


def _merge_tags(dst: dict[str, Any], src: dict[str, Any]) -> None:
    for k, v in src.items():
        if k == "tags" and isinstance(v, dict):
            dst.setdefault("tags", {}).update(v)   # a measured entry replaces the nominal one whole
        elif isinstance(v, dict) and isinstance(dst.get(k), dict):
            _merge_tags(dst[k], v)
        else:
            dst[k] = v


def load_layout(path: Path | None = None, override: Path | None = None) -> dict[str, Any]:
    """lab/tags.json with the lab server's measurements (`<settings>/lab-tags.json`) merged over it."""
    cfg = json.loads((path or TAGS_JSON).read_text())
    over = override if override is not None else config_dir() / "lab-tags.json"
    try:
        _merge_tags(cfg, json.loads(over.read_text()))
    except FileNotFoundError:
        pass
    return cfg


def load_calibration(camera: str) -> dict[str, Any] | None:
    try:
        return json.loads(calibration_path(camera).read_text())
    except (OSError, ValueError):
        return None


def worker_config(camera: str, layout: dict[str, Any] | None = None,
                  calibration: dict[str, Any] | None = None) -> dict[str, Any]:
    """Everything the vision worker needs for one camera."""
    layout = layout or load_layout()
    cam = dict(layout.get("cameras", {}).get(camera, {}))
    cam.pop("_doc", None)
    return {"camera": camera, "layout": layout, "nominal": cam,
            "calibration": calibration if calibration is not None else load_calibration(camera)}
