"""A window of external cameras: streams that belong to the lab, not to one robot.

    python -m robo.console.cameras                      # the cameras in cameras.json
    python -m robo.console.cameras --camera bench=http://HOST:PORT/NAME

Cameras are MJPEG-over-HTTP streams (docs/interfaces.md §6). They are listed by name in
`cameras.json` in the settings directory (~/.config/robo-control, ROBO_CONFIG_DIR):

    {"cameras": {"bench": "http://HOST:PORT/NAME"}}

`--camera` adds to that list for one run; `--save` writes the result back.
"""
from __future__ import annotations

import argparse
import json
import math
import signal
import sys
from pathlib import Path

from robo.console.settings import config_dir


def config_path() -> Path:
    return config_dir() / "cameras.json"


def load_cameras(path: Path | None = None) -> dict[str, str]:
    try:
        data = json.loads((path or config_path()).read_text())
    except (OSError, ValueError):
        return {}
    cameras = data.get("cameras", {})
    return {str(k): str(v) for k, v in cameras.items()} if isinstance(cameras, dict) else {}


def save_cameras(cameras: dict[str, str], path: Path | None = None) -> None:
    path = path or config_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"cameras": cameras}, indent=2) + "\n")


def parse_camera(text: str) -> tuple[str, str]:
    name, sep, url = text.partition("=")
    if not sep or not name or not url.startswith(("http://", "https://")):
        raise argparse.ArgumentTypeError(f"expected NAME=http://..., got '{text}'")
    return name, url


def build_window(cameras: dict[str, str], parent=None):
    """The cameras window. With a parent (a console window) it is still a window of its own, closed with
    its parent; ⌘W (Ctrl+W) closes it."""
    from PyQt6.QtCore import Qt, QTimer
    from PyQt6.QtGui import QKeySequence, QShortcut
    from PyQt6.QtWidgets import QGridLayout, QLabel, QWidget

    from robo.console import theme
    from robo.console.camera import CameraView

    class CamerasWindow(QWidget):
        def __init__(self) -> None:
            super().__init__(parent, Qt.WindowType.Window)
            self.setWindowTitle("Lab Cameras — robo-control")
            QShortcut(QKeySequence(QKeySequence.StandardKey.Close), self, activated=self.close)
            grid = QGridLayout(self)
            grid.setContentsMargins(8, 8, 8, 8)
            grid.setSpacing(8)
            self.views: dict[str, CameraView] = {}
            if not cameras:
                hint = QLabel(f"No cameras configured.\nAdd one with --camera NAME=URL --save, or edit {config_path()}")
                hint.setStyleSheet(f"color:{theme.MUTED}; font-size:14px;")
                grid.addWidget(hint, 0, 0)
            cols = max(1, math.ceil(math.sqrt(len(cameras))))
            for i, (name, url) in enumerate(cameras.items()):
                view = CameraView(name, self)
                view.set_url(url)
                self.views[name] = view
                grid.addWidget(view, i // cols, i % cols)
            self._timer = QTimer(self)
            self._timer.timeout.connect(self._tick)
            self._timer.start(250)

        def _tick(self) -> None:
            # A stalled view repaints so its frame age keeps counting; live ones repaint per frame.
            for view in self.views.values():
                age = view.age_s()
                if age is None or age > 0.2:
                    view.update()

        def closeEvent(self, ev) -> None:
            for view in self.views.values():
                view.close_stream()
            super().closeEvent(ev)

    return CamerasWindow()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="A window of external cameras.")
    ap.add_argument("--camera", action="append", default=[], type=parse_camera, metavar="NAME=URL")
    ap.add_argument("--save", action="store_true", help="write the camera list back to cameras.json")
    ap.add_argument("--size", default="1280x760")
    ap.add_argument("--screenshot", default=None, help="grab the window to this PNG")
    ap.add_argument("--screenshot-after", type=float, default=3.0)
    ap.add_argument("--exit-after", type=float, default=None)
    args = ap.parse_args(argv)

    cameras = load_cameras()
    cameras.update(dict(args.camera))
    if args.save:
        save_cameras(cameras)

    from PyQt6.QtCore import QTimer
    from PyQt6.QtWidgets import QApplication

    from robo import crash
    from robo.console import branding, theme

    crash.install("cameras")
    app = QApplication(sys.argv[:1])
    branding.apply(app)
    app.setApplicationDisplayName("Robo Control — cameras")
    theme.apply(app)
    win = build_window(cameras)
    w, _, h = args.size.partition("x")
    win.resize(int(w), int(h))
    win.show()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: QTimer.singleShot(0, win.close))
    # Let Python see signals while Qt's loop runs.
    wake = QTimer()
    wake.timeout.connect(lambda: None)
    wake.start(200)
    if args.screenshot:
        def grab() -> None:
            win.grab().save(args.screenshot)
            print(f"screenshot: {args.screenshot}", flush=True)
        QTimer.singleShot(int(args.screenshot_after * 1000), grab)
    if args.exit_after is not None:
        QTimer.singleShot(int(args.exit_after * 1000), win.close)
    return app.exec()


if __name__ == "__main__":
    from robo.console import app_bundle
    app_bundle.enter()
    sys.exit(main())
