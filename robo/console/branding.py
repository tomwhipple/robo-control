"""The console's name and icon, applied to the whole QApplication.

Every top-level window of the process (console, external cameras) inherits the application icon, so
this is the one place that sets it. On macOS the application icon is also the Dock and Cmd-Tab icon; the
name those show comes from the app bundle the process runs from (robo/console/app_bundle.py).
"""
from __future__ import annotations

from pathlib import Path

APP_NAME = "Robo Control"
ICON_PATH = Path(__file__).parent / "assets" / "icon.svg"


def icon():
    """The application icon (an SVG, rendered by Qt at whatever size is asked)."""
    from PyQt6.QtGui import QIcon
    return QIcon(str(ICON_PATH))


def apply(app) -> None:
    """Name and icon for the application; call once after QApplication is created."""
    app.setApplicationName(APP_NAME)
    app.setWindowIcon(icon())
