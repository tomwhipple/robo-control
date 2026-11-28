"""macOS: run the console's windows as the application "Robo Control" instead of "Python".

The menu-bar title, Cmd-Tab, the Dock and Activity Monitor name a process after its main bundle, which
macOS finds from the path of the executable it was started from, not from anything the process can
change afterwards. So each checkout builds `build/Robo Control.app`, whose executable is a symlink to
the Python interpreter, and a window process re-executes itself through that symlink before Qt starts
(same pid, argv, environment and working directory). PYTHONEXECUTABLE tells the interpreter which
Python it really is, so it still finds its virtual environment.

    python -m robo.console.app_bundle        # (re)build the bundle now; done on demand anyway

ROBO_NO_BUNDLE_RENAME=1 turns all of it off. Nothing happens off macOS.
"""
from __future__ import annotations

import os
import plistlib
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from robo.console.branding import APP_NAME, ICON_PATH

CHECKOUT = Path(__file__).resolve().parents[2]
BUNDLE = CHECKOUT / "build" / f"{APP_NAME}.app"
BUNDLE_ID = "com.tomwhipple.robo-control"
EXECUTABLE = "robo-control"
ICON_FILE = "robo-control.icns"
INSIDE = "ROBO_APP_BUNDLE"   # set across the re-exec: the process is already running from the bundle
DISABLE = "ROBO_NO_BUNDLE_RENAME"
ICONSET_SIZES = (16, 32, 128, 256, 512)


def info_plist() -> bytes:
    return plistlib.dumps({
        "CFBundleName": APP_NAME,
        "CFBundleDisplayName": APP_NAME,
        "CFBundleIdentifier": BUNDLE_ID,
        "CFBundleExecutable": EXECUTABLE,
        "CFBundleIconFile": ICON_FILE,
        "CFBundlePackageType": "APPL",
        "CFBundleInfoDictionaryVersion": "6.0",
        "NSHighResolutionCapable": True,
    })


def _replace(path: Path, write) -> None:
    """Write next to `path`, then rename over it: a console starting meanwhile never sees half a file."""
    tmp = Path(tempfile.mkdtemp(dir=path.parent, prefix=".tmp-")) / path.name
    try:
        write(tmp)
        os.replace(tmp, path)
    finally:
        shutil.rmtree(tmp.parent, ignore_errors=True)


def write_icns(out: Path) -> None:
    from PyQt6.QtCore import Qt
    from PyQt6.QtGui import QImage, QPainter
    from PyQt6.QtSvg import QSvgRenderer

    renderer = QSvgRenderer(str(ICON_PATH))
    with tempfile.TemporaryDirectory() as tmp:
        iconset = Path(tmp) / "icon.iconset"
        iconset.mkdir()
        for size in ICONSET_SIZES:
            for scale, suffix in ((1, ""), (2, "@2x")):
                img = QImage(size * scale, size * scale, QImage.Format.Format_ARGB32)
                img.fill(Qt.GlobalColor.transparent)
                painter = QPainter(img)
                renderer.render(painter)
                painter.end()
                img.save(str(iconset / f"icon_{size}x{size}{suffix}.png"))
        subprocess.run(["iconutil", "-c", "icns", "-o", str(out), str(iconset)], check=True, capture_output=True)


def build(bundle: Path | None = None, python: str | None = None) -> Path:
    """Create or refresh the bundle; returns its executable. Only what is missing or stale is rewritten."""
    python = python or sys.executable
    contents = (bundle or BUNDLE) / "Contents"
    exe = contents / "MacOS" / EXECUTABLE
    plist = contents / "Info.plist"
    icns = contents / "Resources" / ICON_FILE
    for d in (exe.parent, icns.parent):
        d.mkdir(parents=True, exist_ok=True)
    if not (exe.is_symlink() and os.readlink(exe) == python):
        _replace(exe, lambda tmp: tmp.symlink_to(python))
    if not (plist.is_file() and plist.read_bytes() == info_plist()):
        _replace(plist, lambda tmp: tmp.write_bytes(info_plist()))
    if not icns.is_file() or icns.stat().st_mtime < ICON_PATH.stat().st_mtime:
        _replace(icns, write_icns)
    return exe


def wanted() -> bool:
    """On macOS, for a real (cocoa) window, unless turned off."""
    return (sys.platform == "darwin" and not os.environ.get(DISABLE)
            and os.environ.get("QT_QPA_PLATFORM", "cocoa") == "cocoa")


def enter() -> None:
    """Re-execute this process from the bundle, once; call first thing in a window's `__main__`.

    Returns normally when there is nothing to do or the bundle cannot be built (the name stays "Python").
    """
    if os.environ.pop(INSIDE, None):
        os.environ.pop("PYTHONEXECUTABLE", None)   # children must not inherit our interpreter identity
        return
    if not wanted():
        return
    try:
        exe = build()
    except Exception as err:  # cosmetic only; never stop the window from starting
        print(f"warning: no {APP_NAME}.app ({err}); the application is named Python", file=sys.stderr)
        return
    env = dict(os.environ, PYTHONEXECUTABLE=sys.executable, **{INSIDE: "1"})
    sys.stdout.flush()
    sys.stderr.flush()
    try:
        os.execve(exe, [str(exe), *sys.orig_argv[1:]], env)
    except OSError as err:
        print(f"warning: cannot start from {exe} ({err}); the application is named Python", file=sys.stderr)


if __name__ == "__main__":
    print(build().parent.parent.parent)
