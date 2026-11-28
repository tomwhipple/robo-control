"""The console's name and icon, applied to the whole QApplication.

Every top-level window of the process (console, external cameras) inherits the application icon, so
this is the one place that sets it. On macOS the application icon is also the Dock and Cmd-Tab icon.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

APP_NAME = "Robo Control"
ICON_PATH = Path(__file__).parent / "assets" / "icon.svg"


def icon():
    """The application icon (an SVG, rendered by Qt at whatever size is asked)."""
    from PyQt6.QtGui import QIcon
    return QIcon(str(ICON_PATH))


def set_process_name(name: str = APP_NAME) -> None:
    """macOS: replace the interpreter's bundle name ("Python") before QApplication exists.

    The menu-bar title is read from the main bundle's Info dictionary, which for a script is the Python
    interpreter's. Rewriting CFBundleName in memory renames it with no dependency. Best effort: any
    failure leaves the default name. No-op elsewhere or when ROBO_NO_BUNDLE_RENAME is set.
    """
    if sys.platform != "darwin" or os.environ.get("ROBO_NO_BUNDLE_RENAME"):
        return
    try:
        import ctypes
        import ctypes.util
        objc = ctypes.cdll.LoadLibrary(ctypes.util.find_library("objc"))
        ctypes.cdll.LoadLibrary(ctypes.util.find_library("Foundation"))
        objc.objc_getClass.restype = ctypes.c_void_p
        objc.objc_getClass.argtypes = [ctypes.c_char_p]
        objc.sel_registerName.restype = ctypes.c_void_p
        objc.sel_registerName.argtypes = [ctypes.c_char_p]
        addr = ctypes.cast(objc.objc_msgSend, ctypes.c_void_p).value
        vp = ctypes.c_void_p

        def msg(restype, obj, sel, *args):
            # a fresh prototype per call signature; objc_msgSend's own argtypes are never touched
            proto = ctypes.CFUNCTYPE(restype, vp, vp, *([vp] * len(args)))
            return proto(addr)(obj, objc.sel_registerName(sel), *args)

        def nsstr(text: str):
            return msg(vp, objc.objc_getClass(b"NSString"), b"stringWithUTF8String:", text.encode())

        bundle = msg(vp, objc.objc_getClass(b"NSBundle"), b"mainBundle")
        info = msg(vp, bundle, b"infoDictionary")
        # An immutable dictionary (e.g. a python with no Info.plist) would raise an Objective-C
        # exception, which aborts the process; only write when it can be written.
        if info and msg(ctypes.c_bool, info, b"respondsToSelector:",
                        objc.sel_registerName(b"setObject:forKey:")):
            for key in ("CFBundleName", "CFBundleDisplayName"):
                msg(vp, info, b"setObject:forKey:", nsstr(name), nsstr(key))
    except Exception:  # cosmetic only; never stop the console from starting
        pass


def apply(app) -> None:
    """Name and icon for the application; call once after QApplication is created."""
    app.setApplicationName(APP_NAME)
    app.setWindowIcon(icon())
