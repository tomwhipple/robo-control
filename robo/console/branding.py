"""The console's name and icon, applied to the whole QApplication.

Every top-level window of the process (console, external cameras) inherits the application icon, so
this is the one place that sets it. On macOS the application icon is also the Dock and Cmd-Tab icon.
"""
from __future__ import annotations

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
    failure leaves the default name. No-op elsewhere.
    """
    if sys.platform != "darwin":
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
        send = objc.objc_msgSend
        send.restype = ctypes.c_void_p
        send.argtypes = [ctypes.c_void_p, ctypes.c_void_p]

        def msg(obj, sel, *args):
            send.argtypes = [ctypes.c_void_p, ctypes.c_void_p] + [ctypes.c_void_p] * len(args)
            return send(obj, objc.sel_registerName(sel), *args)

        def nsstr(text: str):
            return msg(objc.objc_getClass(b"NSString"), b"stringWithUTF8String:", text.encode())

        bundle = msg(objc.objc_getClass(b"NSBundle"), b"mainBundle")
        info = msg(bundle, b"infoDictionary")  # the live dictionary; a mutable NSDictionary in practice
        if info:
            for key in ("CFBundleName", "CFBundleDisplayName"):
                msg(info, b"setObject:forKey:", nsstr(name), nsstr(key))
    except Exception:  # cosmetic only; never stop the console from starting
        pass


def apply(app) -> None:
    """Name and icon for the application; call once after QApplication is created."""
    app.setApplicationName(APP_NAME)
    app.setWindowIcon(icon())
