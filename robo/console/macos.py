"""macOS run-loop details the console depends on."""
from __future__ import annotations

import sys

# While a window minimises to the Dock or comes back, AppKit waits for the Dock in a nested run loop on
# the main thread, in this private mode. Qt's timers are registered for the common modes only, so for
# the half second of the animation none of them fire, the 20 Hz command tick included.
DOCK_ANIMATION_MODE = "dockmsg-mode"


def keep_timers_through_window_animations() -> bool:
    """Make the main run loop's common-mode sources (Qt's timers and events) run during the minimise and
    restore animations too. Call once, on the main thread, after the QApplication exists.

    Returns False where there is nothing to do (not macOS, or not the Cocoa platform). The mode's name is
    AppKit's own: if a macOS release renames it, the stall comes back and `make tick-probe` shows it.
    """
    if sys.platform != "darwin":
        return False
    from PyQt6.QtGui import QGuiApplication
    if QGuiApplication.platformName() != "cocoa":
        return False
    import ctypes
    import ctypes.util
    cf = ctypes.cdll.LoadLibrary(ctypes.util.find_library("CoreFoundation"))
    cf.CFRunLoopGetMain.restype = ctypes.c_void_p
    cf.CFStringCreateWithCString.restype = ctypes.c_void_p
    cf.CFStringCreateWithCString.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32]
    cf.CFRunLoopAddCommonMode.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    cf.CFRelease.argtypes = [ctypes.c_void_p]
    utf8 = 0x08000100
    mode = cf.CFStringCreateWithCString(None, DOCK_ANIMATION_MODE.encode(), utf8)
    cf.CFRunLoopAddCommonMode(cf.CFRunLoopGetMain(), mode)   # adding a mode twice is harmless
    cf.CFRelease(mode)
    return True
