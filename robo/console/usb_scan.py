"""Attached USB game controllers the pad backend cannot read (for the Setup tab's hint).

On macOS the USB registry is listed with `ioreg`; elsewhere (or when the command is missing or fails)
nothing is reported. The scan runs in a QProcess so the GUI never blocks.
"""
from __future__ import annotations

import re
import sys
from dataclasses import dataclass

from PyQt6.QtCore import QObject, QProcess, pyqtSignal

IOREG_ARGS = ["-p", "IOUSB", "-l", "-w0"]
MICROSOFT = 0x045E
XBOX360_PRODUCTS = {0x028E: "wired", 0x0719: "wireless receiver", 0x0291: "wireless receiver"}
VENDOR_SPECIFIC = 0xFF
NAME_HINTS = ("controller", "gamepad", "xbox")

_NODE = re.compile(r"\+-o (.*?)(?:@[0-9a-fA-F]+)?\s+<class (\w+)")
_PROP = re.compile(r'"([^"]+)"\s*=\s*(?:"(.*)"|(-?\d+))\s*$')


@dataclass(frozen=True)
class UsbDevice:
    vendor: int
    product: int
    name: str
    device_class: int


def parse_ioreg(text: str) -> list[UsbDevice]:
    """The USB devices in `ioreg -p IOUSB -l -w0` output (one block per `+-o` line)."""
    out: list[UsbDevice] = []
    cur: dict[str, str | int] | None = None

    def close() -> None:
        if cur is not None and "idVendor" in cur and "idProduct" in cur:
            out.append(UsbDevice(int(cur["idVendor"]), int(cur["idProduct"]),
                                 str(cur.get("USB Product Name", cur.get("name", ""))),
                                 int(cur.get("bDeviceClass", 0))))

    for line in text.splitlines():
        node = _NODE.search(line)
        if node:
            close()
            cur = {"name": node.group(1)} if node.group(2) == "IOUSBHostDevice" else None
            continue
        if cur is not None:
            m = _PROP.search(line)
            if m and m.group(1) in ("idVendor", "idProduct", "bDeviceClass", "USB Product Name"):
                cur[m.group(1)] = m.group(2) if m.group(2) is not None else int(m.group(3))
    close()
    return out


def is_unreadable_controller(d: UsbDevice) -> bool:
    """An Xbox 360 (XInput) identity, or a vendor-specific device that calls itself a controller."""
    if d.vendor == MICROSOFT and d.product in XBOX360_PRODUCTS:
        return True
    name = d.name.lower()
    return d.device_class == VENDOR_SPECIFIC and any(h in name for h in NAME_HINTS)


def unreadable_controllers(devices: list[UsbDevice]) -> list[UsbDevice]:
    return [d for d in devices if is_unreadable_controller(d)]


EMPTY_TEXT = "No game controller detected."
HINT_TEXT = ("A controller is plugged in in Xbox 360 (XInput) mode, which macOS cannot read. Switch the pad "
             "to its Nintendo Switch or Bluetooth mode and reconnect; it will then appear here.")


def pad_hint(devices: list[UsbDevice], sdl_pad_count: int) -> str | None:
    """The amber notice for the game-controller box, or None when a pad is listed or none is attached."""
    if sdl_pad_count == 0 and unreadable_controllers(devices):
        return HINT_TEXT
    return None


class UsbScanner(QObject):
    """Runs the listing command asynchronously; `scanned` carries the parsed devices."""

    scanned = pyqtSignal(list)

    def __init__(self, parent: QObject | None = None, program: str | None = None,
                 args: list[str] | None = None, enabled: bool = True) -> None:
        super().__init__(parent)
        if enabled and program is None and sys.platform == "darwin":
            program, args = "ioreg", IOREG_ARGS
        self.program, self.args = program, args or []
        self.devices: list[UsbDevice] = []
        self._proc: QProcess | None = None

    @property
    def available(self) -> bool:
        return self.program is not None

    def scan(self) -> None:
        if not self.available or self._proc is not None:
            return
        proc = QProcess(self)
        proc.finished.connect(self._done)
        proc.errorOccurred.connect(self._failed)
        self._proc = proc
        proc.start(self.program, self.args)

    def _done(self, code: int, _status) -> None:
        proc, self._proc = self._proc, None
        if proc is None:
            return
        text = bytes(proc.readAllStandardOutput()).decode("utf-8", "replace")
        proc.deleteLater()
        if code == 0:
            self.devices = parse_ioreg(text)
            self.scanned.emit(self.devices)

    def _failed(self, error: QProcess.ProcessError) -> None:
        if error == QProcess.ProcessError.FailedToStart and self._proc is not None:
            self._proc.deleteLater()
            self._proc = None

    def close(self) -> None:
        if self._proc is not None:
            self._proc.kill()
            self._proc.waitForFinished(500)
