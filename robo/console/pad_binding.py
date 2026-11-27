"""Binding one game controller to one console window, explicitly, with a cross-process lock.

A pad is bound only by the operator (or restored from that robot's saved choice). The lock file in
<config>/pads/ is held with flock while bound, so a second console cannot drive with the same pad;
the OS drops the lock if a console dies.
"""
from __future__ import annotations

import fcntl
import os
import time
from pathlib import Path

from robo.console.gamepad import PadBackend, PadInfo, PadSnapshot
from robo.console.settings import Settings, config_dir


class PadLock:
    def __init__(self, name: str, robot_id: str, directory: Path | None = None) -> None:
        self.path = (directory or config_dir()) / "pads" / f"{name}.lock"
        self.robot_id = robot_id
        self._fd: int | None = None

    def acquire(self) -> bool:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o644)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(fd)
            return False
        os.ftruncate(fd, 0)
        os.write(fd, self.robot_id.encode())
        self._fd = fd
        return True

    def release(self) -> None:
        if self._fd is not None:
            try:
                fcntl.flock(self._fd, fcntl.LOCK_UN)
            finally:
                os.close(self._fd)
                self._fd = None


def holder_of(name: str, directory: Path | None = None) -> str | None:
    """The robot id of the console holding this pad, or None if it is free."""
    path = (directory or config_dir()) / "pads" / f"{name}.lock"
    if not path.exists():
        return None
    fd = os.open(path, os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
    except OSError:
        try:
            return os.read(fd, 200).decode(errors="replace") or "another console"
        finally:
            os.close(fd)
    fcntl.flock(fd, fcntl.LOCK_UN)
    os.close(fd)
    return None


class PadBinding:
    """Which pad drives this window. `unplugged` is set when the bound pad disappears."""

    def __init__(self, backend: PadBackend, settings: Settings, robot_id: str,
                 lock_dir: Path | None = None) -> None:
        self.backend = backend
        self.settings = settings
        self.robot_id = robot_id
        self.lock_dir = lock_dir
        self.bound: PadInfo | None = None
        self.unplugged = False
        self._lock: PadLock | None = None
        self._wanted: dict | None = settings.get("pad")
        self._next_try = 0.0

    def pads(self) -> list[PadInfo]:
        return self.backend.pads()

    def in_use_elsewhere(self, pad: PadInfo) -> str | None:
        if self.bound and pad.key == self.bound.key:
            return None
        return holder_of(pad.lock_name, self.lock_dir)

    def bind(self, pad: PadInfo, remember: bool = True) -> str | None:
        """Bind pad; returns an error message or None."""
        if self.bound and self.bound.key == pad.key:
            return None
        lock = PadLock(pad.lock_name, self.robot_id, self.lock_dir)
        if not lock.acquire():
            return f"{pad.name} is bound to the {holder_of(pad.lock_name, self.lock_dir)} console"
        self._drop()
        self.bound, self._lock, self.unplugged = pad, lock, False
        if remember:
            self._wanted = {"guid": pad.guid, "ordinal": pad.ordinal, "name": pad.name}
            self.settings.set("pad", self._wanted)
        return None

    def unbind(self) -> None:
        self._drop()
        self.unplugged = False
        self._wanted = None
        self.settings.set("pad", None)

    def _drop(self) -> None:
        if self._lock:
            self._lock.release()
        self.bound, self._lock = None, None

    def poll(self) -> PadSnapshot | None:
        """Pump the backend; the bound pad's snapshot, or None (unbound or unplugged)."""
        self.backend.poll()
        if self.bound is not None:
            snap = self.backend.read(self.bound.key)
            if snap is None:
                self.unplugged = True
                self._drop()
            return snap
        if self._wanted and time.monotonic() >= self._next_try:
            self._next_try = time.monotonic() + 1.0
            for pad in self.backend.pads():
                if pad.guid == self._wanted.get("guid") and pad.ordinal == self._wanted.get("ordinal", 0):
                    if self.bind(pad, remember=False) is None:
                        self.unplugged = False
                    break
        return None

    @property
    def wanted_name(self) -> str | None:
        return self._wanted.get("name") if self._wanted else None

    def close(self) -> None:
        self._drop()
