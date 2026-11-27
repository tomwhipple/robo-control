"""Bus messages into the GUI thread: Zenoh callbacks emit Qt signals, delivered as queued calls.

Every message carries the bus generation it came from; after `expect_generation(g)` the GUI drops anything
older, including messages already queued when the bus reconnected.
"""
from __future__ import annotations

from PyQt6.QtCore import QObject, pyqtSignal

from robo import bus as busmod

ROBOT_TOPICS = ("state", "info", "event", "control/state", "control/request", "cmd/stop")
SESSION_TOPICS = ("state", "note")


class BusBridge(QObject):
    state = pyqtSignal(object)
    info = pyqtSignal(object)
    event = pyqtSignal(object)
    control = pyqtSignal(object)
    request = pyqtSignal(object)
    stop = pyqtSignal(object)
    session = pyqtSignal(object)
    note = pyqtSignal(object)
    _rx = pyqtSignal(str, int, object)   # topic, bus generation, message

    def __init__(self, bus: busmod.Bus, robot_id: str, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._bus = bus
        self._closed = False
        self._min_generation = 0
        self._signals = {"state": self.state, "info": self.info, "event": self.event, "control/state": self.control,
                         "control/request": self.request, "cmd/stop": self.stop, "session/state": self.session,
                         "session/note": self.note}
        self._rx.connect(self._dispatch)
        for topic in ROBOT_TOPICS:
            bus.subscribe(busmod.robot_key(robot_id, topic), self._forward(topic))
        for topic in SESSION_TOPICS:
            bus.subscribe(busmod.session_key(topic), self._forward("session/" + topic))

    def expect_generation(self, generation: int) -> None:
        """From now on deliver only messages from this bus generation or a later one (GUI thread)."""
        self._min_generation = generation

    def _forward(self, name: str):
        def cb(_key: str, msg: object) -> None:
            if self._closed:
                return
            try:
                self._rx.emit(name, getattr(self._bus, "delivering_generation", 0), msg)
            except RuntimeError:  # the window is gone
                self._closed = True
        return cb

    def _dispatch(self, name: str, generation: int, msg: object) -> None:
        if not self._closed and generation >= self._min_generation:
            self._signals[name].emit(msg)

    def close(self) -> None:
        self._closed = True
