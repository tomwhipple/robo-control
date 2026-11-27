"""Bus messages into the GUI thread: Zenoh callbacks emit Qt signals, delivered as queued calls."""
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

    def __init__(self, bus: busmod.Bus, robot_id: str, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._closed = False
        signals = {"state": self.state, "info": self.info, "event": self.event, "control/state": self.control,
                   "control/request": self.request, "cmd/stop": self.stop}
        for topic in ROBOT_TOPICS:
            bus.subscribe(busmod.robot_key(robot_id, topic), self._forward(signals[topic]))
        for topic, sig in zip(SESSION_TOPICS, (self.session, self.note)):
            bus.subscribe(busmod.session_key(topic), self._forward(sig))

    def _forward(self, signal):
        def cb(_key: str, msg: object) -> None:
            if self._closed:
                return
            try:
                signal.emit(msg)
            except RuntimeError:  # the window is gone
                self._closed = True
        return cb

    def close(self) -> None:
        self._closed = True
