"""A game-controller backend for tests: pads whose sticks and buttons the test sets, plug and unplug."""
from __future__ import annotations

from robo.console.gamepad import AXES, BUTTONS, PadInfo, PadSnapshot


class FakePad:
    def __init__(self, key: str, name: str = "Fake Pad", guid: str = "fake0001") -> None:
        self.key, self.name, self.guid = key, name, guid
        self.axes = {a: 0.0 for a in AXES}
        self.buttons = {b: False for b in BUTTONS}

    def press(self, button: str, down: bool = True) -> None:
        self.buttons[button] = down

    def release(self, button: str) -> None:
        self.buttons[button] = False

    def move(self, axis: str, value: float) -> None:
        self.axes[axis] = value


class FakePadBackend:
    def __init__(self) -> None:
        self._pads: dict[str, FakePad] = {}

    def plug(self, pad: FakePad) -> FakePad:
        self._pads[pad.key] = pad
        return pad

    def unplug(self, key: str) -> None:
        self._pads.pop(key, None)

    def poll(self) -> None:
        pass

    def pads(self) -> list[PadInfo]:
        out, ordinals = [], {}
        for p in self._pads.values():
            n = ordinals.get(p.guid, 0)
            ordinals[p.guid] = n + 1
            out.append(PadInfo(p.key, p.guid, n, p.name, True))
        return out

    def read(self, key: str) -> PadSnapshot | None:
        p = self._pads.get(key)
        return None if p is None else PadSnapshot(dict(p.axes), dict(p.buttons))
