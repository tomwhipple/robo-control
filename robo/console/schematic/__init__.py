"""Robot schematics for the Current-state tab, one widget class per description `kind`.

A schematic is a QWidget constructed as `cls(description, parent)` with `show_state(state)` taking a
`robo.v1.State` (or None when there is no data). It may also offer `show_info(info)` for what only the
Info says (the diff-drive schematic: the firmware's slow zone). Register a class with `@register("<kind>")`.
"""
from __future__ import annotations

from typing import Callable

from PyQt6.QtWidgets import QWidget

from robo.controller import RobotDescription

_REGISTRY: dict[str, type] = {}


def register(kind: str) -> Callable[[type], type]:
    def deco(cls: type) -> type:
        _REGISTRY[kind] = cls
        return cls
    return deco


def create(description: RobotDescription, parent: QWidget | None = None) -> QWidget:
    from robo.console.schematic import biped, diff_drive, generic  # noqa: F401  (registers the built-in kinds)
    cls = _REGISTRY.get(description.kind, generic.GenericSchematic)
    return cls(description, parent)
