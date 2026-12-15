"""Which of a robot's sensors are there, for the console (docs/console.md "A sensor that is not there").

A sensor listed in the robot's description is not proof that it is installed: the console shows nothing about a sensor
until the robot's own data says it is there. For a sensor of the State that is its first real reading: a valid one, and
for a sensor with a value that stands for "nothing" (the rover's `range` reports 999 cm for no echo, and for a sensor
that is gone) one that is not that value. Once seen, a sensor stays seen in this window: a later "no reading" is then
something to show. `reset` forgets it all, for when another robot answers under the same id.
"""
from __future__ import annotations

import math
from typing import Callable, Mapping

import robo_v1_pb2 as pb
from robo.console.mapmodel import MapModel

# What more than `valid` makes a reading real, by sensor name: (state, geometry) -> bool
REAL: dict[str, Callable[[pb.State, Mapping], bool]] = {
    "range": lambda st, geometry: MapModel.echo_cm(st, dict(geometry)) is not None,
}


class SensorsSeen:
    def __init__(self, geometry: Mapping | None = None) -> None:
        self.geometry: Mapping = geometry or {}
        self.names: set[str] = set()

    def __contains__(self, name: str) -> bool:
        return name in self.names

    def note(self, st: pb.State | None) -> set[str]:
        """Takes a State in; the sensors it shows for the first time."""
        new: set[str] = set()
        for s in st.sensors if st is not None else ():
            if s.name in self.names or not s.valid or not math.isfinite(s.value):
                continue
            real = REAL.get(s.name)
            if real is None or real(st, self.geometry):
                new.add(s.name)
        self.names |= new
        return new

    def reset(self) -> None:
        self.names.clear()
