"""A scripted agent-role controller that wanders the fake room, for demos and screenshots."""
from __future__ import annotations

import math
import threading
import time

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.controller import INTENT_HZ, Controller, RobotDescription


class DemoAgent:
    def __init__(self, bus: busmod.Bus, description: RobotDescription) -> None:
        self.c = Controller(bus, description, role=pb.ROLE_AGENT, label="demo agent")
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="demo-agent", daemon=True)

    def start(self) -> "DemoAgent":
        self._thread.start()
        return self

    def _blocked(self) -> bool:
        st = self.c.state
        return st is not None and (st.mode == "BLOCKED" or "BLOCKED" in st.flags)

    def _run(self) -> None:
        turning_until = 0.0
        next_take = 0.0
        t0 = time.monotonic()
        while not self._stop.wait(1 / INTENT_HZ):
            now = time.monotonic()
            free = self.c.control_state is not None and not self.c.control_state.holder_id
            if (not self.c.wants_control or free) and now >= next_take:
                self.c.take()
                next_take = now + 1.0
            if self._blocked():  # drive until the firmware's stand-off refuses, then turn away
                turning_until = now + 1.4
            if now < turning_until:
                lin, ang = 0.0, 0.7
            else:
                lin, ang = 0.55, 0.25 * math.sin((now - t0) * 0.7)
            self.c.set_motion("linear", lin)
            self.c.set_motion("angular", ang)
            self.c.set_motion_engaged(True)
            if self.c.description.channel("pan"):
                self.c.set_position("pan", 45 * math.sin((now - t0) * 0.5))
            if not self.c.armed:
                self.c.set_motion_engaged(False)
            self.c.tick(now)

    def close(self) -> None:
        self._stop.set()
        self._thread.join(1)
        self.c.shutdown("demo agent closed")
