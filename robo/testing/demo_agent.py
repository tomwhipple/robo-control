"""A scripted agent-role controller that wanders the fake room, for demos and screenshots."""
from __future__ import annotations

import math
import threading
import time

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.controller import INTENT_HZ, Controller, RobotDescription


class DemoAgent:
    # Its own stop rule: nothing stops the rover for range (the firmware only slows forward motion), so
    # the demo turns away when the range sensor, wherever the head points, sees something this near.
    stop_cm = 60.0

    def __init__(self, bus: busmod.Bus, description: RobotDescription) -> None:
        self.c = Controller(bus, description, role=pb.ROLE_AGENT, label="demo agent")
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="demo-agent", daemon=True)

    def start(self) -> "DemoAgent":
        self._thread.start()
        return self

    def _too_close(self) -> bool:
        st = self.c.state
        rng = next((s.value for s in st.sensors if s.name == "range" and s.valid), None) if st else None
        return rng is not None and rng < self.stop_cm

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
            if self._too_close():  # drive until something is this near, then turn away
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
