"""Test helper: a private bus namespace on a loopback TCP endpoint with a fake adapter listening on it."""
from __future__ import annotations

import os
import random
import socket
import uuid
from collections import deque
from pathlib import Path

from robo import bus as busmod
from robo.controller import RobotDescription
from robo.testing.fake_adapter import DEFAULT_DESCRIPTION, FakeAdapter


_GIVEN: deque[int] = deque(maxlen=64)     # the ports this process handed out last, newest last


def free_port() -> int:
    """A loopback TCP port nobody listens on right now, and not one of the last 64 this process handed out.

    Under pytest-xdist each worker (gw0, gw1, ...) draws from its own slice of 20000-32000, below
    every kernel's ephemeral range, so two workers cannot pick the same port between the probe and
    the bind; otherwise the kernel picks one. A test that takes several ports before anything listens
    on them (three services' endpoints) would otherwise get the same one twice about once in 125
    draws of three from a slice of 375, and two of its processes would then share an endpoint
    (robo-control#155)."""
    w = os.environ.get("PYTEST_XDIST_WORKER", "")
    if w.startswith("gw") and w[2:].isdigit():
        width = 12000 // 32
        lo = 20000 + (int(w[2:]) % 32) * width
        for _ in range(200):
            port = random.randrange(lo, lo + width)
            if port in _GIVEN:
                continue
            with socket.socket() as s:
                try:
                    s.bind(("127.0.0.1", port))
                except OSError:
                    continue
            _GIVEN.append(port)
            return port
    for _ in range(20):
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            port = s.getsockname()[1]
        if port not in _GIVEN:
            break
    _GIVEN.append(port)
    return port


class Wire:
    """Construct with pytest's monkeypatch; every Bus made after start() connects to the adapter."""

    def __init__(self, monkeypatch, description: str | Path = DEFAULT_DESCRIPTION, *,
                 adapter_cls: type[FakeAdapter] = FakeAdapter, **adapter_kw) -> None:
        """adapter_cls: the fake adapter to run (robo.testing.fake_biped.FakeBiped for the biped)."""
        self.mp = monkeypatch
        self.adapter_cls = adapter_cls
        self.port = free_port()
        self.ns = f"t_{uuid.uuid4().hex[:10]}"
        self.endpoint = f"tcp/127.0.0.1:{self.port}"
        self.description = RobotDescription.load(description)
        self._adapter_kw = adapter_kw
        self.buses: list[busmod.Bus] = []
        self.extra: list[FakeAdapter] = []

    def start(self) -> "Wire":
        mp = self.mp
        mp.setenv("ROBO_NS", self.ns)
        mp.setenv("ROBO_ZENOH_SCOUTING", "0")
        mp.delenv("ROBO_ZENOH_CONNECT", raising=False)
        for attempt in range(5):
            mp.setenv("ROBO_ZENOH_LISTEN", self.endpoint)
            try:
                self.adapter_bus = busmod.Bus()
                break
            except Exception:
                # The port picked by free_port() can be taken before Zenoh binds it.
                if attempt == 4:
                    raise
                self.port = free_port()
                self.endpoint = f"tcp/127.0.0.1:{self.port}"
        mp.setenv("ROBO_ZENOH_LISTEN", "tcp/127.0.0.1:0")
        mp.setenv("ROBO_ZENOH_CONNECT", self.endpoint)
        self.adapter = self.adapter_cls(self.description, self.adapter_bus, **self._adapter_kw).start()
        return self

    def another_adapter(self, **adapter_kw) -> tuple[FakeAdapter, str]:
        """A second fake adapter, same namespace and robot id, listening on its own loopback endpoint
        that nothing connects to: (adapter, endpoint)."""
        for attempt in range(5):
            endpoint = f"tcp/127.0.0.1:{free_port()}"
            try:
                b = busmod.Bus(connect=[], scouting=False, listen=[endpoint])
                break
            except Exception:
                if attempt == 4:
                    raise
        self.buses.append(b)
        adapter = self.adapter_cls(self.description, b, **adapter_kw).start()
        self.extra.append(adapter)
        return adapter, endpoint

    def env(self) -> dict[str, str]:
        return {"ROBO_NS": self.ns, "ROBO_ZENOH_SCOUTING": "0", "ROBO_ZENOH_CONNECT": self.endpoint,
                "ROBO_ZENOH_LISTEN": "tcp/127.0.0.1:0"}

    def bus(self) -> busmod.Bus:
        b = busmod.Bus()
        self.buses.append(b)
        return b

    def close(self) -> None:
        self.adapter.close()
        for a in self.extra:
            a.close()
        for b in self.buses:
            try:
                b.close()
            except Exception:
                pass
        self.adapter_bus.close()
