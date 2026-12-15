"""robo.testing.wire.free_port: a test that takes several ports before anything listens on them gets different ones
(robo-control#155: three services' endpoints drawn from one xdist worker's slice of 375 ports)."""
from robo.testing import wire


def test_ports_taken_before_anything_listens_are_all_different(monkeypatch):
    monkeypatch.setenv("PYTEST_XDIST_WORKER", "gw5")
    ports = [wire.free_port() for _ in range(64)]
    assert len(set(ports)) == len(ports)
    assert all(21875 <= p < 22250 for p in ports)            # gw5's slice


def test_outside_xdist_the_kernels_ports_are_all_different_too(monkeypatch):
    monkeypatch.delenv("PYTEST_XDIST_WORKER", raising=False)
    ports = [wire.free_port() for _ in range(32)]
    assert len(set(ports)) == len(ports)
