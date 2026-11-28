import threading
import time
import uuid

import pytest

import robo_v1_pb2 as pb
from robo import bus
from robo.testing.wire import free_port


def test_roundtrip_on_loopback(monkeypatch):
    port = free_port()
    monkeypatch.setenv("ROBO_NS", "t_bus")
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
    a = bus.Bus()
    monkeypatch.delenv("ROBO_ZENOH_LISTEN")
    monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
    b = bus.Bus()
    got = threading.Event(); seen = {}
    b.subscribe("t_bus/robot/*/state", lambda k, m: (seen.update(key=k, msg=m), got.set()))
    import time; time.sleep(0.5)
    for _ in range(20):
        a.publish(bus.robot_key("rover", "state"), pb.State(mode="IDLE"))
        if got.wait(0.1):
            break
    assert got.is_set()
    assert seen["key"] == "t_bus/robot/rover/state" and seen["msg"].mode == "IDLE"
    assert seen["msg"].header.source_time_ns > 0 and seen["msg"].header.seq >= 1
    assert bus.topic_of(seen["key"]) == ("rover", "state")
    a.close(); b.close()


def test_two_connectors_reach_each_other_through_a_shared_endpoint(monkeypatch):
    """Console and logger both connect to the adapter; they must still hear each other."""
    port = free_port()
    monkeypatch.setenv("ROBO_NS", "t_bus3")
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
    hub = bus.Bus()
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", "tcp/127.0.0.1:0")
    monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
    a, b = bus.Bus(), bus.Bus()
    got = threading.Event()
    b.subscribe("t_bus3/session/state", lambda k, m: got.set())
    deadline = time.time() + 10
    while time.time() < deadline and not got.is_set():
        a.publish(bus.session_key("state"), pb.SessionState(recording=True))
        got.wait(0.1)
    assert got.is_set()
    for x in (a, b, hub):
        x.close()


# -- close ---------------------------------------------------------------------------------------------
@pytest.mark.timeout(60)
def test_a_session_to_an_unreachable_or_unknown_host_opens_and_closes_promptly(monkeypatch):
    monkeypatch.setenv("ROBO_NS", f"t_close_{uuid.uuid4().hex[:8]}")
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", "tcp/127.0.0.1:0")
    for ep in (f"tcp/127.0.0.1:{free_port()}", "tcp/no-such-host.invalid:7447"):
        t0 = time.monotonic()
        c = bus.Bus(connect=[ep], scouting=False)
        c.subscribe(bus.robot_key("rover", "state"), lambda k, m: None)
        c.close()
        assert time.monotonic() - t0 < 5.0
        c.close()                                    # a second close is a no-op


@pytest.mark.parametrize("text,endpoint", [
    ("", None), ("  ", None), ("rover.local", "tcp/rover.local:7447"), ("rover", "tcp/rover:7447"),
    ("192.168.2.31", "tcp/192.168.2.31:7447"), ("192.168.2.31:8000", "tcp/192.168.2.31:8000"),
    ("[fd00::2]", "tcp/[fd00::2]:7447"), ("[fd00::2]:9", "tcp/[fd00::2]:9"),
    ("tcp/rover.local:7447", "tcp/rover.local:7447"), ("tcp/10.0.0.5", "tcp/10.0.0.5:7447"),
])
def test_robot_endpoint_accepts(text, endpoint):
    assert bus.robot_endpoint(text) == endpoint


@pytest.mark.parametrize("text", ["rover pi", "fd00::2", "host:99999", "host:0", "foo/bar:1", "999.1.1.1",
                                  "a_b", "-x", "[zz]", ":7447", "host:", "tcp/", "rover;rm", "[::1"])
def test_robot_endpoint_rejects(text):
    with pytest.raises(ValueError):
        bus.robot_endpoint(text)


def test_advertised_endpoints():
    assert bus.ROBO_DEFAULT_PORT == 7447
    assert bus.advertised_endpoints(["tcp/[::]:7447"], ["192.168.2.31", "10.0.0.2"]) == [
        "tcp/192.168.2.31:7447", "tcp/10.0.0.2:7447"]
    assert bus.advertised_endpoints(["tcp/0.0.0.0:7447"], []) == ["tcp/127.0.0.1:7447"]
    assert bus.advertised_endpoints(["tcp/127.0.0.1:5000"], ["192.168.2.31"]) == ["tcp/127.0.0.1:5000"]
