import threading

import robo_v1_pb2 as pb
from robo import bus


def test_roundtrip_on_loopback(monkeypatch):
    import socket
    s = socket.socket(); s.bind(("127.0.0.1", 0)); port = s.getsockname()[1]; s.close()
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
    import socket, time
    s = socket.socket(); s.bind(("127.0.0.1", 0)); port = s.getsockname()[1]; s.close()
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
