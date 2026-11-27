import socket
import threading
import time
import uuid

import pytest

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


# -- reconnect -----------------------------------------------------------------------------------------
def _port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _hub(ns: str) -> tuple[bus.Bus, str]:
    for _ in range(5):
        ep = f"tcp/127.0.0.1:{_port()}"
        try:
            return bus.Bus(connect=[], scouting=False, listen=[ep]), ep
        except Exception:
            continue
    raise RuntimeError("no free port")


@pytest.fixture
def two_hubs(monkeypatch):
    ns = f"t_rc_{uuid.uuid4().hex[:8]}"
    monkeypatch.setenv("ROBO_NS", ns)
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", "tcp/127.0.0.1:0")
    monkeypatch.delenv("ROBO_ZENOH_CONNECT", raising=False)
    (a, ep_a), (b, ep_b) = _hub(ns), _hub(ns)
    yield ns, a, ep_a, b, ep_b
    a.close()
    b.close()


def _until(pred, timeout: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.02)
    return pred()


def _pump(src: bus.Bus, mode: str, until, timeout: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        src.publish(bus.robot_key("rover", "state"), pb.State(mode=mode))
        if until():
            return True
        time.sleep(0.03)
    return until()



@pytest.mark.timeout(60)
def test_reconnect_moves_every_subscription_and_fences_the_old_session(two_hubs):
    ns, a, ep_a, b, ep_b = two_hubs
    c = bus.Bus(connect=[ep_a], scouting=False)
    got: list[tuple[int, str]] = []
    lock = threading.Lock()

    def cb(_k, m):
        with lock:
            got.append((c.delivering_generation, m.mode))

    c.subscribe(f"{ns}/robot/*/state", cb)
    c.subscribe(f"{ns}/robot/*/state", lambda k, m: None)
    assert _pump(a, "A", lambda: any(mode == "A" for _, mode in got))
    gen = c.reconnect([ep_b], scouting=False)
    assert gen == c.generation == 1 and c.connect == [ep_b] and c.scouting is False
    with lock:
        n_before = len(got)
    assert _pump(b, "B", lambda: any(mode == "B" for _, mode in got))
    for _ in range(30):                                      # the old endpoint keeps talking
        a.publish(bus.robot_key("rover", "state"), pb.State(mode="A"))
        time.sleep(0.01)
    time.sleep(0.3)
    with lock:
        after = got[n_before:]
    assert after and all(mode == "B" and g == 1 for g, mode in after), after
    c.close()


@pytest.mark.timeout(60)
def test_reconnect_waits_for_a_callback_in_flight(two_hubs):
    ns, a, ep_a, b, ep_b = two_hubs
    c = bus.Bus(connect=[ep_a], scouting=False)
    entered, finished = threading.Event(), threading.Event()

    def slow(_k, m):
        if m.mode == "A" and not entered.is_set():
            entered.set()
            time.sleep(0.4)
            finished.set()

    c.subscribe(f"{ns}/robot/*/state", slow)
    assert _pump(a, "A", entered.is_set)
    c.reconnect([ep_b])
    assert finished.is_set()
    c.close()


@pytest.mark.timeout(60)
def test_publish_from_another_thread_during_reconnects(two_hubs):
    ns, a, ep_a, b, ep_b = two_hubs
    seen_b: list[str] = []
    b.subscribe(f"{ns}/robot/*/cmd/intent", lambda k, m: seen_b.append(m.controller_id))
    c = bus.Bus(connect=[ep_a], scouting=False)
    errors: list[BaseException] = []
    stop = threading.Event()

    def ticker():
        while not stop.is_set():
            try:
                c.publish(bus.robot_key("rover", "cmd/intent"), pb.Intent(controller_id="tick"))
                c.publish(bus.robot_key("rover", "cmd/stop"), pb.Stop(sender_id="tick"))
            except BaseException as err:  # noqa: BLE001
                errors.append(err)
            time.sleep(0.005)

    t = threading.Thread(target=ticker)
    t.start()
    for ep in (ep_b, ep_a, ep_b, ep_a, ep_b):
        c.reconnect([ep], scouting=False)
        time.sleep(0.1)
    assert _until(lambda: len(seen_b) > 5)
    stop.set()
    t.join(5)
    assert not t.is_alive() and errors == []
    c.close()


@pytest.mark.timeout(60)
def test_reconnect_to_an_unreachable_or_unknown_host_does_not_block(two_hubs):
    ns, a, ep_a, b, ep_b = two_hubs
    c = bus.Bus(connect=[ep_a], scouting=False)
    got: list[str] = []
    c.subscribe(f"{ns}/robot/*/state", lambda k, m: got.append(m.mode))
    for ep in (f"tcp/127.0.0.1:{_port()}", "tcp/no-such-host.invalid:7447"):
        t0 = time.monotonic()
        c.reconnect([ep], scouting=False)
        assert time.monotonic() - t0 < 3.0
    c.reconnect([ep_b], scouting=False)
    assert _pump(b, "B", lambda: "B" in got)
    t0 = time.monotonic()
    c.close()
    assert time.monotonic() - t0 < 4.0


def test_reconnect_without_endpoint_turns_scouting_on(two_hubs):
    _ns, _a, ep_a, _b, _ep_b = two_hubs
    c = bus.Bus(connect=[ep_a], scouting=False)
    c.reconnect(None)
    assert c.connect == [] and c.scouting is True
    c.close()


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
