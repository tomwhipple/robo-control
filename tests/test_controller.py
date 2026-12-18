"""Controller rules (docs/interfaces.md §2) on the wire, against the fake adapter. No Qt."""
import time

import pytest

import robo_v1_pb2 as pb
from robo.controller import Controller, RobotDescription
from robo.testing.fake_adapter import DEFAULT_DESCRIPTION
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(30)


@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


def wait(pred, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.01)
    return pred()


def connected(wire, role=pb.ROLE_HUMAN, label="test") -> Controller:
    c = Controller(wire.bus(), wire.description, role=role, label=label)
    assert wait(lambda: c.control_state is not None and c.state is not None, 5), "no data from the adapter"
    return c


def take(c: Controller) -> None:
    c.take()
    assert wait(lambda: c.holds_control), "control not granted"


def intents_from(wire, c):
    return [m for m in wire.adapter.messages("cmd/intent") if m.controller_id == c.id]


def run_ticks(c: Controller, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        c.tick()
        time.sleep(0.05)


def test_description_loads():
    d = RobotDescription.load(DEFAULT_DESCRIPTION)
    assert d.id == "rover" and d.kind == "diff_drive"
    assert [c.name for c in d.motion_channels] == ["linear", "angular"]
    assert [c.name for c in d.position_channels] == ["pan"]
    assert d.power["min_v"] == 10.5 and d.power["max_v"] == 12.6
    assert d.actuator("left_wheel").max == 150 and d.sensor("range").warn_below == 80
    assert d.home == {"pan": 0}


def test_description_home():
    base = {"id": "r", "intent_channels": [
        {"name": "linear", "min": -1, "max": 1},
        {"name": "pan", "min": 0, "max": 180, "default": 90, "hold": True},
        {"name": "tilt", "min": -30, "max": 30, "default": 5, "hold": True}]}
    d = RobotDescription.from_dict(dict(base, home={"pan": 400}))
    assert d.home == {"pan": 180, "tilt": 5}     # clamped; a channel not listed homes to its default
    for bad in ({"linear": 0}, {"nope": 1}):
        with pytest.raises(ValueError):
            RobotDescription.from_dict(dict(base, home=bad))


def test_launch_expands_home_from_the_description(tmp_path):
    from robo.launch import Run
    run = Run(tmp_path)
    assert run.expand("pan={home:pan}", {}, {"pan": 0.0}) == "pan=0"
    assert run.expand("{home:pan}", {}, {"pan": -12.5}) == "-12.5"
    with pytest.raises(RuntimeError):
        run.expand("{home:tilt}", {}, {"pan": 0.0})


def test_no_intent_without_control(wire):
    c = connected(wire)
    c.set_motion("linear", 1)
    c.set_motion_engaged(True)
    for _ in range(10):
        assert c.tick() is None
        time.sleep(0.02)
    time.sleep(0.2)
    assert intents_from(wire, c) == []


def test_motion_zero_unless_engaged_and_rearm(wire):
    c = connected(wire)
    c.set_motion("linear", 0.5)
    c.set_motion_engaged(True)          # held through the take: must not move until released once
    take(c)
    assert c.tick().channels["linear"] == 0
    c.set_motion_engaged(False)
    assert c.tick().channels["linear"] == 0
    c.set_motion_engaged(True)
    assert c.tick().channels["linear"] == pytest.approx(0.5)
    assert wait(lambda: any(r.channels["linear"] == pytest.approx(0.5) for r in wire.adapter.relayed))


def test_clamp_to_description(wire):
    c = connected(wire)
    take(c)
    c.set_motion_engaged(False)
    c.tick()
    c.set_motion("linear", 5)
    c.set_motion("angular", -9)
    c.set_position("pan", 500)
    c.set_motion_engaged(True)
    m = c.tick()
    assert m.channels["linear"] == 1.0 and m.channels["angular"] == -1.0 and m.channels["pan"] == 90
    with pytest.raises(KeyError):
        c.set_motion("pan", 1)


def test_position_channel_holds_its_setpoint(wire):
    c = connected(wire)
    take(c)
    assert "pan" not in c.tick().channels      # unset: the robot keeps its own value
    c.set_position("pan", 30)
    for _ in range(3):
        assert c.tick().channels["pan"] == 30
    c.nudge_position("pan", -5)
    assert c.tick().channels["pan"] == 25


def test_stop_three_times_without_event_loop(wire):
    c = connected(wire)                          # does not hold control
    t0 = time.monotonic()
    c.stop("test")
    assert time.monotonic() - t0 < 0.03          # does not block
    assert wait(lambda: len([s for s in wire.adapter.messages("cmd/stop") if s.sender_id == c.id]) == 3)
    stops = [r for r in wire.adapter.received if r.topic == "cmd/stop" and r.msg.sender_id == c.id]
    gaps = [b.t - a.t for a, b in zip(stops, stops[1:])]
    assert all(0.03 < g < 0.2 for g in gaps), gaps
    assert wait(lambda: wire.adapter.stopped)


def test_stop_latch_drops_intents_until_retake(wire):
    c = connected(wire)
    take(c)
    c.set_motion_engaged(False)
    c.tick()
    c.set_motion("linear", 0.4)
    c.set_motion_engaged(True)
    c.tick()
    assert wait(lambda: len(wire.adapter.relayed) > 0)
    c.stop("test", wait=True)
    assert wait(lambda: c.stopped)
    n = len(wire.adapter.relayed)
    run_ticks(c, 0.3)
    assert len(wire.adapter.relayed) == n
    take(c)
    assert wait(lambda: not c.stopped)
    assert c.tick().channels["linear"] == 0      # motion input still held: not re-armed
    c.set_motion_engaged(False)
    c.tick()
    c.set_motion_engaged(True)
    assert c.tick().channels["linear"] == pytest.approx(0.4)
    assert wait(lambda: len(wire.adapter.relayed) > n)


def homes_from(wire, c):
    return [m for m in wire.adapter.messages("cmd/home") if m.controller_id == c.id]


def test_home_needs_control_and_no_stop(wire):
    c = connected(wire)
    assert not c.can_home
    assert c.home() is False                     # not holding control
    take(c)
    assert c.can_home
    assert c.home() is True
    assert wait(lambda: len(homes_from(wire, c)) == 1)
    assert wait(lambda: any(e.code == "HOME" for e in wire.adapter.events))
    c.stop("test", wait=True)
    assert wait(lambda: c.stopped)
    assert not c.can_home and c.home() is False  # a stop is latched
    # The adapter has all three Stops before the re-take: the first one's ControlState is enough for
    # c.stopped, and a Stop the adapter handles after the take latches the stop again.
    assert wait(lambda: len([s for s in wire.adapter.messages("cmd/stop") if s.sender_id == c.id]) == 3)
    take(c)
    assert wait(lambda: not c.stopped)
    assert c.home() is True
    c.release()
    assert wait(lambda: not c.holds_control)
    assert c.home() is False
    assert wait(lambda: len(homes_from(wire, c)) == 2) and c.homes_sent == 2


def test_home_resets_positions_and_disarms(wire):
    c = connected(wire)
    take(c)
    c.set_motion_engaged(False)
    c.tick()
    c.set_position("pan", 50)
    c.set_motion("linear", 0.4)
    c.set_motion_engaged(True)
    assert c.tick().channels["linear"] == pytest.approx(0.4)
    assert wait(lambda: wire.adapter.pan_cmd == 50)
    assert c.home()
    m = c.tick()                                  # the motion input is still held
    assert m.channels["pan"] == 0 and m.channels["linear"] == 0 and m.channels["angular"] == 0
    assert wait(lambda: any(e.code == "HOMED" for e in wire.adapter.events))
    assert wait(lambda: c.at_home)
    c.set_motion("linear", 0.4)
    assert c.tick().channels["linear"] == 0
    c.set_motion_engaged(False)
    c.tick()
    c.set_motion_engaged(True)
    m = c.tick()
    assert m.channels["linear"] == pytest.approx(0.4) and m.channels["pan"] == 0


def test_at_home_follows_state(wire):
    c = connected(wire)
    assert wait(lambda: c.at_home), "the fake starts stopped with the pan centred"
    take(c)
    c.set_position("pan", 50)
    c.tick()
    assert wait(lambda: not c.at_home)
    assert c.home()
    for _ in range(20):
        c.tick()
        time.sleep(0.05)
    assert c.at_home
    codes = [e.code for e in wire.adapter.events if e.code.startswith("HOME")]
    assert codes == ["HOME", "HOMED"], codes


def test_home_from_a_controller_without_control_is_denied_by_the_adapter(wire):
    human = connected(wire, label="human console")
    take(human)
    agent = connected(wire, role=pb.ROLE_AGENT, label="agent")
    assert agent.home() is False                 # the controller does not send it
    agent.bus.publish(agent._keys["cmd/home"], pb.Home(controller_id=agent.id))   # a rogue one is denied
    assert wait(lambda: any(e.code == "HOME_DENIED" for e in wire.adapter.events))
    assert not any(e.code == "HOME" for e in wire.adapter.events)
    assert wire.adapter.firmware.count(("S",)) == 0


def test_state_says_whether_a_command_got_through(wire):
    """State.adapter_instance and motion_commands (docs/interfaces.md §1): same numbers, nothing was commanded."""
    c = connected(wire)
    first = c.state
    assert first.adapter_instance != 0 and first.motion_commands == 1
    rogue = wire.bus()
    for topic, msg in (("cmd/intent", pb.Intent(controller_id="rogue", channels={"linear": 1.0})),
                       ("cmd/home", pb.Home(controller_id="rogue"))):
        rogue.publish(c._keys[topic], msg)
        assert wait(lambda: wire.adapter.messages(topic))
    time.sleep(0.2)                              # a few States later
    assert c.state.motion_commands == 1, "refused commands do not count"
    take(c)
    c.tick()                                     # motion zero: it is a command all the same
    assert wait(lambda: c.state.motion_commands > 1)
    before = c.state.motion_commands
    c.stop("test")
    assert wait(lambda: c.state.motion_commands > before), "a Stop counts"
    assert c.state.adapter_instance == first.adapter_instance


def test_human_preempts_and_agent_is_denied(wire):
    human = connected(wire, label="human console")
    agent = connected(wire, role=pb.ROLE_AGENT, label="agent")
    take(agent)
    take(human)
    assert wait(lambda: not agent.holds_control)
    assert agent.tick() is None
    agent.take()
    assert wait(lambda: any(e.code == "CONTROL_DENIED" for e in wire.adapter.events))
    time.sleep(0.2)
    assert human.holds_control and wire.adapter.holder_id == human.id


def test_shutdown_stops_then_releases(wire):
    c = connected(wire)
    take(c)
    c.shutdown()
    assert wait(lambda: wire.adapter.holder_id == "")
    mine = [r.msg for r in wire.adapter.received
            if (r.topic == "cmd/stop" and r.msg.sender_id == c.id)
            or (r.topic == "control/request" and r.msg.controller_id == c.id)]
    kinds = ["stop" if isinstance(m, pb.Stop) else m.action for m in mine]
    assert kinds[0] == pb.ControlRequest.ACTION_TAKE and kinds.count("stop") == 3
    assert kinds.index("stop") < kinds.index(pb.ControlRequest.ACTION_RELEASE)   # see test_console

