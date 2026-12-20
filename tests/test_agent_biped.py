"""The agent interface's drive tool on the biped (docs/agent.md): the description's channels, capped; never
`arm`; a benched robot refused. Asserted on what the biped's adapter (robo/testing/fake_biped.py) receives."""
import time

import pytest

import robo_v1_pb2 as pb
from robo.agent import mcp
from robo.agent.interface import AgentInterface, Bus
from robo.controller import Controller
from robo.testing.fake_biped import DEFAULT_DESCRIPTION as BIPED, FakeBiped
from robo.testing.patience import HARD_WAIT_S
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(60)


def wait(pred, timeout=HARD_WAIT_S):     # a wait for a state: it ends when the state is there; the limit is a failure path
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.01)
    return pred()


@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch, BIPED, adapter_cls=FakeBiped).start()
    yield w
    w.close()


@pytest.fixture
def agent(wire):
    a = AgentInterface(Bus(mode="env"), label="test agent", descriptions=[BIPED])
    a.link("biped")
    assert wait(lambda: a.link("biped").controller.control_state is not None
                and a.link("biped").controller.state is not None, 5)
    yield a
    a.close()


def call(agent, tool, args):
    fn = {t.name: t.handler for t in agent.tools()}[tool]
    try:
        return fn(args, mcp.Call(request_id=1))
    except mcp.ToolError as err:
        return mcp.Result([mcp.text(str(err))], is_error=True)


def body(result) -> str:
    return "\n".join(c["text"] for c in result.content if c["type"] == "text")


def agents(wire, agent, topic="cmd/intent"):
    rid = agent.link("biped").controller.id
    return [r.msg for r in list(wire.adapter.received) if r.topic == topic
            and (getattr(r.msg, "controller_id", None) or getattr(r.msg, "sender_id", None)) == rid]


def armed_by_a_person(wire, agent) -> Controller:
    """A person takes control in a console, arms the robot and lets go: it stands, armed."""
    c = Controller(wire.bus(), wire.description, role=pb.ROLE_HUMAN, label="console")
    assert wait(lambda: c.control_state is not None and c.state is not None, 5)
    c.take()
    assert wait(lambda: c.holds_control)
    end = time.monotonic() + HARD_WAIT_S
    while time.monotonic() < end and not c.can_arm:
        c.tick()
        time.sleep(0.05)
    assert c.set_arm(True)
    end = time.monotonic() + HARD_WAIT_S
    while time.monotonic() < end and not (wire.adapter.L and c.arm_status().robot_armed):
        c.tick()
        time.sleep(0.05)
    assert wire.adapter.L
    c.release()
    assert wait(lambda: wire.adapter.holder_id == "")
    # The agent judges by its own copy of the robot's word, which comes over the bus after the adapter has changed: a drive asked
    # before then is refused as held by the console.
    seen = agent.link("biped").controller
    assert wait(lambda: seen.control_state.holder_id == "" and seen.arm_status().robot_armed)
    return c


def test_a_benched_biped_is_refused_and_nothing_is_sent(wire, agent):
    r = call(agent, "drive", {"robot": "biped", "channels": {"vx": 0.2}, "seconds": 0.5})
    assert r.is_error and "not armed" in body(r) and "ARM button" in body(r), body(r)
    assert not agents(wire, agent, "control/request") and not agents(wire, agent)


def test_arm_is_never_the_agents(wire, agent):
    armed_by_a_person(wire, agent)
    for args in ({"channels": {"arm": 1}}, {"channels": {"arm": 0, "vx": 0.1}}):
        r = call(agent, "drive", {"robot": "biped", "seconds": 0.3, **args})
        assert r.is_error and "arm" in body(r) and "person" in body(r), body(r)
    assert not agents(wire, agent, "control/request") and not agents(wire, agent)


def test_the_agent_walks_an_armed_biped_on_its_channels_capped_and_never_touches_arm(wire, agent):
    armed_by_a_person(wire, agent)
    r = call(agent, "drive", {"robot": "biped", "seconds": 1.0,
                              "channels": {"vx": 0.6, "vy": -0.1, "wz": 0.9, "crouch": 0.8}})
    assert not r.is_error and r.structured["outcome"] == "done", body(r)
    assert "vx capped to 0.35" in body(r) and "wz capped to 0.6" in body(r)
    sent = agents(wire, agent)
    moving = [m for m in sent if m.channels["vx"]]
    assert moving and all(m.channels["vx"] == pytest.approx(0.35) and m.channels["vy"] == pytest.approx(-0.1)
                          and m.channels["wz"] == pytest.approx(0.6) and m.channels["crouch"] == pytest.approx(0.8)
                          for m in moving)
    # The take started from the robot (armed): no `arm` until a State after the grant, then 1, so the
    # adapter saw no edge.
    assert any("arm" in m.channels for m in sent)
    assert all(m.channels.get("arm", 1.0) == 1.0 for m in sent)
    assert [e.code for e in wire.adapter.events if e.code in ("ARMED", "BENCHED")] == ["ARMED"]
    assert sent[-1].channels["vx"] == 0 and wait(lambda: wire.adapter.holder_id == "")


def test_an_unknown_channel_is_refused_with_the_robots_channels(wire, agent):
    armed_by_a_person(wire, agent)
    r = call(agent, "drive", {"robot": "biped", "seconds": 0.3, "linear": 0.3})
    assert r.is_error and "no `linear` channel" in body(r) and "vx" in body(r) and "arm" not in body(r).split(
        "channels are")[1], body(r)


def test_a_fall_ends_the_agents_walk(wire, agent):
    armed_by_a_person(wire, agent)
    import threading
    threading.Timer(0.4, lambda: wire.adapter.bench_self("DISARMED_FALL", "torso past 45 deg")).start()
    r = call(agent, "drive", {"robot": "biped", "seconds": 4.0, "channels": {"vx": 0.2}})
    assert r.is_error and r.structured["outcome"] == "unfit" and "not armed" in body(r), body(r)
    # The adapter drops L and then says BENCHED, on its own thread: the second event is waited for, not
    # assumed to be there the moment L reads 0 (robo-control#155: it was not, on a loaded machine).
    def armed_and_benched():
        return [e.code for e in list(wire.adapter.events) if e.code in ("ARMED", "BENCHED")]

    assert wait(lambda: not wire.adapter.L)
    assert wait(lambda: len(armed_and_benched()) >= 2)
    assert armed_and_benched() == ["ARMED", "BENCHED"]
