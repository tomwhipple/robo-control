"""Arming and the biped's channels, by the controller rules (robo/controller.py), asserted on what the biped's
adapter (its stand-in, robo/testing/fake_biped.py, which follows bipedd's arm-edge rule) receives. No Qt."""
import time

import pytest

import robo_v1_pb2 as pb
from robo.console.gamepad import PadCommand
from robo.console.inputs import ChannelRoles, InputMixer, KeyboardState
from robo.controller import ARM_CONFIRM_S, Controller, RobotDescription, home_timeout_s
from robo.testing.fake_adapter import DEFAULT_DESCRIPTION as ROVER
from robo.testing.fake_biped import DEFAULT_DESCRIPTION as BIPED, FakeBiped
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(40)


@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch, BIPED, adapter_cls=FakeBiped).start()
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
    """Take control, then tick until the adapter has recorded this hold's first `arm` (set by the first
    State after the grant)."""
    c.take()
    assert wait(lambda: c.holds_control), "control not granted"
    assert tick_until(c, lambda: not c.arm_status().waiting), "the first arm was not recorded"


def mine(wire, c):
    return [m for m in wire.adapter.messages("cmd/intent") if m.controller_id == c.id]


def relayed(wire, c):
    return [r for r in wire.adapter.relayed if r.controller_id == c.id]


def ticks(c: Controller, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        c.tick()
        time.sleep(0.05)


def tick_until(c: Controller, pred, timeout: float = 4.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        c.tick()
        if pred():
            return True
        time.sleep(0.05)
    return pred()


def codes(wire, *which):
    return [e.code for e in wire.adapter.events if e.code in which]


def armed_by(wire, c) -> Controller:
    """c takes control and arms the robot; the adapter's L is 1 and the State says ARMED."""
    take(c)
    c.tick()
    assert c.set_arm(True)
    assert tick_until(c, lambda: wire.adapter.L and c.arm_status().robot_armed), "the robot did not arm"
    return c


def test_the_description_names_the_arm_channel_and_no_input_role_is_it():
    d = RobotDescription.load(BIPED)
    assert d.arm_channel is not None and d.arm_channel.hold and d.home["arm"] == 0 and d.home["crouch"] == 1.0
    roles = ChannelRoles.of(d)
    assert (roles.forward, roles.turn, roles.strafe, roles.aim) == ("vx", "wz", "vy", "crouch")
    # Even a description whose only position channel is `arm` gets no aim: the pad and Q/E never reach it.
    only_arm = RobotDescription.from_dict({"id": "x", "intent_channels": [
        {"name": "vx", "min": -1, "max": 1}, {"name": "arm", "min": 0, "max": 1, "hold": True}]})
    assert ChannelRoles.of(only_arm).aim is None
    rover = RobotDescription.load(ROVER)
    assert rover.arm_channel is None
    assert ChannelRoles.of(rover) == ChannelRoles("linear", "angular", "pan", 1.0, None)
    assert [c.key_fraction for c in rover.channels] == [1.0, 1.0, 1.0]          # the rover's keys unchanged
    assert [d.channel(n).key_fraction for n in ("vx", "vy", "wz")] == [0.6, 0.8, 0.5]


def test_no_arm_goes_out_until_a_state_after_the_grant(wire):
    """The robot is armed by a person, who lets go. Its States (ARMED) reach this controller before its
    take; then the robot benches itself while no State is heard. The take's Intents carry no `arm` at all
    until the first State after the grant, which says BENCHED: the first `arm` sent is 0, as the robot."""
    armed_by(wire, connected(wire, label="person")).release()
    assert wait(lambda: wire.adapter.holder_id == "")
    c = connected(wire)
    assert wait(lambda: c.state is not None and "ARMED" in c.state.flags), "an ARMED State before the take"
    wire.adapter.state_paused = True
    time.sleep(0.15)                       # States already on their way arrive
    wire.adapter.bench_self("DISARMED_FALL", "torso past 45 deg")
    assert wait(lambda: not wire.adapter.L, 4), "the adapter benched it"
    c.take()
    assert wait(lambda: c.holds_control)
    assert c.arm_status().waiting and c.arm_status().setpoint is None and not c.can_arm
    assert c.set_arm(True) is False and c.set_arm(False) is False
    ticks(c, 0.4)
    sent = mine(wire, c)
    assert sent and all("arm" not in m.channels for m in sent), "an arm value before a State after the grant"
    assert c.home() and "arm" not in c.tick().channels, "HOME leaves an unknown arm unknown"
    wire.adapter.state_paused = False
    assert tick_until(c, lambda: not c.arm_status().waiting), "the first arm sent was not recorded"
    first = next(m for m in mine(wire, c) if "arm" in m.channels)
    assert first.channels["arm"] == 0.0, "the State before the grant (ARMED) was used"
    assert c.can_arm


def test_an_armed_robot_is_taken_at_1_and_disarm_is_an_edge(wire):
    armed_by(wire, connected(wire, label="person")).release()
    assert wait(lambda: wire.adapter.holder_id == "")
    c = connected(wire)
    take(c)
    ticks(c, 0.3)
    first = next(m for m in mine(wire, c) if "arm" in m.channels)
    assert first.channels["arm"] == 1.0
    assert codes(wire, "ARMED", "BENCHED") == ["ARMED"], "the take armed or benched"
    assert c.set_arm(False)
    # The adapter drops L before it records BENCHED: wait for the event, not the level.
    assert tick_until(c, lambda: codes(wire, "ARMED", "BENCHED") == ["ARMED", "BENCHED"]), "DISARM is a 1 -> 0 edge"
    assert not wire.adapter.L


def test_a_lost_and_regained_lease_waits_for_a_state_again(wire):
    c = connected(wire)
    take(c)
    ticks(c, 0.2)
    other = connected(wire, label="other")
    take(other)
    assert wait(lambda: not c.holds_control)
    wire.adapter.state_paused = True
    time.sleep(0.15)
    other.release()
    assert wait(lambda: wire.adapter.holder_id == "")
    c.take()
    assert wait(lambda: c.holds_control)
    n = len(mine(wire, c))
    ticks(c, 0.3)
    assert all("arm" not in m.channels for m in mine(wire, c)[n:])
    wire.adapter.state_paused = False
    assert tick_until(c, lambda: c.arm_status().setpoint == 0.0)


def test_an_adapter_restart_loses_the_hold_and_the_retake_starts_from_the_robot(wire):
    """A restarted adapter has no holder and adopts a running robot as armed: this controller's hold is
    gone (it sends nothing), and taking control again starts from the first State after the grant: 1."""
    c = connected(wire)
    take(c)
    ticks(c, 0.2)
    assert c.arm_status().setpoint == 0.0
    wire.adapter.adopt_armed()
    assert wait(lambda: not c.holds_control), "the restarted adapter's ControlState has no holder"
    assert c.tick() is None
    take(c)
    assert c.arm_status().setpoint == 1.0
    assert c.set_arm(False)
    assert tick_until(c, lambda: not wire.adapter.L), "DISARM benches it"


def test_armed_against_a_record_of_0_disarm_still_benches(wire):
    """What the lease rules out, made to happen: the robot armed while this controller's record is 0.
    The setpoint does not follow it up (that could re-arm a robot just benched); after ARM_CONFIRM_S
    the controller says it is out of step, and DISARM sends STOP."""
    c = connected(wire)
    take(c)
    ticks(c, 0.2)
    wire.adapter.raise_level_unseen()
    assert tick_until(c, lambda: c.arm_status().robot_armed)
    assert not c.arm_status().out_of_step
    assert tick_until(c, lambda: c.arm_status().out_of_step, ARM_CONFIRM_S + 2)
    assert all(m.channels.get("arm", 0.0) == 0.0 for m in mine(wire, c)), "it never sent 1"
    assert c.set_arm(False)
    assert wait(lambda: [s for s in wire.adapter.messages("cmd/stop") if s.sender_id == c.id])
    assert wait(lambda: not wire.adapter.L), "the STOP benched it"


def test_the_first_intent_after_a_take_carries_the_robots_own_arm_state(wire):
    c = connected(wire)
    take(c)
    first = c.tick()
    assert first.channels["arm"] == 0.0, "the robot is benched: the take starts from 0"
    assert wait(lambda: relayed(wire, c))
    c2 = armed_by(wire, connected(wire, label="second"))      # a person takes over and arms it
    assert wait(lambda: not c.holds_control)
    c2.release()
    assert wait(lambda: wire.adapter.holder_id == "")
    assert wire.adapter.L, "release keeps the arm level (the firmware's watchdog stands the robot)"
    n_benched = len(codes(wire, "BENCHED"))
    take(c)          # waits for the first State after the grant
    assert c.arm_status().robot_armed
    assert c.tick().channels["arm"] == 1.0, "the robot is armed: the take starts from 1, not an edge"
    ticks(c, 0.4)
    assert all(m.channels["arm"] == 1.0 for m in mine(wire, c)[-5:])
    assert wire.adapter.L and len(codes(wire, "BENCHED")) == n_benched, "taking control did not bench it"


def test_arm_and_disarm_put_the_channel_on_the_wire(wire):
    c = connected(wire)
    assert not c.can_arm and c.set_arm(True) is False         # not holding control: nothing changes
    take(c)
    assert c.can_arm
    c.tick()
    assert c.set_arm(True)
    assert c.tick().channels["arm"] == 1.0
    assert wait(lambda: wire.adapter.L)
    assert tick_until(c, lambda: c.arm_status().robot_armed)
    assert codes(wire, "ARMED", "BENCHED") == ["ARMED"]
    assert c.set_arm(False)
    assert c.tick().channels["arm"] == 0.0
    # The adapter drops L before it records BENCHED: wait for the event, not the level.
    assert wait(lambda: codes(wire, "ARMED", "BENCHED") == ["ARMED", "BENCHED"]), codes(wire, "ARMED", "BENCHED")
    assert not wire.adapter.L
    assert tick_until(c, lambda: c.arm_status().robot_armed is False)


def test_no_generic_position_input_reaches_arm(wire):
    c = connected(wire)
    take(c)
    for call in (lambda: c.set_position("arm", 1), lambda: c.nudge_position("arm", 1)):
        with pytest.raises(KeyError):
            call()
    mixer = InputMixer(c)
    kb = KeyboardState()
    for _ in range(40):                     # Q, then E: the aim is crouch
        mixer.nudge_aim(1)
        mixer.nudge_aim(-1)
        pad = PadCommand(pan_rate=90.0, forward=1.0, turn=1.0, strafe=1.0, engaged=True)
        mixer.apply(kb, True, pad, 0.05)
        c.tick()
    assert all(m.channels["arm"] == 0.0 for m in mine(wire, c))
    assert not wire.adapter.L and codes(wire, "ARMED") == []


def test_an_agent_never_arms(wire):
    agent = connected(wire, role=pb.ROLE_AGENT, label="agent")
    take(agent)
    agent.tick()
    assert not agent.can_arm and agent.set_arm(True) is False
    ticks(agent, 0.3)
    assert all(m.channels["arm"] == 0.0 for m in mine(wire, agent))
    assert not wire.adapter.L


def test_when_the_robot_benches_itself_the_setpoint_follows_and_the_next_arm_is_an_edge(wire):
    c = armed_by(wire, connected(wire))
    wire.adapter.bench_self("DISARMED_FALL", "torso past 45 deg")
    # bipedd drops L 1.5 s after it rose; the State loses ARMED; the controller's setpoint follows.
    assert tick_until(c, lambda: c.arm_status().setpoint == 0.0, 4.0)
    st = c.arm_status()
    assert st.self_benched and st.robot_armed is False
    assert "DISARMED_FALL" in st.reason, st
    seq = c.tick().header.seq
    assert wait(lambda: [m for m in mine(wire, c) if m.header.seq == seq])
    assert [m for m in mine(wire, c) if m.header.seq == seq][0].channels["arm"] == 0.0
    assert c.set_arm(True)
    assert tick_until(c, lambda: wire.adapter.L), "the next ARM is a fresh 0->1 edge"
    assert not c.arm_status().self_benched


def test_a_refused_arm_falls_back_to_zero(wire):
    c = connected(wire)
    take(c)
    c.tick()
    wire.adapter.refuse_next_arm = ("REFUSED_NO_CAL", "no as-built calibration in NVS")
    assert c.set_arm(True)
    assert c.arm_status().pending
    assert tick_until(c, lambda: c.arm_status().setpoint == 0.0, 4.0)
    st = c.arm_status()
    assert st.self_benched and not st.pending and "REFUSED_NO_CAL" in st.reason


def test_an_arm_the_robot_never_answers_falls_back_to_zero(wire):
    """During a servo reset the adapter relays no Intent, so an ARM never arrives: it is not left at 1."""
    wire.adapter.home_s = 30.0
    c = connected(wire)
    take(c)
    c.tick()
    assert c.home()
    assert c.set_arm(True)
    t0 = time.monotonic()
    assert tick_until(c, lambda: c.arm_status().setpoint == 0.0, ARM_CONFIRM_S + 2)
    assert time.monotonic() - t0 >= ARM_CONFIRM_S - 0.1
    assert not wire.adapter.L


def test_home_carries_arm_zero_and_crouch_home_and_benches(wire):
    c = armed_by(wire, connected(wire))
    c.set_position("crouch", 0.7)
    assert c.tick().channels["crouch"] == pytest.approx(0.7)
    assert c.home()
    m = c.tick()
    assert m.channels["arm"] == 0.0 and m.channels["crouch"] == 1.0
    assert all(m.channels[ch.name] == 0.0 for ch in c.description.motion_channels)
    assert wait(lambda: "HOMED" in codes(wire, "HOMED"), 4)
    assert not wire.adapter.L and codes(wire, "HOME", "HOMED") == ["HOME", "HOMED"]
    assert tick_until(c, lambda: c.at_home)
    assert not c.arm_status().self_benched, "a bench the operator asked for is not the robot benching itself"
    assert wait(lambda: c.info is not None, 3)
    assert c.home_timeout_s() == pytest.approx(wire.adapter.home_timeout_s)


def test_a_stop_benches_and_the_retake_starts_from_the_robot(wire):
    c = armed_by(wire, connected(wire))
    c.stop("test", wait=True)
    assert wait(lambda: c.stopped and not wire.adapter.L)
    assert wait(lambda: len([s for s in wire.adapter.messages("cmd/stop") if s.sender_id == c.id]) == 3)
    assert not c.can_arm and c.set_arm(True) is False
    assert c.arm_status().setpoint == 0.0
    take(c)
    assert wait(lambda: not c.stopped)
    assert c.tick().channels["arm"] == 0.0
    assert not c.arm_status().self_benched


def test_motion_stays_zero_until_neutral_on_every_biped_channel(wire):
    c = connected(wire)
    for name, v in (("vx", 0.3), ("vy", 0.2), ("wz", 0.5)):
        c.set_motion(name, v)
    c.set_motion_engaged(True)            # held through the take
    take(c)
    m = c.tick()
    assert all(m.channels[n] == 0.0 for n in ("vx", "vy", "wz"))
    c.set_motion_engaged(False)
    c.tick()
    c.set_motion_engaged(True)
    m = c.tick()
    assert (m.channels["vx"], m.channels["vy"], m.channels["wz"]) == pytest.approx((0.3, 0.2, 0.5))
    assert wait(lambda: any(r.channels["vy"] == pytest.approx(0.2) for r in relayed(wire, c)))


def test_keys_and_pad_drive_vx_vy_wz_and_crouch(wire):
    c = connected(wire)
    take(c)
    mixer = InputMixer(c, max_speed=0.6)
    kb = KeyboardState()
    mixer.apply(kb, True, None, 0.05)
    c.tick()                               # neutral once
    kb.press("forward")
    kb.press("strafe_left")
    mixer.apply(kb, True, None, 0.05)
    m = c.tick()
    # A key asks for max speed x the channel's key_scale of its range (the description's), Shift for key_scale.
    assert m.channels["vx"] == pytest.approx(0.6 * 0.6 * 0.7)
    assert m.channels["vy"] == pytest.approx(0.6 * 0.8 * 0.25)
    kb.shift = True
    kb.release("strafe_left")
    kb.press("strafe_right")
    kb.press("right")
    mixer.apply(kb, True, None, 0.05)
    m = c.tick()
    assert (m.channels["vx"], m.channels["vy"], m.channels["wz"]) == pytest.approx((0.6 * 0.7, -0.8 * 0.25, -0.5))
    kb.clear()
    pad = PadCommand(engaged=True, forward=-1.0, turn=0.5, strafe=-1.0)
    mixer.apply(kb, True, pad, 0.05)
    m = c.tick()
    # The pad is proportional, scaled by max speed only.
    assert (m.channels["vx"], m.channels["wz"], m.channels["vy"]) == pytest.approx((-0.6 * 0.4, 0.3, -0.6 * 0.25))
    mixer.apply(kb, True, PadCommand(), 0.05)
    c.tick()
    mixer.nudge_aim(-1)                   # E: crouch down 1/36 of its 0.4 span
    assert c.tick().channels["crouch"] == pytest.approx(1.0 - 0.4 / 36)
    mixer.apply(kb, True, PadCommand(pan_rate=-90.0), 0.5)      # the pad's aim buttons: half the span a second
    assert c.tick().channels["crouch"] == pytest.approx(1.0 - 0.4 / 36 - 0.1)
    assert wait(lambda: any(r.channels["crouch"] == pytest.approx(1.0 - 0.4 / 36 - 0.1) for r in relayed(wire, c)))
    assert all(r.channels["arm"] == 0.0 for r in relayed(wire, c))


def test_home_timeout_comes_from_the_adapters_info():
    assert home_timeout_s(None) == 3.0
    assert home_timeout_s(pb.Info(limits={"home_timeout_ms": "20000"})) == 20.0
    assert home_timeout_s(pb.Info(limits={"home_timeout_ms": "soon"})) == 3.0
