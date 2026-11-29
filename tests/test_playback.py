"""Playback's rules on the wire (the fake adapter), and the session reader. The replay in the real simulated
stack is tests/test_playback_sim.py."""
import threading
import time

import pytest

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.autonomy import runner as rn
from robo.controller import Controller
from robo.logger.synth import write_demo_session
from robo.playback import compare
from robo.playback.__main__ import parser, runner_args
from robo.playback.replay import TAIL_S, Replay
from robo.playback.session import Script, SessionError, load
from robo.testing.fake_adapter import DEFAULT_DESCRIPTION
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(60)


def wait(pred, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.02)
    return pred()


@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


def script(*steps, robot="rover") -> Script:
    """steps: (t, channels)"""
    s = Script(robot=robot, controller_id="recorded")
    for t, ch in steps:
        s.times.append(t)
        s.channels.append(ch)
    return s


class Run:
    """The playback runner on its own thread, attached to the wire's fake adapter by --endpoint."""

    def __init__(self, wire, sc, *argv):
        args = parser().parse_args(["unused", "--endpoint", wire.endpoint, "--namespace", wire.ns,
                                    "--description", str(DEFAULT_DESCRIPTION), *argv])
        self.replay = Replay(sc)
        self.lines: list[str] = []
        ra = runner_args(args, self.replay)
        self.r = rn.build(self.replay, ra, speed=rn.HARD_MAX, turn_max=rn.HARD_MAX, out=self.lines.append)
        wire.buses.append(self.r.bus)
        self.code = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        self.code = self.r.run()

    def join(self, timeout=15.0):
        self.thread.join(timeout)
        assert not self.thread.is_alive(), "the runner did not end"
        return self.code

    @property
    def id(self):
        return self.r.c.id


def relayed(wire, cid):
    return [r for r in wire.adapter.relayed if r.controller_id == cid]


def requests(wire, cid, action):
    return [m for m in wire.adapter.messages("control/request") if m.controller_id == cid and m.action == action]


LONG = script((0.0, {"linear": 0.0, "angular": 0.0}), (0.5, {"linear": 0.3, "angular": 0.0, "pan": 20.0}),
              (60.0, {"linear": 0.0, "angular": 0.0}))


def test_the_commands_arrive_at_their_recorded_times_through_the_controller(wire):
    sc = script((0.0, {"linear": 0.0, "angular": 0.0}), (1.0, {"linear": 0.3, "angular": 0.0, "pan": 20.0}),
                (2.5, {"linear": 0.0, "angular": 0.4, "pan": 20.0}), (3.5, {"linear": 0.0, "angular": 0.0}))
    run = Run(wire, sc)
    assert run.join() == rn.EXIT_OK
    mine = [r for r in relayed(wire, run.id) if r.channels]
    first = next(r.t for r in mine if r.channels.get("linear", 0) > 0.29)
    turn = next(r.t for r in mine if r.channels.get("angular", 0) > 0.39)
    assert abs((turn - first) - 1.5) < 0.2
    assert max(r.channels["linear"] for r in mine) == pytest.approx(0.3)
    assert any(r.channels.get("pan") == pytest.approx(20.0) for r in mine)
    # The normal end: take once, HOME, RELEASE, with control free afterwards.
    assert len(requests(wire, run.id, pb.ControlRequest.ACTION_TAKE)) == 1
    assert len(wire.adapter.messages("cmd/home")) == 1
    assert wait(lambda: len(requests(wire, run.id, pb.ControlRequest.ACTION_RELEASE)) == 1)
    assert wire.adapter.holder_id == ""
    assert run.replay.duration_s == pytest.approx(3.5 + TAIL_S)


def test_a_recorded_command_above_the_hard_cap_is_capped(wire):
    sc = script((0.0, {"linear": 0.0}), (0.3, {"linear": 1.0, "angular": -1.0}), (1.5, {"linear": 0.0}))
    run = Run(wire, sc)
    assert run.join() == rn.EXIT_OK
    mine = [r.channels for r in relayed(wire, run.id)]
    assert max(c.get("linear", 0) for c in mine) <= rn.HARD_MAX + 1e-6
    assert min(c.get("angular", 0) for c in mine) >= -rn.HARD_MAX - 1e-6


def test_a_human_taking_control_ends_it_for_good(wire):
    run = Run(wire, LONG)
    assert wait(lambda: any(r.channels.get("linear", 0) > 0 for r in relayed(wire, run.id)), 8)
    human = Controller(wire.bus(), wire.description, role=pb.ROLE_HUMAN, label="console")
    assert wait(lambda: human.control_state is not None)
    human.take()
    t_take = time.monotonic()
    assert wait(lambda: human.holds_control)
    assert run.join(5) == rn.EXIT_INTERRUPTED
    time.sleep(1.0)
    assert len(requests(wire, run.id, pb.ControlRequest.ACTION_TAKE)) == 1, "it took control again"
    assert not [r for r in relayed(wire, run.id) if r.t > t_take + 0.1]
    assert wire.adapter.holder_id == human.id


def test_stop_from_anyone_ends_it_for_good(wire):
    run = Run(wire, LONG)
    assert wait(lambda: any(r.channels.get("linear", 0) > 0 for r in relayed(wire, run.id)), 8)
    t_stop = time.monotonic()
    wire.bus().publish(busmod.robot_key("rover", "cmd/stop"), pb.Stop(sender_id="bystander", reason="test"))
    assert run.join(5) == rn.EXIT_INTERRUPTED
    time.sleep(1.0)
    assert len(requests(wire, run.id, pb.ControlRequest.ACTION_TAKE)) == 1, "it took control again"
    assert not [r for r in relayed(wire, run.id) if r.t > t_stop]


def test_it_does_not_start_while_control_is_held(wire):
    human = Controller(wire.bus(), wire.description, role=pb.ROLE_HUMAN, label="console")
    assert wait(lambda: human.control_state is not None)
    human.take()
    assert wait(lambda: human.holds_control)
    beat = threading.Event()
    threading.Thread(target=lambda: [human.tick() for _ in iter(lambda: beat.wait(0.05), True)], daemon=True).start()
    try:
        run = Run(wire, LONG)
        assert run.join() == rn.EXIT_NO_CONTROL
    finally:
        beat.set()
    assert not [m for m in wire.adapter.messages("control/request") if m.controller_id == run.id]
    assert not [m for m in wire.adapter.messages("cmd/intent") if m.controller_id == run.id]


def test_it_refuses_a_robot_that_is_not_simulated(monkeypatch):
    w = Wire(monkeypatch, simulated=False).start()
    try:
        run = Run(w, LONG)
        assert run.join() == rn.EXIT_TARGET
        assert "refusing without --real" in run.r.reason
        assert w.adapter.messages("control/request") == [] and w.adapter.messages("cmd/intent") == []
    finally:
        w.close()


def test_there_is_no_way_to_ask_for_a_real_robot():
    with pytest.raises(SystemExit):
        parser().parse_args(["session", "--real"])
    args = parser().parse_args(["session"])
    assert runner_args(args, Replay(LONG)).real is False


def test_a_robot_unfit_part_way_ends_the_replay_rather_than_resuming():
    r = Replay(LONG)
    r.resume(1.0)
    assert r.step(None).finished       # type: ignore[arg-type]


# -- the session reader ---------------------------------------------------------------------------
def test_load_reads_the_intents_and_states_of_a_session(tmp_path):
    d = write_demo_session(tmp_path, seconds=6.0)
    s = load(d)
    assert s.robot == "rover" and s.controller_id == "console"
    assert len(s.times) == 120 and s.times[0] == 0.0 and s.times == sorted(s.times)
    assert s.span_s == pytest.approx(119 / 20, abs=0.02)
    assert s.at(-0.1) is None and s.at(0.0) is not None
    assert len(s.states) >= 100 and s.stops == 0
    with pytest.raises(SessionError):
        load(d, robot="biped")
    with pytest.raises(SessionError):
        load(d, controller="nobody")


# -- the comparison -------------------------------------------------------------------------------
def states(values, shift=0.0):
    out = []
    for t, v in values:
        st = pb.State(actuators=[pb.Actuator(name="left_wheel", applied=v), pb.Actuator(name="right_wheel", applied=v)],
                      sensors=[pb.Sensor(name="range", value=100.0, valid=True)])
        out.append((t + shift, st))
    return out


def test_identical_runs_have_zero_error_and_a_late_replay_shows_its_lag():
    rec = states([(i / 10, 100.0 if 1.0 <= i / 10 < 3.0 else 0.0) for i in range(60)])
    same = compare.compare_states(rec, rec)
    assert same["channels"]["left_wheel.applied"]["max_abs"] == 0.0
    assert same["time_alignment"]["best_lag_s"] == 0.0
    late = compare.compare_states(rec, states([(i / 10, 100.0 if 1.0 <= i / 10 < 3.0 else 0.0) for i in range(60)], 0.3))
    assert late["time_alignment"]["best_lag_s"] == pytest.approx(0.3, abs=0.051)
    assert late["channels"]["left_wheel.applied"]["max_abs"] == pytest.approx(100.0)


def test_path_error_metrics():
    a = [(t / 10, t / 10 * 0.1, 0.0, 0.0) for t in range(50)]
    b = [(t / 10, t / 10 * 0.1, 0.02, 3.0) for t in range(50)]
    m = compare.compare_paths(a, b)
    assert m["max_position_error_m"] == pytest.approx(0.02)
    assert m["final_heading_error_deg"] == pytest.approx(3.0)
    assert m["recorded_path_m"] == pytest.approx(0.49, abs=0.01)
    assert "path (50 samples)" in compare.format_report({"path": m})
