"""The wander runner's rules on the wire, against the fake adapter (docs/autonomy.md), and the wander
behaviour's decisions on hand-made readings. Fast; the evidence in the real twin is test_wander_sim.py."""
import math
import os
import signal
import subprocess
import sys
import threading
import time

import pytest

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import registry
from robo.autonomy import runner as rn
from robo.autonomy import wander as wd
from robo.autonomy.behaviour import Behaviour, Observation, Setpoint
from robo.controller import Controller
from robo.testing.fake_adapter import DEFAULT_DESCRIPTION
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(60)

# A quick scan for wire tests: three head positions, little settling.
FAST = ["--scan-step-deg", "70", "--settle-s", "0.05", "--sample-s", "0.05"]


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


class Drive(Behaviour):
    """Asks for a fixed setpoint every tick."""
    name = "wander"

    def __init__(self, linear=0.3, angular=0.0, pan=None):
        self.sp = (linear, angular, pan)
        self.resumed = 0
        self.pan_range = None

    def attach(self, pan_range):
        self.pan_range = pan_range

    def resume(self, t):
        self.resumed += 1

    def step(self, obs):
        return Setpoint(*self.sp, status="DRIVE: test")


class Run:
    """A runner on its own thread, attached to the wire's fake adapter by --endpoint."""

    def __init__(self, wire, behaviour=None, *argv, real=False):
        wander, args, speed, turn_max = wd.parse(
            ([] if real else ["--endpoint", wire.endpoint, "--namespace", wire.ns])
            + ["--description", str(DEFAULT_DESCRIPTION), *argv] + (["--real"] if real else []))
        behaviour = behaviour or wander
        self.lines: list[str] = []
        self.r = rn.build(behaviour, args, speed=speed, turn_max=turn_max, out=self.lines.append)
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


def requests(wire, cid, action=None):
    return [m for m in wire.adapter.messages("control/request")
            if m.controller_id == cid and (action is None or m.action == action)]


def relayed_from(wire, cid):
    return [r for r in wire.adapter.relayed if r.controller_id == cid]


def intents_from(wire, cid):
    return [m for m in wire.adapter.messages("cmd/intent") if m.controller_id == cid]


def driving(wire, cid):
    return wait(lambda: any(r.channels.get("linear", 0) > 0 for r in relayed_from(wire, cid)), 8)


# -- the end of a run -----------------------------------------------------------------------------
def test_for_ends_with_home_then_release(wire):
    run = Run(wire, None, "--for", "3", *FAST)
    assert run.join() == rn.EXIT_OK
    assert wait(lambda: requests(wire, run.id, pb.ControlRequest.ACTION_RELEASE))
    received = [(r.topic, r.msg) for r in wire.adapter.received if getattr(r.msg, "controller_id", "") == run.id]
    takes = [m for t, m in received if t == "control/request" and m.action == pb.ControlRequest.ACTION_TAKE]
    assert len(takes) == 1
    order = [t if t != "control/request" else ("take" if m.action == pb.ControlRequest.ACTION_TAKE else "release")
             for t, m in received if t != "cmd/intent"]
    assert order == ["take", "cmd/home", "release"]
    assert [e.code for e in wire.adapter.events if e.code.startswith("HOME")] == ["HOME", "HOMED"]
    assert wait(lambda: wire.adapter.holder_id == "" and wire.adapter.at_home())
    assert any("END: 3 s are up; homed, control released" in s for s in run.lines)


def test_the_wander_drives_the_fake_rover_and_narrates(wire):
    notes = []
    b = wire.bus()
    b.subscribe(busmod.session_key("note"), lambda k, m: notes.append(m))
    run = Run(wire, None, "--for", "5", *FAST)
    assert driving(wire, run.id), "the wander never drove forward"
    assert run.join() == rn.EXIT_OK
    assert wait(lambda: notes and notes[-1].text.startswith("END:"))
    texts = [n.text for n in notes if n.author == "wander"]
    assert texts[0].startswith("wander: took control") and texts[1].startswith("SCAN:")
    assert any(t.startswith("CRUISE:") for t in texts) and texts[-1].startswith("END:")
    assert len(texts) < 10, texts                 # a note per change of state, not per tick


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_a_signal_ends_the_process_with_home_then_release(wire, sig):
    env = dict(os.environ, **wire.env())
    proc = subprocess.Popen(
        [sys.executable, "-m", "robo.autonomy.wander", "--endpoint", wire.endpoint, "--namespace", wire.ns,
         "--description", str(DEFAULT_DESCRIPTION), "--for", "60", *FAST],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        assert wait(lambda: any(r.channels.get("linear", 0) > 0 for r in wire.adapter.relayed), 20), \
            "the process never drove"
        cid = wire.adapter.relayed[-1].controller_id
        t = time.monotonic()
        proc.send_signal(sig)
        out, _ = proc.communicate(timeout=10)
        assert time.monotonic() - t < 6
    finally:
        if proc.poll() is None:
            proc.kill()
    assert proc.returncode == rn.EXIT_OK, out
    assert f"{sig.name} received" in out
    assert len(requests(wire, cid, pb.ControlRequest.ACTION_TAKE)) == 1
    assert len(requests(wire, cid, pb.ControlRequest.ACTION_RELEASE)) == 1
    assert [m.controller_id for m in wire.adapter.messages("cmd/home")] == [cid]
    assert wire.adapter.holder_id == ""


# -- pre-emption and STOP -------------------------------------------------------------------------
def test_a_human_taking_control_ends_it_for_good(wire):
    run = Run(wire, Drive(linear=0.3), "--for", "30")
    assert driving(wire, run.id)
    human = Controller(wire.bus(), wire.description, role=pb.ROLE_HUMAN, label="console")
    assert wait(lambda: human.control_state is not None)
    human.take()
    t_take = time.monotonic()
    assert wait(lambda: human.holds_control)
    assert run.join(5) == rn.EXIT_INTERRUPTED
    time.sleep(1.0)
    assert len(requests(wire, run.id, pb.ControlRequest.ACTION_TAKE)) == 1, "it took control again"
    assert not [r for r in relayed_from(wire, run.id) if r.t > t_take + 0.1]
    assert wire.adapter.holder_id == human.id
    assert any("interrupted, control taken by console" in s for s in run.lines)


def test_stop_from_anyone_ends_it_for_good(wire):
    run = Run(wire, Drive(linear=0.3), "--for", "30")
    assert driving(wire, run.id)
    b = wire.bus()
    t_stop = time.monotonic()
    b.publish(busmod.robot_key("rover", "cmd/stop"), pb.Stop(sender_id="bystander", reason="test"))
    assert run.join(5) == rn.EXIT_INTERRUPTED
    time.sleep(1.0)
    assert len(requests(wire, run.id, pb.ControlRequest.ACTION_TAKE)) == 1, "it took control again"
    after = [r.msg for r in wire.adapter.received
             if r.topic == "cmd/intent" and r.t > t_stop + 0.2 and r.msg.controller_id == run.id]
    assert all(m.channels["linear"] == 0 and m.channels["angular"] == 0 for m in after)
    assert wait(lambda: len(requests(wire, run.id, pb.ControlRequest.ACTION_RELEASE)) == 1)
    assert wire.adapter.stopped and wire.adapter.holder_id == ""
    assert not [r for r in relayed_from(wire, run.id) if r.t > t_stop]


def test_it_does_not_start_while_control_is_held(wire):
    human = Controller(wire.bus(), wire.description, role=pb.ROLE_HUMAN, label="console")
    assert wait(lambda: human.control_state is not None)
    human.take()
    assert wait(lambda: human.holds_control)
    beat = threading.Event()
    threading.Thread(target=lambda: [human.tick() for _ in iter(lambda: beat.wait(0.05), True)], daemon=True).start()
    try:
        run = Run(wire, Drive(), "--for", "10")
        assert run.join() == rn.EXIT_NO_CONTROL
    finally:
        beat.set()
    assert requests(wire, run.id) == [] and intents_from(wire, run.id) == []
    assert "held by console" in run.r.reason


# -- what it attaches to --------------------------------------------------------------------------
def test_it_refuses_a_real_robot_without_real(monkeypatch):
    w = Wire(monkeypatch, simulated=False).start()
    try:
        run = Run(w, Drive(), "--for", "5")
        assert run.join() == rn.EXIT_TARGET
        assert "refusing without --real" in run.r.reason
        assert w.adapter.messages("control/request") == [] and w.adapter.messages("cmd/intent") == []
    finally:
        w.close()


def test_real_attaches_through_the_bus_environment_with_a_banner(monkeypatch):
    w = Wire(monkeypatch, simulated=False).start()
    try:
        run = Run(w, Drive(), "--for", "1.5", real=True)
        assert run.join() == rn.EXIT_OK
        assert any("REAL robot" in s for s in run.lines)
        assert len(requests(w, run.id, pb.ControlRequest.ACTION_TAKE)) == 1
    finally:
        w.close()


def test_the_default_target_is_the_one_simulator_in_the_registry(wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path))
    args = rn.argument_parser("wander", None).parse_args([])
    with pytest.raises(rn.TargetError, match="no running simulator"):
        rn.select_target(args, out=lambda s: None)

    def record(pid):
        registry.write(registry.SIMS, registry.SimRecord(
            robot_id="rover", name="Rover", namespace=wire.ns, endpoint=wire.endpoint, pid=pid,
            run_dir=str(tmp_path), started=time.time(), description=str(DEFAULT_DESCRIPTION)))

    record(os.getpid())
    target = rn.select_target(args, out=lambda s: None)
    wire.buses.append(target.bus)
    assert target.namespace == wire.ns and str(os.getpid()) in target.where
    record(os.getppid())                                  # a second simulator of the same robot
    with pytest.raises(rn.TargetError, match="2 simulators") as err:
        rn.select_target(args, out=lambda s: None)
    assert f"--sim-pid {os.getppid()}" in str(err.value)
    args = rn.argument_parser("wander", None).parse_args(["--sim-pid", str(os.getppid())])
    target = rn.select_target(args, out=lambda s: None)
    wire.buses.append(target.bus)
    assert str(os.getppid()) in target.where


def test_the_cli_refuses_without_a_simulator(tmp_path):
    env = dict(os.environ, ROBO_CONFIG_DIR=str(tmp_path))
    out = subprocess.run([sys.executable, "-m", "robo.autonomy.wander", "--for", "1"], env=env,
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == rn.EXIT_TARGET and "no running simulator" in out.stderr


# -- an unfit robot -------------------------------------------------------------------------------
@pytest.mark.parametrize("fault", ["stale", "no_link", "low_pack", "low_volts"])
def test_an_unfit_robot_gets_zero_motion_then_the_run_ends(wire, fault):
    behaviour = Drive(linear=0.3)
    run = Run(wire, behaviour, "--for", "30", "--wait-limit", "1.5")
    assert driving(wire, run.id)
    a = wire.adapter
    if fault == "stale":
        a._publish_state = lambda: None
    elif fault == "no_link":
        a.mode = lambda: "NO_LINK"
    elif fault == "low_pack":
        a.set_pack(10.0)
    else:   # BLOCKED is reported in preference to LOW_PACK: the voltage alone must be enough
        a.min_pack_v = 9.0
        a.set_pack(10.2)
    t = time.monotonic()
    time.sleep(1.0)
    late = [r.msg for r in a.received
            if r.topic == "cmd/intent" and r.t > t + 0.75 and r.msg.controller_id == run.id]
    assert late and all(m.channels["linear"] == 0 and m.channels["angular"] == 0 for m in late), fault
    assert run.join(6) == rn.EXIT_UNHEALTHY
    assert wait(lambda: len(requests(wire, run.id, pb.ControlRequest.ACTION_RELEASE)) == 1)
    assert any("WAIT:" in s for s in run.lines)


def test_a_short_low_pack_pauses_then_resumes(wire):
    behaviour = Drive(linear=0.3)
    run = Run(wire, behaviour, "--for", "6", "--wait-limit", "3")
    assert driving(wire, run.id)
    wire.adapter.set_pack(10.0)
    assert wait(lambda: any("WAIT:" in s for s in run.lines))
    time.sleep(0.5)
    wire.adapter.set_pack(11.8)
    t = time.monotonic()
    assert wait(lambda: any(r.channels.get("linear", 0) > 0 and r.t > t for r in relayed_from(wire, run.id)))
    assert behaviour.resumed == 1
    assert run.join() == rn.EXIT_OK


# -- caps -----------------------------------------------------------------------------------------
@pytest.mark.parametrize("argv,lin,ang", [([], 0.35, 0.55), (["--speed", "0.9", "--turn-max", "5"], 0.6, 0.6),
                                          (["--speed", "0.2", "--turn-max", "0.3"], 0.2, 0.3)])
def test_motion_commands_are_capped(wire, argv, lin, ang):
    run = Run(wire, Drive(linear=5.0, angular=-5.0, pan=170.0), "--for", "1.5", *argv)
    assert run.join() == rn.EXIT_OK
    sent = [r.channels for r in relayed_from(wire, run.id)]
    moving = [c for c in sent if c["linear"] or c["angular"]]
    assert moving, "nothing was driven"
    assert all(c["linear"] == pytest.approx(lin) and c["angular"] == pytest.approx(-ang) for c in moving)
    assert max(c["pan"] for c in sent) <= 70


def test_the_pan_range_comes_from_the_description_narrowed_by_flags(wire):
    behaviour = Drive(linear=0.0, pan=-60.0)
    run = Run(wire, behaviour, "--for", "1.5", "--pan-min", "-15")
    assert run.join() == rn.EXIT_OK
    assert behaviour.pan_range == (-15.0, 70.0)
    assert min(r.channels["pan"] for r in relayed_from(wire, run.id)) == -15.0


# -- the behaviour's decisions --------------------------------------------------------------------
def obs(t, range_cm=None, pan=0.0, mode="IDLE"):
    st = pb.State(mode=mode)
    st.sensors.add(name="range", value=999 if range_cm is None else range_cm, valid=range_cm is not None)
    st.actuators.add(name="pan", applied=pan)
    return Observation.from_state(t, st)


def test_a_lone_dropout_is_ignored_and_a_lasting_one_is_far():
    f = wd.RangeFilter(dropout_s=0.15, far_cm=400)
    assert f.update(0.0, 120) == 120
    assert f.update(0.05, None) is None             # lone: ignored
    assert f.update(0.10, 118) == 118
    assert [f.update(t, None) for t in (0.2, 0.3, 0.4)] == [None, None, 400]


def test_choose_prefers_a_wide_opening_over_one_long_ray():
    w = wd.Wander()
    # A single long ray at -23 between near readings, a wide opening on the left (each heading counts
    # as open as the nearest reading across the +-35 deg CRUISE will sweep around it).
    results = [(-70, 90), (-47, 90), (-23, 390), (0, 90), (23, 260), (47, 270), (70, 250)]
    assert w.window(results)[2] == (-23, 90)
    assert w.choose(results) == (47, 250)
    assert w.choose([(a, 100) for a, _ in results]) is None          # boxed in


def test_choose_breaks_ties_toward_the_last_turn():
    w = wd.Wander()
    results = [(-70, 300), (-47, 300), (-23, 300), (0, 100), (23, 300), (47, 300), (70, 300)]
    w.last_turn = 1
    assert w.choose(results)[0] > 0
    w.last_turn = -1
    assert w.choose(results)[0] < 0


def test_scan_angles_follow_an_asymmetric_head():
    w = wd.Wander()
    w.attach((-15.0, 70.0))
    angles = w.scan_angles(0.0)
    assert angles[0] == -15 and angles[-1] == 70 and all(b - a <= 24 for a, b in zip(angles, angles[1:]))
    assert w.cruise_arc == (-15.0, 30.0) and w.blind_side == -1


def test_nothing_open_where_the_head_can_look_turns_the_body_toward_the_blind_side():
    w = wd.Wander(wd.WanderConfig(settle_s=0, sample_s=0))
    w.attach((-15.0, 70.0))
    w.start(0.0)
    t, pan = 0.0, 0.0
    while w.state == wd.SCAN and t < 20:
        sp = w.step(obs(t, 90, pan))
        pan = sp.pan if sp.pan is not None else pan
        t += 0.05
    assert w.state == wd.TURN and w._side == -1 and "the side the head cannot see" in w.status


def test_cruise_stops_for_a_near_return_before_the_stand_off():
    w = wd.Wander()
    w._start_cruise(0.0, [(0.0, 300)], "CRUISE: test")
    sp = w.step(obs(0.05, 300, 0.0))
    assert sp.linear > 0
    w.step(obs(0.10, 105, 10.0))
    assert w.state == wd.SCAN and w.status.startswith("SCAN: blocked ahead at 105 cm")


def test_the_firmware_stand_off_while_cruising_means_escape():
    w = wd.Wander()
    w._start_cruise(0.0, [(0.0, 300)], "CRUISE: test")
    w.step(obs(0.05, 300, 0.0, mode="BLOCKED"))
    assert w.state == wd.ESCAPE and w.blocked_seen == 1
    sp = w.step(obs(0.10, 300, 0.0))
    assert sp.linear < 0 and sp.angular == 0


def test_driving_with_no_return_coming_nearer_is_stuck():
    w = wd.Wander()
    w._start_cruise(0.0, [], "CRUISE: test")
    t = 0.0
    while w.state == wd.CRUISE and t < 10:
        w.step(obs(t, 250, round(30 * math.sin(2 * t))))     # the head sweeping, nothing coming nearer
        t += 0.05
    assert w.state == wd.ESCAPE and w.escapes["stuck"] == 1 and 5 <= t <= 5.5
