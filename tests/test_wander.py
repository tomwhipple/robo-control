"""The wander runner's rules on the wire, against the fake adapter (docs/autonomy.md), and the wander
behaviour's decisions on hand-made readings. Fast; the evidence in the real twin is test_wander_sim.py."""
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import registry
from robo.autonomy import runner as rn
from robo.autonomy import wander as wd
from robo.autonomy.behaviour import Behaviour, Observation, Setpoint
from robo.controller import Controller
from robo.testing import procs
from robo.testing import wander_sim as ws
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
    proc = procs.popen(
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
        procs.stop(proc, signal.SIGKILL, 0)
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
    else:   # below the description's minimum without the firmware's LOW_PACK: the voltage alone must be enough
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
def obs(t, range_cm=None, pan=0.0, mode="IDLE", flags=()):
    st = pb.State(mode=mode, flags=flags)
    st.sensors.add(name="range", value=999 if range_cm is None else range_cm, valid=range_cm is not None)
    st.actuators.add(name="pan", applied=pan)
    return Observation.from_state(t, st)


def test_a_lone_dropout_is_ignored_and_a_lasting_one_is_far():
    f = wd.RangeFilter(dropout_s=0.15, far_cm=400)
    assert f.update(0.0, 120) == 120
    assert f.update(0.05, None) is None             # lone: ignored
    assert f.update(0.10, 118) == 118
    assert [f.update(t, None) for t in (0.2, 0.3, 0.4)] == [None, None, 400]


def ray_wander(**config) -> "wd.Wander":
    """A wander whose range sensor is a single ray (a beam of no width), for the tests below that feed it
    hand-made readings: each reading is then what is at that pan angle. The cone is in test_wander_beam.py."""
    return wd.Wander(wd.WanderConfig(beam_half_deg=0.0, beam_axis_deg=0.0, **config))


def test_choose_prefers_a_wide_opening_over_one_long_ray():
    w = ray_wander()
    # A single long ray at -23 between near readings, a wide opening on the left.
    results = [(-70, 90), (-47, 90), (-23, 390), (0, 90), (23, 260), (47, 270), (70, 250)]
    assert w.window(results)[2] == (-23, 375.0)      # passable (390 less the hysteresis): the 90s are off the corridor
    assert w.choose(results)[0] == 47
    assert w.choose([(a, 100) for a, _ in results]) is None          # boxed in


def test_choose_breaks_ties_toward_the_last_turn():
    w = ray_wander()
    results = [(-70, 300), (-47, 300), (-23, 300), (0, 100), (23, 300), (47, 300), (70, 300)]
    w.last_turn = 1
    assert w.choose(results)[0] > 0
    w.last_turn = -1
    assert w.choose(results)[0] < 0


def test_scan_angles_follow_an_asymmetric_head():
    w = ray_wander()
    w.attach((-15.0, 70.0))
    angles = w.scan_angles(0.0)
    assert angles[0] == -15 and angles[-1] == 70 and all(b - a <= 24 for a, b in zip(angles, angles[1:]))
    assert w.cruise_arc == (-15.0, 20.0) and w.blind_side == -1


def test_nothing_open_where_the_head_can_look_turns_the_body_toward_the_side_it_sees():
    w = ray_wander(settle_s=0, sample_s=0)
    w.attach((-15.0, 70.0))
    w.start(0.0)
    t, pan = 0.0, 0.0
    while w.state == wd.SCAN and t < 20:
        sp = w.step(obs(t, 90, pan))
        pan = sp.pan if sp.pan is not None else pan
        t += 0.05
    # Turning left (the side the head sees) brings the blind right side into view; turning right would
    # drive into what nothing has seen.
    assert w.state == wd.TURN and w._side == 1 and "brings the blind side into view" in w.status


def test_cruise_stops_for_a_near_return_by_its_own_rule():
    """105 cm is inside the wander's stop_cm (110) and outside the firmware's slow zone (80): the stop
    is the wander's rule, not anything the firmware did."""
    w = ray_wander()
    w._start_cruise(0.0, [(0.0, 300)], "CRUISE: test")
    sp = w.step(obs(0.05, 300, 0.0))
    assert sp.linear > 0
    w.step(obs(1.10, 105, 10.0))
    # It backs off over the floor it drove (no longer than it drove), then scans.
    assert w.state == wd.ESCAPE and w.status == "ESCAPE: 105 cm at +10 deg, in the way; backing off"
    assert w.step(obs(1.15, 105, 10.0)).linear < 0
    assert w.step(obs(2.20, 125, 10.0)).linear == 0 and w.state == wd.SCAN


def test_a_slowed_flag_alone_is_not_a_stop_the_range_rule_is():
    """The firmware caps forward speed by range and never refuses, so SLOWED is ignored: with nothing
    near, a SLOWED rover keeps cruising; what ends a cruise is the wander's own stop rule on the range."""
    w = ray_wander()
    w._start_cruise(0.0, [(0.0, 300)], "CRUISE: test")
    sp = w.step(obs(0.05, 300, 0.0, mode="MOVING", flags=["SLOWED"]))
    assert w.state == wd.CRUISE and sp.linear > 0 and w.escapes == {}
    sp = w.step(obs(1.10, 105, 10.0, mode="MOVING", flags=["SLOWED"]))
    assert w.state == wd.ESCAPE and "105 cm at +10 deg, in the way" in w.status
    assert w.step(obs(1.15, 105, 10.0, mode="MOVING")).linear < 0


def test_no_escape_happens_without_a_range_to_back_it():
    """Nothing but the range rule starts an ESCAPE: a flag, a mode or a dropout alone never does."""
    w = ray_wander()
    w._start_cruise(0.0, [(0.0, 300)], "CRUISE: test")
    for mode, flags in (("MOVING", ["SLOWED"]), ("IDLE", ["SLOWED", "CMD_TIMEOUT"]), ("MOVING", [])):
        w.step(obs(0.05, 300, 0.0, mode=mode, flags=flags))
        assert w.state == wd.CRUISE, (mode, flags)
    w.step(obs(0.10, None, 0.0, mode="MOVING"))
    assert w.state == wd.CRUISE and w.escapes == {}


def test_the_fake_takes_its_range_cap_from_the_description_and_never_a_stand_off(monkeypatch, tmp_path):
    """The fake firmware caps forward speed by the description's slow zone (slow_cm, creep_cm,
    creep_pwm; else its own constants) and never refuses for range. A stand-off in the description is
    not read at all: the real one says 0 now, and a falsy read would quietly fall back to 80."""
    desc = json.loads(Path(DEFAULT_DESCRIPTION).read_text())
    desc["geometry"].update({"standoff_cm": 80, "slow_cm": 60, "creep_cm": 12, "creep_pwm": 50})
    p = tmp_path / "rover.json"
    p.write_text(json.dumps(desc))
    w = Wire(monkeypatch, description=str(p)).start()
    c = Controller(w.bus(), w.description, role=pb.ROLE_HUMAN, label="console")
    halt = threading.Event()

    def ticks():
        while not halt.is_set():
            c.tick()
            time.sleep(0.05)
    try:
        a = w.adapter
        assert (a.slow_cm, a.creep_cm, a.creep_pwm) == (60.0, 12.0, 50.0)
        assert wait(lambda: c.control_state is not None and c.state is not None), "no data from the adapter"
        c.take()
        assert wait(lambda: c.holds_control), "control not granted"
        assert wait(lambda: c.info is not None and "slow_cm" in c.info.limits), "no limits in Info"
        info = c.info
        assert info is not None
        assert {k: info.limits[k] for k in ("slow_cm", "creep_cm", "creep_pwm")} == {
            "slow_cm": "60", "creep_cm": "12", "creep_pwm": "50"}
        threading.Thread(target=ticks, daemon=True).start()
        assert wait(lambda: c.armed), "never armed"
        a.set_range(70)                         # inside a stand-off of 80, outside the slow zone of 60
        c.set_motion("linear", 1.0)             # full on each wheel: 150
        c.set_motion_engaged(True)
        assert wait(lambda: all(abs(x - 150) < 0.5 for x in a._target)), a._target
        assert "SLOWED" not in a.flags and a.mode() == "MOVING"
        a.set_range(30)                         # inside the slow zone: the description's taper
        assert a.wait_until(lambda: "SLOWED" in a.flags), "the cap never acted"
        cap = 50 + 100 * (30 - 12) / (60 - 12)
        assert all(abs(x - cap) < 0.5 for x in a._target), a._target
        a.set_range(5)                          # inside the creep: the description's creep, still driving
        assert wait(lambda: all(abs(x - 50) < 0.5 for x in a._target)), a._target
        assert a.mode() == "MOVING"
        assert not [e for e in a.events if e.code in ("BLOCKED", "SLOWED")], a.events
    finally:
        halt.set()
        if c.holds_control:
            c.release()
        w.close()


def drive_state(cm, left, right, flags=()):
    st = pb.State(mode="MOVING", flags=flags)
    st.sensors.add(name="range", value=999 if cm is None else cm, valid=cm is not None)
    st.actuators.add(name="left_wheel", applied=left)
    st.actuators.add(name="right_wheel", applied=right)
    return st


def test_slow_zone_entries_count_driving_into_the_zone_not_the_flag():
    """In the zone is the firmware's own condition for its cap: a range below slow_cm (Info.limits) with
    the wheels net-forward, whether or not SLOWED shows (it shows only when the cap bites, and the
    wander's speed is below the creep). One entry per rising edge, not per State in it, so a zero from
    the twin (test_wander_sim.py) means the rover never drove into the zone, not that nobody looked."""
    rec = ws.WanderRun(start=(0.0, 0.0, 0.0), run_dir=Path("."))
    rec.on_state(drive_state(70, 50, 50))
    assert rec.slow_zone_entries == 0 and rec.slow_cm is None, "nothing is a zone until an Info says so"
    rec.on_info(pb.Info(limits={"slow_cm": "80", "creep_cm": "10", "creep_pwm": "60"}))
    assert rec.slow_cm == 80.0
    for st, in_zone in [
            (drive_state(95, 50, 50), False),                   # outside
            (drive_state(80, 50, 50), False),                   # at the edge: the cap starts below it
            (drive_state(70, 50, 50), True),                    # forward inside: no SLOWED at this speed
            (drive_state(70, 50, 50, flags=["SLOWED"]), True),  # the flag changes nothing
            (drive_state(60, 50, 50), True),                    # still in it: no second entry
            (drive_state(60, -50, 50), False),                  # a pivot is never capped
            (drive_state(60, -50, -50), False),                 # nor backing off
            (drive_state(60, 0, 0), False),                     # stopped
            (drive_state(999, 50, 50), False),                  # no echo
            (drive_state(70, 50, 50), True),                    # a second entry
            (drive_state(None, 50, 50), False),                 # an invalid reading is no range
    ]:
        assert rec.in_slow_zone(st) is in_zone, (st, in_zone)
        rec.on_state(st)
    assert rec.slow_zone_entries == 2


def test_an_unreadable_slow_cm_is_said_and_leaves_no_zone(capsys):
    rec = ws.WanderRun(start=(0.0, 0.0, 0.0), run_dir=Path("."))
    rec.on_info(pb.Info(limits={"slow_cm": "soon"}))
    assert rec.slow_cm is None and "slow_cm 'soon' is not a number" in capsys.readouterr().err
    rec.on_info(pb.Info(limits={}))
    assert rec.slow_cm is None


def test_driving_with_no_return_coming_nearer_is_stuck():
    w = ray_wander()
    w._start_cruise(0.0, [], "CRUISE: test")
    t = 0.0
    while w.state == wd.CRUISE and t < 10:
        w.step(obs(t, 150, round(20 * math.sin(2 * t))))     # the head sweeping, nothing coming nearer
        t += 0.05
    assert w.state == wd.ESCAPE and w.escapes["stuck"] == 1 and 5 <= t <= 5.5


def test_far_returns_that_do_not_come_nearer_are_not_evidence_of_stuck():
    w = ray_wander()
    w._start_cruise(0.0, [], "CRUISE: test")
    t = 0.0
    while t < 9.5:              # under the CRUISE time limit
        w.step(obs(t, 300, round(20 * math.sin(2 * t))))
        t += 0.05
    assert w.state == wd.CRUISE


# -- SCAN and CRUISE agree; no livelock -----------------------------------------------------------
def simulate(w, picture, seconds, *, pan_range=None, hook=None):
    """A rover that turns but never moves: picture(bearing_deg, t) is the range at a world bearing.
    The head moves at 62.5 deg/s toward its target; angular 0.45 turns 45 deg/s. Returns the
    state changes [(t, state, status)]."""
    if pan_range:
        w.attach(pan_range)
    t, pan, target, yaw = 0.0, 0.0, 0.0, 0.0
    changes = []
    w.start(t)
    while t < seconds and not w.finished:
        r = picture(yaw + pan, t)
        if hook:
            r = hook(w, t, pan, r)
        sp = w.step(obs(t, r, round(pan)))
        if not changes or changes[-1][2] != w.status:
            changes.append((t, w.state, w.status))
        if sp.pan is not None:
            target = sp.pan
        pan += max(-3.125, min(3.125, target - pan))
        yaw += sp.angular * 100 * 0.05
        t += 0.05
    return changes


@pytest.mark.parametrize("pan_range,turns_back", [((-70.0, 70.0), True), ((-15.0, 70.0), False)])
def test_a_turn_that_reaches_something_turns_back_but_never_toward_a_blind_side(pan_range, turns_back):
    """Turning left, the check finds only the leading side in the way (something from bearing +25 on):
    the headings the pivot passed were clear, so it turns back. With the head stopped at -15 the
    trailing watch never saw the right flank of those headings, so it must not turn back that way."""
    def picture(bearing, t):
        return 100 if bearing >= 25 else 300

    w = ray_wander(settle_s=0, sample_s=0.05)
    w.attach(pan_range)
    w._start_turn(0.0, 1, "TURN: test")
    t, pan, target, yaw, turned = 0.0, 0.0, 0.0, 0.0, []
    while w.state == wd.TURN and t < 10:        # the head and the pivot as simulate() moves them
        sp = w.step(obs(t, picture(yaw + pan, t), round(pan)))
        target = sp.pan if sp.pan is not None else target
        pan += max(-3.125, min(3.125, target - pan))
        yaw += sp.angular * 100 * 0.05
        turned.append(sign_of(sp.angular))
        t += 0.05
    assert (-1 in turned) == turns_back, turned
    assert 1 in turned


def test_the_cruise_time_limit_backs_off_and_looks_elsewhere():
    """Open everywhere and nothing near: only the time limit ends the CRUISE (it might be pushing on
    something below the beam). It backs up, and the next scan does not choose straight ahead."""
    w = ray_wander()
    changes = simulate(w, lambda bearing, t: 300, 40)
    states = [(st, s) for _, st, s in changes]
    i = next(i for i, (st, s) in enumerate(states) if st == wd.ESCAPE)
    assert states[i - 1][0] == wd.CRUISE and "10 s of cruising" in states[i][1], states
    assert states[i + 1][0] == wd.SCAN and states[i + 2][0] == wd.TURN, states
    assert states[i][1].endswith("backing off, then looking elsewhere"), states
    assert w.escapes["time limit"] >= 1


def test_after_a_stuck_escape_the_turn_pivots_a_while_before_it_checks():
    """Readings that do not change while it drives (pushing on something unseen, a wall near ahead):
    a stuck ESCAPE, then a TURN that pivots at least unseen_pivot_s, where an open picture would
    otherwise let it stop at once, nearly where it pushed."""
    def hook(w, t, pan, r):
        return 150 if w.state == wd.CRUISE and abs(pan) < 10 else r

    w = ray_wander()
    turned = []
    orig = w._turn

    def spy(t, pan, reading, dt):
        sp = orig(t, pan, reading, dt)
        if w.state == wd.TURN and w._phase == "check" and not turned:
            turned.append((w._min_pivot_s, w._pivot_s))
        return sp
    w._turn = spy
    changes = simulate(w, lambda bearing, t: 300, 60, hook=hook)
    assert w.escapes["stuck"] >= 1, changes
    first_after_stuck = [x for x in turned if x[0] > 0]
    assert first_after_stuck and first_after_stuck[0][1] >= w.cfg.unseen_pivot_s, (turned, changes)


def sign_of(x):
    return (x > 0) - (x < 0)


def instant_stops(changes):
    """CRUISEs that the stop rule ended within 1 s: SCAN chose what CRUISE would not drive."""
    return [(t0, s1) for (t0, st0, _), (t1, st1, s1) in zip(changes, changes[1:])
            if st0 == wd.CRUISE and st1 == wd.ESCAPE and t1 - t0 < 1.0
            and ("in the way" in s1 or "inside the backstop" in s1)]


@pytest.mark.parametrize("pan_range", [(-70.0, 70.0), (-15.0, 70.0)])
def test_the_reported_livelock_picture(pan_range):
    """The prepush failure: the head limited to -15..+70, a wall close on the right. SCAN judged a
    heading near straight ahead drivable without the -15 deg return that CRUISE's sweep then stopped
    on, over and over without moving."""
    def picture(bearing, t):       # in the corner: 85 cm on the right, 120 cm from +20 deg left
        return 85 if bearing <= -12 else 120 if bearing >= 20 else 300

    w = ray_wander()
    changes = simulate(w, picture, 60, pan_range=pan_range)
    assert instant_stops(changes) == [], changes
    assert w.entries[wd.CRUISE] >= 1


@pytest.mark.parametrize("pan_range", [(-70.0, 70.0), (-15.0, 70.0), (-15.0, 40.0)])
def test_whatever_scan_chooses_straight_ahead_cruise_drives(pan_range):
    """One rule for both: on random pictures, a straight-ahead choice never stops CRUISE at once."""
    import random
    rng = random.Random(7)
    for _ in range(300):
        w = ray_wander()
        w.attach(pan_range)
        results = [(a, rng.choice([60, 90, 100, 120, 160, 250, 400])) for a in w.scan_angles(0.0)]
        best = w.choose(results)
        if best is None or best[0] != 0.0:
            continue
        lo, hi = w.cruise_arc
        w._start_cruise(0.0, [(a, r) for a, r in results if lo - 1 <= a <= hi + 1], "CRUISE: test")
        for a, r in results:
            if lo <= a <= hi:
                w.step(obs(0.05, r, a))
        assert w.state == wd.CRUISE, (pan_range, results, w.status)


def test_no_progress_turns_the_body_then_gives_up():
    """A picture SCAN finds open but CRUISE keeps stopping on (something appears whenever it drives):
    after stall_cycles short cruises it turns to look elsewhere; after stall_turns of those it ends
    the run with a reason instead of looping."""
    def picture(bearing, t):
        return 300

    def hook(w, t, pan, r):
        driving = w.state == wd.CRUISE and w._drive_start is not None and t - w._drive_start > 0.5
        return 100 if driving else r

    w = ray_wander(pivot_max_s=3)
    changes = simulate(w, picture, 600, hook=hook)
    statuses = [s for _, _, s in changes]
    assert sum(s.startswith("TURN: no progress") for s in statuses) == 3, statuses
    assert w.finished and w.finished.startswith("no way out found")
    assert w.summary()["gave_up"] == w.finished and w.summary()["cruises_that_drove"] == 0
    assert statuses[-1].startswith("STUCK: no way out found")
    sp = w.step(obs(1000, 300, 0))
    assert sp.finished == w.finished and sp.linear == 0 and sp.angular == 0


def test_a_behaviour_that_gives_up_ends_the_run_with_home_and_release(wire):
    class GiveUp(Drive):
        n = 0

        def step(self, obs):
            self.n += 1
            return Setpoint(0.3, 0, None, status="DRIVE: test",
                            finished="no way out found: test" if self.n > 30 else None)

    run = Run(wire, GiveUp(), "--for", "30")
    assert run.join() == rn.EXIT_NO_PROGRESS
    assert wait(lambda: len(requests(wire, run.id, pb.ControlRequest.ACTION_RELEASE)) == 1)
    assert [m.controller_id for m in wire.adapter.messages("cmd/home")] == [run.id]
    assert "gave up: no way out found: test" in run.r.reason
