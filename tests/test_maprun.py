"""The headless map-run tool (robo/maprun.py) against the fake robot's mapper (robo/testing/slam_fake.py FakeMapper):
a run to its end, a refusal, SIGTERM in the middle of a run, a robot that goes silent. Each runs the tool as a process,
which also proves that it ends by itself (a hang fails `proc.wait`, there is no `timeout` round it)."""
from __future__ import annotations

import math
import os
import queue
import signal
import subprocess
import sys
import threading
import time

import pytest

import robo_v1_pb2 as pb
from robo.controller import Controller
from robo.testing.patience import HARD_WAIT_S
from robo.testing.slam_fake import FakeMapper
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(90)


@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


@pytest.fixture
def mapper(wire):
    m = FakeMapper(wire.bus(), wire.description, speed=6.0).start()
    end = time.monotonic() + HARD_WAIT_S         # a command before the robot's ControlState reached it is refused
    while m.controller.control_state is None and time.monotonic() < end:
        time.sleep(0.05)
    assert m.controller.control_state is not None, "the fake mapper heard no ControlState"
    yield m
    m.close()


class Tool:
    """`python -m robo.maprun ...` on the test's bus; its output lines are collected as they come."""

    def __init__(self, wire: Wire, *args: str) -> None:
        env = dict(os.environ, **wire.env())
        self.proc = subprocess.Popen([sys.executable, "-m", "robo.maprun", "--robot", wire.description.id, *args],
                                     env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.lines: "queue.Queue[str]" = queue.Queue()
        self.seen: list[str] = []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        for line in self.proc.stdout:                       # type: ignore[union-attr]
            self.lines.put(line.rstrip("\n"))
        self.lines.put("")

    def wait_line(self, text: str, timeout: float = 30.0) -> str:
        end = time.monotonic() + timeout
        for line in self.seen:
            if text in line:
                return line
        while time.monotonic() < end:
            try:
                line = self.lines.get(timeout=0.2)
            except queue.Empty:
                continue
            self.seen.append(line)
            if text in line:
                return line
        raise AssertionError(f"no line with {text!r} in {self.seen}")

    def finish(self, timeout: float = HARD_WAIT_S * 2) -> tuple[int, str]:
        try:
            code = self.proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            raise AssertionError(f"the tool did not end by itself; output {self.seen}")
        time.sleep(0.2)
        while not self.lines.empty():
            self.seen.append(self.lines.get_nowait())
        return code, "\n".join(self.seen)


def wait(pred, timeout: float = HARD_WAIT_S, what: str = "") -> None:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        time.sleep(0.05)
    raise AssertionError(f"timed out: {what}")


def test_explore_wait_follows_the_run_to_its_end_and_exits_0(wire, mapper):
    # The run's first moment ("exploring, starting") is a few milliseconds at the fake's speed, and whether the tool
    # sees it between two of its polls is a matter of how busy the machine is. The fake holds the run in that
    # moment until the tool has printed it: the test waits for the line, not for a time (robo-control#155).
    mapper.start_hold = threading.Event()
    tool = Tool(wire, "explore", "--wait", "--time-limit", "300", "--speed", "0.1")
    try:
        tool.wait_line("exploring, starting", HARD_WAIT_S)
    finally:
        mapper.start_hold.set()
    code, out = tool.finish(HARD_WAIT_S * 2)
    assert code == 0, out
    assert "accepted" in out and "exploring, starting" in out and "driving to a frontier" in out
    assert "END: done: nothing left to see" in out
    assert "stations " in out and "pose x " in out and "path " in out
    changes = [ln for ln in out.splitlines() if "exploring" in ln]
    assert len(changes) == len(set(ln.split("] ", 1)[1] for ln in changes))        # one line for a change, none repeated
    assert mapper.state == pb.EXPLORE_ENDED and mapper.end == pb.END_DONE


def test_a_limit_the_run_was_given_is_a_normal_end(wire, mapper):
    code, out = Tool(wire, "explore", "--wait", "--time-limit", "2").finish(60)
    assert code == 0 and "END: time limit" in out, out


def test_a_refusal_is_printed_and_exits_2(wire, mapper):
    person = Controller(wire.bus(), wire.description, role=pb.ROLE_HUMAN, label="person")
    person.take()
    wait(lambda: person.holds_control, what="the person holds control")
    code, out = Tool(wire, "explore", "--wait").finish()
    assert code == 2 and "refused" in out and "person" in out, out
    assert person.holds_control                                                    # nobody was disturbed
    person.shutdown("test over")


def test_a_refusal_after_the_answer_is_still_a_refusal(wire, mapper):
    mapper.pose_lost = True
    code, out = Tool(wire, "explore").finish()
    assert code == 2 and "the pose is lost" in out, out


def test_unusable_limits_are_refused_before_anything_is_sent(wire, mapper):
    code, out = Tool(wire, "explore", "--box", "0", "0", "0.1", "0.1").finish()
    assert code == 64 and "box" in out
    assert mapper.status_log == [] or all(s.reply_to == 0 for s in mapper.status_log)


def test_sigterm_in_the_middle_of_a_run_sends_stop_and_waits_for_the_robot(wire, mapper):
    mapper.speed = 1.0
    tool = Tool(wire, "explore", "--wait")
    tool.wait_line("driving to a frontier")
    wait(lambda: mapper.controller.holds_control, what="the explorer holds control")
    tool.proc.send_signal(signal.SIGTERM)
    code, out = tool.finish()
    assert code == 143, out
    assert "SIGTERM: sending Stop" in out and "stopped:" in out
    assert mapper.state == pb.EXPLORE_ENDED and mapper.end == pb.END_STOPPED_BY_REQUEST   # the robot ended it, orderly
    assert not mapper.controller.holds_control


def test_ctrl_c_does_the_same(wire, mapper):
    mapper.speed = 1.0
    tool = Tool(wire, "explore", "--wait")
    tool.wait_line("driving to a frontier")
    tool.proc.send_signal(signal.SIGINT)
    code, out = tool.finish()
    assert code == 130 and mapper.end == pb.END_STOPPED_BY_REQUEST, out


def test_a_robot_that_goes_silent_is_lost(wire, mapper):
    mapper.speed = 1.0
    tool = Tool(wire, "--silent-s", "1.5", "explore", "--wait")
    tool.wait_line("driving to a frontier")
    mapper.close()                                                                  # the mapper is gone: no more statuses
    code, out = tool.finish()
    assert code == 3 and "LOST" in out, out


def test_stop_status_save_and_new_map(wire, mapper):
    code, out = Tool(wire, "status").finish()
    assert code == 0 and "idle" in out and "explore box (the last run's): x " in out    # rover-bot#148
    code, out = Tool(wire, "stop").finish()
    assert code == 0 and "nothing to stop" in out
    code, out = Tool(wire, "save", "front room").finish()
    assert code == 0 and "front room" in out and mapper.map_name == "front room"
    code, out = Tool(wire, "save", "   ").finish()
    assert code == 64
    first = mapper.map_id
    code, out = Tool(wire, "new-map").finish()
    assert code == 0 and mapper.map_id != first
    tool = Tool(wire, "explore", "--time-limit", "300")                             # without --wait: accepted, then it ends
    assert tool.finish()[0] == 0
    wait(lambda: mapper.state == pb.EXPLORE_EXPLORING, what="exploring")
    code, out = Tool(wire, "new-map").finish()
    assert code == 2 and "stop exploring first" in out
    code, out = Tool(wire, "stop").finish(60)
    assert code == 0 and mapper.end == pb.END_STOPPED_BY_REQUEST, out


def test_off_limits_and_load(wire, mapper):
    code, out = Tool(wire, "off-limits", "1.0", "0.5", "0.5", "1.0", "-1", "-1", "-0.5", "-0.8").finish()
    assert code == 0 and "2 off-limits rectangles" in out, out
    assert mapper.off_limits == [(0.5, 0.5, 1.0, 1.0), (-1.0, -1.0, -0.5, -0.8)]       # corners put in order
    code, out = Tool(wire, "off-limits", "0", "0", "0.01", "1").finish()
    assert code == 64 and mapper.off_limits == [(0.5, 0.5, 1.0, 1.0), (-1.0, -1.0, -0.5, -0.8)]
    assert Tool(wire, "off-limits", "1", "2", "3").finish()[0] == 64
    assert Tool(wire, "save", "porch").finish()[0] == 0
    code, out = Tool(wire, "off-limits").finish()
    assert code == 0 and mapper.off_limits == []
    code, out = Tool(wire, "load", "attic").finish()
    assert code == 2 and "no saved map called 'attic'" in out
    code, out = Tool(wire, "load", "porch").finish()
    assert code == 0 and mapper.map_name == "porch" and len(mapper.off_limits) == 2, out
    assert mapper.map_unverified, "a plain load is unverified"
    code, out = Tool(wire, "load", "porch", "--at-home").finish()
    assert code == 0 and "home marker" in out and not mapper.map_unverified, out       # the operator's word: the robot is at home
    code, out = Tool(wire, "status").finish()
    assert code == 0 and "NOT verified" not in out, out
    assert mapper.map_unverified is False
    code, out = Tool(wire, "load", "porch").finish()
    assert code == 0 and mapper.map_unverified
    code, out = Tool(wire, "status").finish()
    assert code == 0 and "position NOT verified" in out, out
    code, out = Tool(wire, "confirm-pose").finish()
    assert code == 0 and not mapper.map_unverified, out
    mapper.pose_lost = True                                                              # a lost pose, the robot on the marker
    code, out = Tool(wire, "confirm-pose", "--at-home").finish()
    assert code == 0 and "home marker" in out and mapper.confirmed_at_home and not mapper.pose_lost, out


def test_home_goes_in_phases_and_says_where_it_parked(wire, mapper):
    code, out = Tool(wire, "home", "--wait", "--time-limit", "120").finish(60)
    assert code == 0, out
    assert "accepted" in out and "going home: approach" in out and "going home: final" in out
    assert "parked at home, marker seen" in out and mapper.end == pb.END_DONE


def test_home_without_the_marker_and_with_no_way(wire, mapper):
    mapper.home_seen = False
    code, out = Tool(wire, "home", "--wait").finish(60)
    assert code == 0 and "NOT seen" in out, out
    mapper.home_blocked = True
    code, out = Tool(wire, "home", "--wait").finish(60)
    assert code != 0 and "no known way home" in out, out


def test_home_is_refused_while_a_run_is_on(wire, mapper):
    mapper.speed = 1.0
    assert Tool(wire, "explore", "--time-limit", "300").finish()[0] == 0
    wait(lambda: mapper.state == pb.EXPLORE_EXPLORING, what="exploring")
    code, out = Tool(wire, "home").finish()
    assert code == 2 and "already" in out, out
    assert Tool(wire, "stop").finish(60)[0] == 0


def test_no_mapper_is_exit_3(wire):
    code, out = Tool(wire, "--hear-s", "1.5", "status").finish()
    assert code == 3 and "no mapper heard" in out


def test_explore_without_a_box_says_no_box_and_a_status_without_one_says_so(wire, mapper):
    code, out = Tool(wire, "explore").finish()
    assert code == 0 and "accepted:" in out and "no box asked" in out, out
    code, out = Tool(wire, "explore", "--box", "-3", "-3", "3", "3").finish()
    assert "no box asked" not in out, out


# ---- joining saved maps (rover-bot#164) ----

def _two_saved(wire) -> None:
    assert Tool(wire, "save", "lab").finish()[0] == 0
    assert Tool(wire, "save", "lab later").finish()[0] == 0


def test_join_dry_run_waits_for_the_join_and_prints_the_transform(wire, mapper):
    _two_saved(wire)
    mapper.join_s = 2.0                                                    # the join takes a while: the answer comes after it
    code, out = Tool(wire, "join", "lab", "lab later", "--dry-run").finish(60)
    assert code == 0, out
    assert "computing (dry run)" in out                                    # MapStatus.join.running, before the answer
    assert "would join as 'join-lab-lab later' (dry run: nothing saved)" in out, out
    assert "B in A's frame: x +0.120 m, y -0.040 m, heading +3.00 deg" in out, out
    assert "matches used 14, left out 3; home marker used" in out, out
    assert "join-lab-lab later" not in mapper.saved                        # a dry run saves nothing


def test_join_saves_a_new_map_under_its_name_and_can_load_it(wire, mapper):
    _two_saved(wire)
    first = mapper.map_id
    code, out = Tool(wire, "join", "lab", "lab later", "--name", "lab joined").finish(60)
    assert code == 0 and "joined, saved as 'lab joined'" in out, out
    assert "lab joined" in mapper.saved and mapper.map_id == first           # saved, not loaded
    assert mapper.saved["lab"][0] == first                                 # A and B are as they were
    code, out = Tool(wire, "join", "lab", "lab later", "--name", "lab joined 2", "--load").finish(60)
    assert code == 0 and "loading it" in out, out
    wait(lambda: mapper.map_name == "lab joined 2", what="the joined map loaded")
    assert mapper.map_unverified, "a loaded join is unverified, as a load is"


def test_join_refusals(wire, mapper):
    _two_saved(wire)
    code, out = Tool(wire, "join", "lab", "attic").finish()
    assert code == 2 and "no saved map called 'attic'" in out, out
    mapper.join_plan["refuse"] = ("the matches are ambiguous: a rival set that agrees within itself has 7 claims the largest set "
                                  "(34 matches) has not, against 13 of the largest set's it has not (the limit 6)")
    code, out = Tool(wire, "join", "lab", "lab later").finish(60)
    assert code == 2 and "refused: the matches are ambiguous" in out and "(the limit 6)" in out, out
    assert "join 'lab' + 'lab later': REFUSED" in out, out
    assert not any(n.startswith("join-") for n in mapper.saved)
    mapper.join_plan["refuse"] = ""
    mapper.speed = 1.0
    assert Tool(wire, "explore", "--time-limit", "300").finish()[0] == 0
    wait(lambda: mapper.state == pb.EXPLORE_EXPLORING, what="exploring")
    code, out = Tool(wire, "join", "lab", "lab later", "--dry-run").finish()
    assert code == 2 and "while a run is on" in out, out
    assert Tool(wire, "stop").finish(60)[0] == 0


def test_join_with_an_alignment_says_whether_it_decided_and_how_far_b_ended_from_it(wire, mapper):
    _two_saved(wire)
    code, out = Tool(wire, "join", "lab", "lab later", "--dry-run", "--align", "0.4", "-0.3", "10").finish(60)
    assert code == 0, out
    assert "operator's alignment: x +0.400 m, y -0.300 m, heading +10.00 deg, checked against the evidence" in out, out
    assert "B's origin ended 0.37 m and -6.8 deg from it" in out, out       # from (0.128, -0.045), +3.2 deg: where the solve put B
    mapper.join_plan.update(needs_align=True, used=3, left_out=0, home=False)  # the matches alone are too thin
    code, out = Tool(wire, "join", "lab", "lab later", "--dry-run").finish(60)
    assert code == 2 and "too little evidence" in out and "operator's alignment" not in out, out
    code, out = Tool(wire, "join", "lab", "lab later", "--align", "0.4", "-0.3", "10").finish(60)
    assert code == 0 and "heading +10.00 deg, decided (the matches alone were refused: look at the walls)" in out and "saved as 'join-lab-lab later'" in out, out


def test_join_refuses_a_wrong_or_unusable_alignment(wire, mapper):
    _two_saved(wire)
    code, out = Tool(wire, "join", "lab", "lab later", "--align", "1.6", "0", "0").finish(60)
    assert code == 2 and "the operator's alignment is contradicted" in out and "the limit 14.2" in out, out
    assert "deg, not used: the join was refused" in out and "decided" not in out, out
    assert "B in A's frame: x +0.120 m" in out and "from it" in out, out     # where the evidence puts B, to place it again
    assert not any(n.startswith("join-") for n in mapper.saved)
    for bad in (("nan", "0", "0"), ("0", "inf", "0"), ("101", "0", "0"), ("0", "0", "400")):
        code, out = Tool(wire, "join", "lab", "lab later", "--align", *bad).finish()
        assert code == 64 and "the alignment is not usable" in out, out
    assert len({s.join.request_id for s in mapper.status_log if s.HasField("join")}) == 1      # none of them was sent


def test_join_says_when_the_mapper_does_not_know_alignments(wire, mapper):
    _two_saved(wire)
    mapper.knows_align = False
    code, out = Tool(wire, "join", "lab", "lab later", "--dry-run", "--align", "0.1", "0", "0").finish(60)
    assert code == 0 and "from before alignments: it answered without yours" in out, out


def test_an_alignment_on_the_wire_is_told_from_none():
    from robo import mapcontrol
    sent: list[pb.MapCommand] = []
    mc = mapcontrol.MapControl(sent.append)
    plain = mc.join_maps("lab", "porch")
    assert not plain.has_align and not any(13 <= f.number <= 16 for f, _ in plain.ListFields())   # the bytes of before
    zero = pb.MapCommand.FromString(mc.join_maps("lab", "porch", align=(0.0, 0.0, 0.0)).SerializeToString())
    assert zero.has_align and (zero.align_x_m, zero.align_y_m, zero.align_heading_rad) == (0, 0, 0)
    # a preview's answer sent back as it came: the same convention as the report's transform
    report = pb.MapJoinReport(request_id=1, has_transform=True, t_x_m=1.5, t_y_m=-0.25, t_heading_rad=0.5)
    cmd = mc.join_maps("lab", "porch", align=mapcontrol.join_transform(report))
    assert (cmd.align_x_m, cmd.align_y_m, cmd.align_heading_rad) == (1.5, -0.25, 0.5)
    assert mapcontrol.align_problem((100.0, -100.0, -2 * math.pi)) == "" and "finite" in mapcontrol.align_problem((0.0, 0.0, math.nan))


def test_join_arguments_are_checked_before_anything_is_sent(wire, mapper):
    assert Tool(wire, "join", "lab", "lab").finish()[0] == 64
    assert Tool(wire, "join", "lab", "   ").finish()[0] == 64
    assert Tool(wire, "join", "lab", "porch", "--dry-run", "--load").finish()[0] == 64
    assert Tool(wire, "join", "lab", "porch", "--align", "1", "2").finish()[0] != 0
    assert not any(s.HasField("join") for s in mapper.status_log)


def test_join_command_fields_and_the_restart_it_asks_for():
    from robo import mapcontrol
    sent: list[pb.MapCommand] = []
    t = [0.0]
    mc = mapcontrol.MapControl(sent.append, clock=lambda: t[0])
    cmd = mc.join_maps(" lab ", "porch", dry_run=True, load=True)
    assert (cmd.kind, cmd.join_a, cmd.join_b, cmd.name, cmd.dry_run, cmd.load_joined) == (
        pb.MAP_COMMAND_JOIN_MAPS, "lab", "porch", "", True, False)          # a dry run never loads
    cmd = mc.join_maps("lab", "porch", name="both", load=True)
    assert cmd.load_joined and not cmd.dry_run and cmd.name == "both"
    st = pb.MapStatus(map_id="m1", reply_to=cmd.request_id, reply_kind=pb.MAP_COMMAND_JOIN_MAPS, reply_accepted=True,
                      join=pb.MapJoinReport(request_id=cmd.request_id, joined=True, map_a="lab", map_b="porch",
                                            result_name="both"))
    mc.apply_status(st)
    assert mc.restarting                                                  # a join that loads restarts the mapper, as a load does
    assert mc.join_report(cmd.request_id) is not None and mc.join_report(cmd.request_id + 1) is None
    assert mapcontrol.join_default_name("a" * 40, "b" * 40) == ("join-" + "a" * 40 + "-" + "b" * 40)[:64]


# ---- continuing a saved map from here (rover-bot#164, MAP_COMMAND_JOIN_AND_CONTINUE) ----

def _saved_then_new(wire, mapper) -> None:
    """A saved map "lab", then a new map being built (unnamed, its map id), the robot standing at (1, 0.5) facing +y in it."""
    assert Tool(wire, "save", "lab").finish()[0] == 0
    assert Tool(wire, "new-map").finish()[0] == 0
    wait(lambda: mapper.map_id != mapper.saved["lab"][0], what="the new map")
    mapper._set_home_pose((1.0, 0.5, math.radians(90.0)), 0.0)


def test_continue_saves_the_map_being_built_joins_it_and_goes_on_with_the_pose_carried(wire, mapper):
    _saved_then_new(wire, mapper)
    built = mapper.map_id
    mapper.join_s = 1.0                                                    # the answer comes when the join is done
    code, out = Tool(wire, "continue", "lab", "--here", "porch").finish(60)
    assert code == 0, out
    assert "join 'lab' + 'porch' (continue 'lab' from here): computing" in out, out
    assert "joined, saved as 'join-lab-porch'" in out and "continuing from here: the mapper restarts" in out, out
    # (1, 0.5) through B's transform into A's frame, (0.12, -0.04) turned 3 degrees
    assert ("the robot in the joined map: x +1.092 m, y +0.512 m, heading +93.0 deg (± 0.050 m, 2.0 deg); "
            "continuing: the mapper restarts on it") in out, out
    assert mapper.saved["porch"][0] == built and "join-lab-porch" in mapper.saved  # B saved under its name, the join saved
    wait(lambda: mapper.map_name == "join-lab-porch", what="the mapper goes on with the joined map")
    assert not mapper.map_unverified, "the join's evidence verifies the carried pose"
    p = mapper._last_pose.map_pose
    assert (p.x_m, p.y_m, math.degrees(p.yaw_rad)) == pytest.approx((1.0925, 0.5117, 93.0), abs=1e-3)


def test_continue_dry_run_saves_only_the_map_being_built_and_does_not_restart(wire, mapper):
    _saved_then_new(wire, mapper)
    built = mapper.map_id
    code, out = Tool(wire, "continue", "lab", "--dry-run").finish(60)
    assert code == 0, out
    assert f"would join as 'join-lab-{built}' (dry run: only B saved)" in out, out
    assert "heading +93.0 deg (± 0.050 m, 2.0 deg); not continued" in out, out
    assert mapper.saved[built][0] == built                                 # B, unnamed, saved under its map id
    assert f"join-lab-{built}" not in mapper.saved and mapper.map_id == built and mapper.map_name == built


def test_continue_refusals(wire, mapper):
    assert Tool(wire, "save", "lab").finish()[0] == 0
    code, out = Tool(wire, "continue", "lab").finish()                    # "lab" is the map being built
    assert code == 2 and "'lab' is the map being built" in out, out
    assert Tool(wire, "new-map").finish()[0] == 0
    code, out = Tool(wire, "continue", "attic").finish()
    assert code == 2 and "no saved map called 'attic'" in out, out
    mapper.join_plan["refuse"] = "too little evidence: matches: 3 matches from 1 stations of B; too thin alone"
    built = mapper.map_id
    code, out = Tool(wire, "continue", "lab", "--here", "porch").finish(60)
    assert code == 2 and "refused: too little evidence" in out, out
    assert "join 'lab' + 'porch' (continue 'lab' from here): REFUSED" in out and "not carried into the joined map; not continued" in out, out
    assert not any(n.startswith("join-") for n in mapper.saved) and mapper.map_id == built
    mapper.join_plan["refuse"] = ""
    mapper.map_unverified = True
    code, out = Tool(wire, "continue", "lab").finish()
    assert code == 2 and "confirm the pose first" in out, out
    mapper.map_unverified, mapper.pose_lost = False, True
    code, out = Tool(wire, "continue", "lab").finish()
    assert code == 2 and "the pose is lost" in out, out
    mapper.pose_lost = False
    mapper.speed = 1.0
    assert Tool(wire, "explore", "--time-limit", "300").finish()[0] == 0
    wait(lambda: mapper.state == pb.EXPLORE_EXPLORING, what="exploring")
    code, out = Tool(wire, "continue", "lab").finish()
    assert code == 2 and "while a run is on" in out, out
    assert Tool(wire, "stop").finish(60)[0] == 0
    assert mapper.map_id == built


@pytest.mark.parametrize("knows,refusal", [(True, pb.REFUSAL_NOT_CONTINUED), (False, pb.REFUSAL_NONE)])   # False: an older mapper
def test_continue_not_gone_on_with_when_the_robot_moved_is_refused(wire, mapper, knows, refusal):
    _saved_then_new(wire, mapper)
    built = mapper.map_id
    mapper.join_moves, mapper.knows_not_continued = True, knows
    code, out = Tool(wire, "continue", "lab", "--here", "porch", "--name", "both").finish(60)
    assert code == 2 and "not continued: the robot moved" in out and "; not continued" in out, out
    assert "joined, not continued: joined as 'both'" in out and "refused" not in out.lower(), out
    assert "joined, saved as 'both'" in out, out                            # said as saved, with an older mapper too
    assert mapper.reply[3] == refusal
    assert "both" in mapper.saved and mapper.map_id == built                # the joined map is saved, the mapper stays on B


def test_continue_arguments_are_checked_before_anything_is_sent(wire, mapper):
    assert Tool(wire, "continue", "   ").finish()[0] == 64
    assert Tool(wire, "continue", "lab", "--here", "lab").finish()[0] == 64
    assert Tool(wire, "continue", "lab", "--here", "  ").finish()[0] == 64
    assert Tool(wire, "continue", "lab", "--name", "a\tb").finish()[0] == 64
    assert Tool(wire, "continue", "lab", "--align", "101", "0", "0").finish()[0] == 64
    assert not any(s.HasField("join") for s in mapper.status_log) and not mapper.saved


def test_continue_command_fields_and_the_restart_it_asks_for():
    from robo import mapcontrol
    sent: list[pb.MapCommand] = []
    t = [0.0]
    mc = mapcontrol.MapControl(sent.append, clock=lambda: t[0])
    cmd = mc.join_and_continue(" lab ", " porch ", name=" both ", dry_run=True, align=(0.1, 0.2, 0.3))
    assert (cmd.kind, cmd.join_a, cmd.join_b, cmd.name, cmd.dry_run, cmd.load_joined, cmd.has_align) == (
        pb.MAP_COMMAND_JOIN_AND_CONTINUE, "lab", "porch", "both", True, False, True) and sent[-1] is cmd
    plain = mc.join_and_continue("lab")
    assert (plain.join_b, plain.name, plain.dry_run, plain.has_align) == ("", "", False, False)   # B and the name: the robot's
    assert mc.joining                                                     # sent and not yet answered: a join is on

    def answer(c: pb.MapCommand, accepted: bool = True, **report) -> None:
        mc.apply_status(pb.MapStatus(map_id="m1", reply_to=c.request_id, reply_kind=c.kind, reply_accepted=accepted,
                                     join=pb.MapJoinReport(request_id=c.request_id, joined=accepted, continue_here=True, **report)))

    answer(cmd)
    assert not mc.restarting                                              # a dry run does not restart
    answer(plain, continued=True)
    assert mc.restarting and mc.restart()[2] == pb.MAP_COMMAND_JOIN_AND_CONTINUE
    assert mc.status_line().startswith("mapper: restarting for the joined map")
    t[0] += mapcontrol.RESTART_GAP_S + 1
    mc.apply_status(pb.MapStatus(map_id="m2"))                            # the restarted mapper, on the joined map
    assert not mc.restarting
    moved = mc.join_and_continue("lab")
    answer(moved, continued=False)                                        # saved but not gone on with: no restart
    assert not mc.restarting
    refused = mc.join_and_continue("lab")
    answer(refused, accepted=False)
    assert not mc.restarting and not mc.joining
