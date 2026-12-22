"""Driving a robot's mapper from the console (docs/interfaces.md §10): the messages, their keys and delivery, the console's
model (`robo.mapcontrol.MapControl`), and the fake robot's mapper (`FakeMapper`) answering them under the control rules."""
from __future__ import annotations

import math
import threading
import time

import pytest

import robo_v1_pb2 as pb
from robo import bus, mapcontrol
from robo.console.mapmodel import MapModel
from robo.controller import Controller
from robo.testing.slam_fake import FakeMapper
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(60)


# -- the messages ---------------------------------------------------------------------------------------
def _full_command() -> pb.MapCommand:
    return pb.MapCommand(
        requester="tom@mac console", request_id=1_700_000_000_123, kind=pb.MAP_COMMAND_EXPLORE, name="kitchen", at_home=True,
        join_a="lab", join_b="lab later", dry_run=True, load_joined=True,
        has_align=True, align_x_m=0.4, align_y_m=-0.3, align_heading_rad=0.17,
        limits=pb.ExploreLimits(has_box=True, box_min_x_m=-2.5, box_min_y_m=-1.0, box_max_x_m=3.0, box_max_y_m=4.5,
                                time_limit_s=300.0, speed_cap_mps=0.1, director=pb.DIRECTOR_EXTERNAL))


def _full_status() -> pb.MapStatus:
    return pb.MapStatus(
        map_id="map-20261207-090000", map_name="kitchen", saved_revision=4, explore_state=pb.EXPLORE_ENDED,
        activity=pb.ACTIVITY_BACKING_OFF, end_reason=pb.END_REFUSED, end_text="control is held by tom", refusal=pb.REFUSAL_CONTROL_HELD,
        frontiers_known=True, frontiers_left=7, explore_time_s=41.5, path_m=3.25,
        limits=_full_command().limits, reply_to=1_700_000_000_123, reply_kind=pb.MAP_COMMAND_EXPLORE,
        reply_accepted=True, reply_refusal=pb.REFUSAL_CONTROL_HELD, reply_text="control is held by tom",
        director=pb.DIRECTOR_EXTERNAL, last_choice_source=pb.CHOICE_ONBOARD_LATE, last_choice_reason="no choice came within wait_s",
        last_choice_decision_id=7, last_choice_candidate_id=3, home_phase="parked", home_park_error_m=0.07, home_seen=True,
        map_unverified=True, home_map=True, home_fixes=2, home_fix_age_s=31.5, home_fix_shift_m=0.12,
        home_stage_x_m=0.6, home_stage_y_m=-0.6, home_stage_valid=True,
        sensors=[pb.SensorStatus(kind=pb.SENSOR_GYRO, state=pb.SENSOR_ABSENT, reason="no report in 1.5 s")], no_gyro_run=True,
        join=pb.MapJoinReport(request_id=1_700_000_000_124, map_a="lab", map_b="lab later", result_name="join-lab-lab later",
                              has_transform=True, t_x_m=0.12, t_y_m=-0.04, t_heading_rad=0.05, matches_used=14, matches_left_out=3,
                              has_solved_origin=True, b_origin_x_m=0.13, b_origin_y_m=-0.045, b_origin_heading_rad=0.052,
                              has_align=True, align_x_m=0.4, align_y_m=-0.3, align_heading_rad=0.17, align_decided=True,
                              has_align_off=True, align_off_m=0.37, align_off_heading_rad=-0.12))


def test_keys_types_and_delivery(monkeypatch):
    monkeypatch.setenv("ROBO_NS", "t42")
    assert bus.map_command_key("rover") == "t42/robot/rover/map/command" == bus.robot_key("rover", "map/command")
    assert bus.map_status_key("rover") == "t42/robot/rover/map/status"
    assert bus.topic_of(bus.map_command_key("rover")) == ("rover", "map/command")
    assert bus.message_type(bus.map_command_key("rover")) is pb.MapCommand
    assert bus.message_type(bus.map_status_key("rover")) is pb.MapStatus
    # A command is never dropped; the status is reliable but dropped on congestion, as the map messages are.
    assert "map/command" not in bus.DROP_ON_CONGESTION and "map/command" not in bus.BEST_EFFORT
    assert "map/status" in bus.DROP_ON_CONGESTION and "map/status" not in bus.BEST_EFFORT


@pytest.mark.parametrize("msg", [_full_command(), _full_status()], ids=["MapCommand", "MapStatus"])
def test_every_field_survives_a_round_trip(msg):
    again = type(msg)().FromString(msg.SerializeToString())
    assert again == msg
    assert "header" in type(msg).DESCRIPTOR.fields_by_name
    for f in type(msg).DESCRIPTOR.fields:
        if f.message_type is None:                              # a filled field is not at its default
            assert getattr(msg, f.name) not in (0, "", False), f.name


def test_nothing_that_existed_changed():
    """Additive only: the earlier messages keep their field numbers, and a new enum starts at 0 = unspecified or none."""
    old = {"MapRequest": {"header": 1, "map_id": 2, "layers": 3}, "ControlState": {"holder_id": 2, "stopped": 6},
           "MapTiles": {"map_id": 2, "revision": 3, "full": 5, "tiles": 10, "stamp_clock": 14},
           "PoseEstimate": {"map_pose": 6, "state": 12, "flags": 13, "sources": 14}}
    for name, fields in old.items():
        d = getattr(pb, name).DESCRIPTOR.fields_by_name
        assert {k: d[k].number for k in fields} == fields
    for enum in ("MapCommandKind", "ExploreState", "ExploreActivity", "ExploreEnd", "MapRefusal", "ExploreDirector",
                 "ChoiceSource"):
        assert pb.DESCRIPTOR.enum_types_by_name[enum].values[0].number == 0
    numbers = [f.number for f in pb.MapStatus.DESCRIPTOR.fields]
    assert numbers == sorted(numbers) == list(range(1, 41))          # 40: the join's report (rover-bot#164); 38 and 39: the sensors' state and the no-gyro run (#205); 22 to 26: the explore director (#122); 27 to 29: go home (#149); 30: unverified (#46); 31 to 34: home map and fixes (#124); 35 to 37: the go-home staging pose (#148)
    ms = pb.MapStatus.DESCRIPTOR.fields_by_name
    assert {k: ms[k].number for k in ("home_map", "home_fixes", "home_fix_age_s", "home_fix_shift_m", "home_stage_x_m",
                                      "home_stage_y_m", "home_stage_valid")} == \
        {"home_map": 31, "home_fixes": 32, "home_fix_age_s": 33, "home_fix_shift_m": 34, "home_stage_x_m": 35,
         "home_stage_y_m": 36, "home_stage_valid": 37}
    assert pb.ExploreCandidates.DESCRIPTOR.fields_by_name["for_information"].number == 10     # untouched (rover-bot#148)
    assert [f.number for f in pb.ExploreLimits.DESCRIPTOR.fields] == list(range(1, 9))   # 8: director
    # Off limits and loading (#98) only added: the earlier commands, refusals and fields are where they were.
    assert [f.number for f in pb.MapCommand.DESCRIPTOR.fields] == list(range(1, 17))    # 8: at_home (rover-bot#46); 9 to 12: join, 13 to 16: its alignment (rover-bot#164)
    kinds = pb.DESCRIPTOR.enum_types_by_name["MapCommandKind"].values_by_name
    assert {k: kinds[k].number for k in ("MAP_COMMAND_SAVE_MAP", "MAP_COMMAND_SET_OFF_LIMITS", "MAP_COMMAND_LOAD_MAP")} == \
        {"MAP_COMMAND_SAVE_MAP": 4, "MAP_COMMAND_SET_OFF_LIMITS": 5, "MAP_COMMAND_LOAD_MAP": 6}
    assert kinds["MAP_COMMAND_GO_HOME"].number == 7
    assert kinds["MAP_COMMAND_CONFIRM_POSE"].number == 8
    assert kinds["MAP_COMMAND_JOIN_MAPS"].number == 9
    assert kinds["MAP_COMMAND_JOIN_AND_CONTINUE"].number == 10              # continue a saved map from here (rover-bot#164)
    # The join preview (rover-bot#164) only added: a saved map's grid by name, and B's origin after the solve.
    assert pb.MapRequest.DESCRIPTOR.fields_by_name["saved_map"].number == 4
    assert [f.number for f in pb.MapTiles.DESCRIPTOR.fields][-1] == pb.MapTiles.DESCRIPTOR.fields_by_name["saved_map"].number == 15
    assert [f.number for f in pb.MapJoinReport.DESCRIPTOR.fields] == list(range(1, 41))   # 21 to 24: B's solved origin; 25 to 32: the operator's alignment; 33 to 40: continuing from the join
    refusals = pb.DESCRIPTOR.enum_types_by_name["MapRefusal"].values_by_name
    assert (refusals["REFUSAL_CONTROL_NOT_GRANTED"].number, refusals["REFUSAL_BAD_OFF_LIMITS"].number,
            refusals["REFUSAL_NO_SUCH_MAP"].number, refusals["REFUSAL_JOIN_REFUSED"].number,
            refusals["REFUSAL_BAD_ALIGNMENT"].number, refusals["REFUSAL_NOT_CONTINUED"].number) == (12, 13, 14, 15, 16, 17)
    assert set(mapcontrol.REFUSAL_TEXT) == {v.number for v in refusals.values()}          # each has its words


# -- the console's model --------------------------------------------------------------------------------
class Clock:
    t = 100.0

    def __call__(self) -> float:
        return self.t


def _status(**kw) -> pb.MapStatus:
    return pb.MapStatus(map_id="m", explore_state=kw.pop("state", pb.EXPLORE_IDLE), **kw)


def _model() -> tuple[mapcontrol.MapControl, list[pb.MapCommand], Clock]:
    sent: list[pb.MapCommand] = []
    clock = Clock()
    return mapcontrol.MapControl(sent.append, requester="t", clock=clock), sent, clock


FREE = pb.ControlState(holder_id="")


def test_a_button_works_only_when_it_can():
    m, _, clock = _model()
    can = m.availability(online=True, control=FREE, holds_control=False, name="x")
    assert not any((can.explore.ok, can.stop.ok, can.new_map.ok, can.save.ok)) and "not been heard" in can.explore.why
    m.apply_status(_status())
    assert not m.availability(online=False, control=FREE, holds_control=False).explore.ok
    can = m.availability(online=True, control=FREE, holds_control=False, name="x")
    assert (can.explore.ok, can.stop.ok, can.new_map.ok, can.save.ok) == (True, False, True, True)
    # control: the explorer is an agent and never takes control from a person, so none may hold it
    assert "release it first" in m.availability(online=True, control=pb.ControlState(holder_id="me"), holds_control=True).explore.why
    other = pb.ControlState(holder_id="x", holder_label="pad", holder_role=pb.ROLE_HUMAN)
    assert "pad holds control" in m.availability(online=True, control=other, holds_control=False).explore.why
    assert "stop is latched" in m.availability(online=True, control=pb.ControlState(stopped=True), holds_control=False).explore.why
    assert not m.availability(online=True, control=None, holds_control=False).explore.ok
    # a name is needed to save; limits that cannot be used stop Explore
    assert not m.availability(online=True, control=FREE, holds_control=False, name="  ").save.ok
    assert not m.availability(online=True, control=FREE, holds_control=False, name="a" * 65).save.ok
    bad = pb.ExploreLimits(has_box=True, box_max_x_m=0.1)
    assert "box" in m.availability(online=True, control=FREE, holds_control=False, limits=bad).explore.why
    # exploring: Stop works, Explore and New map do not, Save still does; the status going stale takes it all away
    m.apply_status(_status(state=pb.EXPLORE_EXPLORING, activity=pb.ACTIVITY_DRIVING))
    can = m.availability(online=True, control=pb.ControlState(holder_id="roverslam-explore"), holds_control=False, name="x")
    assert (can.explore.ok, can.stop.ok, can.new_map.ok, can.save.ok) == (False, True, False, True)
    clock.t += mapcontrol.STATUS_STALE_S + 1
    assert not m.present() and not m.availability(online=True, control=FREE, holds_control=False).stop.ok


def test_commands_carry_rising_ids_and_the_answer_is_matched():
    m, sent, _ = _model()
    lim = pb.ExploreLimits(time_limit_s=120, speed_cap_mps=0.1)
    a, b = m.explore(lim), m.save_map("  hall ")
    assert [c.kind for c in sent] == [pb.MAP_COMMAND_EXPLORE, pb.MAP_COMMAND_SAVE_MAP]
    assert b.request_id > a.request_id and a.requester == "t" and a.limits == lim and b.name == "hall"
    assert m.pending
    m.apply_status(_status(reply_to=a.request_id, reply_kind=pb.MAP_COMMAND_EXPLORE, reply_accepted=False,
                           reply_refusal=pb.REFUSAL_CONTROL_HELD, reply_text="control is held by pad"))
    assert m.last_reply == (False, "control is held by pad") and m.pending            # the save is still out
    m.apply_status(_status(reply_to=b.request_id, reply_accepted=True, reply_text="saved"))
    assert m.last_reply == (True, "saved") and not m.pending


def test_a_join_is_still_waited_for_after_a_later_answer():
    # (rover-bot#164) the join's answer comes when it is done, after the answer to a save sent meanwhile
    m, _, _ = _model()
    j = m.join_maps("lab", "hall")
    s = m.save_map("x")
    m.apply_status(_status(reply_to=s.request_id, reply_accepted=True, reply_text="saved",
                           join=pb.MapJoinReport(request_id=j.request_id, running=True)))
    assert m.last_reply == (True, "saved") and j.request_id in m.sent
    m.apply_status(_status(reply_to=j.request_id, reply_kind=pb.MAP_COMMAND_JOIN_MAPS, reply_accepted=True,
                           reply_text="joined", join=pb.MapJoinReport(request_id=j.request_id, joined=True)))
    assert m.last_reply == (True, "joined") and m.last_reply_kind == pb.MAP_COMMAND_JOIN_MAPS and not m.sent
    # a join whose answer was missed is let go once its report says it is done
    j2 = m.join_maps("lab", "hall", name="b2")
    s2 = m.save_map("y")
    m.apply_status(_status(reply_to=s2.request_id, reply_accepted=True,
                           join=pb.MapJoinReport(request_id=j2.request_id, joined=False)))
    assert j2.request_id not in m.sent and not m.sent
    # other commands are still given up on when a later one is answered
    e = m.explore()
    s3 = m.save_map("z")
    m.apply_status(_status(reply_to=s3.request_id, reply_accepted=True))
    assert e.request_id not in m.sent


def test_a_continue_from_a_join_is_waited_for_as_a_join_is():
    # (rover-bot#164) MAP_COMMAND_JOIN_AND_CONTINUE is answered when its join is done, after a save sent meanwhile
    m, sent, clock = _model()
    j = m.join_and_continue("lab", "porch")
    assert sent[-1].kind == pb.MAP_COMMAND_JOIN_AND_CONTINUE and m.joining
    s = m.save_map("x")
    m.apply_status(_status(reply_to=s.request_id, reply_accepted=True, reply_text="saved",
                           join=pb.MapJoinReport(request_id=j.request_id, running=True, continue_here=True)))
    assert m.last_reply == (True, "saved") and j.request_id in m.sent
    clock.t += mapcontrol.ANSWER_WAIT_S + 1                         # the robot's report says it runs: still joining
    m.apply_status(_status(join=pb.MapJoinReport(request_id=j.request_id, running=True, continue_here=True)))
    assert m.joining and not m.join_can("lab", "porch", "", online=True)[0].ok
    m.apply_status(_status(reply_to=j.request_id, reply_kind=pb.MAP_COMMAND_JOIN_AND_CONTINUE, reply_accepted=True,
                           reply_text="joined", join=pb.MapJoinReport(request_id=j.request_id, joined=True, continue_here=True,
                                                                      continued=True)))
    assert m.last_reply == (True, "joined") and m.last_reply_kind == pb.MAP_COMMAND_JOIN_AND_CONTINUE and not m.sent
    assert m.restarting and "restarting for the joined map" in m.status_line()
    # one whose answer was missed is let go once its report says it is done
    j2 = m.join_and_continue("lab")
    s2 = m.save_map("y")
    m.apply_status(_status(reply_to=s2.request_id, reply_accepted=True,
                           join=pb.MapJoinReport(request_id=j2.request_id, joined=False, continue_here=True)))
    assert not m.sent


@pytest.mark.parametrize("refusal", [pb.REFUSAL_NOT_CONTINUED, pb.REFUSAL_NONE, pb.REFUSAL_POSE_LOST, pb.REFUSAL_BUSY])
def test_a_joined_map_not_continued_is_said_as_joined_whatever_the_refusal(refusal):
    # (rover-bot#164) a mapper from before REFUSAL_NOT_CONTINUED answers NONE, POSE_LOST or BUSY: its report tells it all the same
    m, _, _ = _model()

    def answered(text="", code=refusal, **report):
        c = m.join_and_continue("lab", "porch")
        m.apply_status(_status(reply_to=c.request_id, reply_kind=c.kind, reply_accepted=False, reply_refusal=code, reply_text=text,
                               join=pb.MapJoinReport(request_id=c.request_id, continue_here=True, **report)))
        assert not m.restarting
        return m.refused_as, m.last_reply

    assert answered("the rover moved", joined=True) == ("joined, not continued", (False, "the rover moved"))
    assert answered(joined=True) == ("joined, not continued", (False, "the joined map was not gone on with"))      # no words of its own
    assert answered("sd too large", joined=True, dry_run=True) == ("would join, not continue", (False, "sd too large"))
    assert answered("too thin", pb.REFUSAL_JOIN_REFUSED, joined=False) == ("refused", (False, "too thin"))         # a join refused: as it was
    # the next command's refusal is a plain one, the old report still in the status
    assert answered("moved", joined=True)[0] == "joined, not continued"
    old = m.status.join
    s = m.save_map("x")
    m.apply_status(_status(reply_to=s.request_id, reply_accepted=False, reply_refusal=pb.REFUSAL_BUSY, reply_text="busy", join=old))
    assert (m.refused_as, m.last_reply) == ("refused", (False, "busy"))


def test_join_lines_say_a_continue_and_where_the_robot_is_carried():
    r = pb.MapJoinReport(request_id=7, running=True, map_a="lab", map_b="porch", result_name="join-lab-porch", continue_here=True)
    assert mapcontrol.join_lines(r) == ["join 'lab' + 'porch' (continue 'lab' from here): computing"]
    r.running, r.joined, r.continued, r.seconds = False, True, True, 2.5
    r.has_carried_pose, r.carried_x_m, r.carried_y_m, r.carried_heading_rad = True, 1.25, -0.5, math.radians(90.0)
    r.carried_sd_m, r.carried_sd_heading_rad = 0.05, math.radians(2.0)
    lines = mapcontrol.join_lines(r)
    assert lines[0] == "join 'lab' + 'porch' (continue 'lab' from here): joined, saved as 'join-lab-porch', 2.5 s"
    assert lines[1] == ("the robot in the joined map: x +1.250 m, y -0.500 m, heading +90.0 deg (± 0.050 m, 2.0 deg); "
                        "continuing: the mapper restarts on it")
    r.dry_run, r.continued = True, False
    lines = mapcontrol.join_lines(r)
    assert "would join as 'join-lab-porch' (dry run: only B saved)" in lines[0] and lines[1].endswith("; not continued")
    r.joined, r.dry_run, r.has_carried_pose = False, False, False
    assert mapcontrol.join_lines(r)[:2] == ["join 'lab' + 'porch' (continue 'lab' from here): REFUSED, 2.5 s",
                                            "the robot's pose was not carried into the joined map; not continued"]
    plain = pb.MapJoinReport(request_id=8, map_a="lab", map_b="porch", joined=True, result_name="j")
    assert mapcontrol.join_lines(plain)[0] == "join 'lab' + 'porch': joined, saved as 'j'"       # a plain join: as it was
    assert not any("robot in the joined map" in ln for ln in mapcontrol.join_lines(plain))


def test_a_command_nobody_answers_is_given_up_on():
    m, _, clock = _model()
    m.stop_exploring()
    assert m.pending
    clock.t += mapcontrol.ANSWER_WAIT_S + 0.1
    assert not m.pending


def test_the_status_line_says_state_activity_frontiers_and_time():
    m, _, _ = _model()
    assert m.status_line() == "mapper: not heard from"
    m.apply_status(_status())
    assert m.status_line() == "mapper: idle"
    lim = pb.ExploreLimits(time_limit_s=600, speed_cap_mps=0.15)
    m.apply_status(_status(state=pb.EXPLORE_EXPLORING, activity=pb.ACTIVITY_SWEEPING, frontiers_known=True,
                           frontiers_left=5, explore_time_s=42, limits=lim))
    assert m.status_line() == "mapper: exploring, sweeping, 5 frontiers left, 42 s of 600"
    assert m.limits_in_force() == "in force: 600 s, at most 0.15 m/s, no box (the whole map)"
    lim.has_box, lim.box_min_x_m, lim.box_max_x_m, lim.box_min_y_m, lim.box_max_y_m = True, -1, 2, 0, 3
    lim.speed_cap_mps = 0
    m.apply_status(_status(state=pb.EXPLORE_EXPLORING, limits=lim))
    assert m.limits_in_force() == "in force: 600 s, its own speed, x -1..2, y 0..3 m"
    m.apply_status(_status(state=pb.EXPLORE_ENDED))
    assert m.limits_in_force() == ""                                    # none while no run is on
    m.apply_status(_status(state=pb.EXPLORE_ENDED, end_reason=pb.END_REFUSED, refusal=pb.REFUSAL_POSE_LOST))
    assert "refused: the pose is lost" in m.status_line()
    m.apply_status(_status(state=pb.EXPLORE_ENDED, end_reason=pb.END_STOPPED_BY_PERSON, end_text="control lost: pad",
                           explore_time_s=9))
    assert m.status_line() == "mapper: ended, stopped by a person, control lost: pad, after 9 s"


def test_an_idle_status_line_carries_how_the_mapper_started():
    m, _, _ = _model()
    m.apply_status(_status(end_text=""))
    assert m.status_line() == "mapper: idle"                           # nothing to say: unchanged
    start = "continuing map m1 after a power cut (it was not closed cleanly), pose verified (view matches)"
    m.apply_status(_status(end_text=start))
    assert m.status_line() == "mapper: idle, " + start
    m.apply_status(_status(end_text="NEW map: the view differs"))
    assert m.status_line() == "mapper: idle, NEW map: the view differs"
    m.apply_status(_status(end_text="mapping (driven by hand): 3 stations"))
    assert m.status_line() == "mapper: idle"                           # the hand-drive note is not a start line
    m.apply_status(_status(state=pb.EXPLORE_EXPLORING, activity=pb.ACTIVITY_SWEEPING, end_text=start,
                           limits=pb.ExploreLimits(time_limit_s=600)))
    assert m.status_line() == "mapper: exploring, sweeping, 0 s of 600"   # a run: unchanged


def test_limits_and_names_are_checked_the_same_way_everywhere():
    assert mapcontrol.limits_problem(pb.ExploreLimits()) == ""
    assert mapcontrol.limits_problem(pb.ExploreLimits(time_limit_s=-1))
    assert mapcontrol.limits_problem(pb.ExploreLimits(time_limit_s=7200))
    assert mapcontrol.limits_problem(pb.ExploreLimits(speed_cap_mps=0.01))
    assert mapcontrol.limits_problem(pb.ExploreLimits(speed_cap_mps=2.0))
    assert mapcontrol.limits_problem(pb.ExploreLimits(has_box=True, box_min_x_m=0, box_max_x_m=1, box_min_y_m=0, box_max_y_m=0.2))
    assert mapcontrol.name_problem("living room") == "" and mapcontrol.name_problem("a\nb") and mapcontrol.name_problem("")


def test_off_limits_rectangles_are_checked_and_snapped_to_whole_cells():
    assert mapcontrol.off_limits_problem([]) == ""
    assert mapcontrol.off_limits_problem([(0, 0, 0.02, 1)]) == ""                       # a side of exactly 0.02 m
    assert "rectangle 2" in mapcontrol.off_limits_problem([(0, 0, 1, 1), (0, 0, 0.01, 1)])
    assert mapcontrol.off_limits_problem([(0, 0, float("nan"), 1)])
    assert mapcontrol.off_limits_problem([(0, 0, 2000, 1)])
    assert "more than 64" in mapcontrol.off_limits_problem([(0, 0, 1, 1)] * 65)
    # A drag from (0.52, 0.31) back to (0.11, -0.04) covers the cells it touches: grown out to 0.05 m cells.
    assert mapcontrol.snap_rect(0.52, 0.31, 0.11, -0.04, 0.05) == (0.1, -0.05, 0.55, 0.35)
    assert mapcontrol.snap_rect(0.1, 0.1, 0.1, 0.1, 0.05) == (0.1, 0.1, 0.15, 0.15)      # at least one cell
    assert mapcontrol.snap_rect(-0.1, 0.2, 0.3, 0.4, 0.05) == (-0.1, 0.2, 0.3, 0.4)        # already on cell edges


def test_mark_and_load_commands_and_when_they_work():
    m, sent, clock = _model()
    m.apply_status(_status())
    can = m.availability(online=True, control=FREE, holds_control=False, name="")
    assert can.mark.ok and not can.load.ok and "name" in can.load.why
    assert m.availability(online=True, control=FREE, holds_control=False, name="hall").load.ok
    cmd = m.set_off_limits([(0.0, 0.0, 0.5, 0.25), (1.0, 1.0, 2.0, 1.5)])
    assert cmd.kind == pb.MAP_COMMAND_SET_OFF_LIMITS and sent[-1] is cmd
    assert mapcontrol.rects_of(cmd.off_limits) == [(0.0, 0.0, 0.5, 0.25), (1.0, 1.0, 2.0, 1.5)]
    assert m.pending_off_limits() == [(0.0, 0.0, 0.5, 0.25), (1.0, 1.0, 2.0, 1.5)] and m.off_limits() == []
    m.apply_status(_status(reply_to=cmd.request_id, reply_accepted=True, off_limits=cmd.off_limits))
    assert m.pending_off_limits() is None and m.off_limits() == [(0.0, 0.0, 0.5, 0.25), (1.0, 1.0, 2.0, 1.5)]
    load = m.load_map(" hall ")
    assert load.kind == pb.MAP_COMMAND_LOAD_MAP and load.name == "hall"
    clock.t += mapcontrol.ANSWER_WAIT_S + 1
    exploring = m.availability(online=True, control=FREE, holds_control=False, name="hall")
    assert exploring.load.ok
    m.apply_status(_status(state=pb.EXPLORE_EXPLORING))
    exploring = m.availability(online=True, control=FREE, holds_control=False, name="hall")
    assert not exploring.load.ok and "stop exploring" in exploring.load.why and exploring.mark.ok
    gone = m.availability(online=False, control=FREE, holds_control=False, name="hall")
    assert not gone.mark.ok and not gone.load.ok


# -- the fake robot's mapper, on a bus ------------------------------------------------------------------
@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


class Console:
    """A console's side without a window: the model, the bus, a Controller for a person's control."""

    def __init__(self, wire: Wire) -> None:
        self.bus = wire.bus()
        self.rid = wire.description.id
        self.control = mapcontrol.MapControl(lambda c: self.bus.publish(bus.map_command_key(self.rid), c), requester="test")
        self.statuses: list[pb.MapStatus] = []
        self.poses: list[pb.PoseEstimate] = []
        self.tiles: list[pb.MapTiles] = []
        self.lock = threading.Lock()
        self.bus.subscribe(bus.map_status_key(self.rid), self._status)
        self.bus.subscribe(bus.pose_key(self.rid), lambda k, m: self.poses.append(m))
        self.bus.subscribe(bus.map_tiles_key(self.rid), lambda k, m: self.tiles.append(m))
        self.person = Controller(wire.bus(), wire.description, role=pb.ROLE_HUMAN, label="person")

    def _status(self, _k: str, m: pb.MapStatus) -> None:
        with self.lock:
            self.statuses.append(m)
            self.control.apply_status(m)

    @property
    def status(self) -> pb.MapStatus:
        return self.control.status or pb.MapStatus()

    def wait(self, pred, timeout: float = 10.0, what: str = "") -> None:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return
            time.sleep(0.02)
        raise AssertionError(f"timed out: {what}; status {self.status}")


@pytest.fixture
def mapper(wire):
    c = Console(wire)
    m = FakeMapper(wire.bus(), wire.description, speed=6.0).start()
    # The mapper's own controller must have heard the robot's ControlState too, or a start is refused as unfit (a race
    # under load: the person's controller hearing it says nothing about the mapper's).
    c.wait(lambda: c.control.present() and c.person.control_state is not None and bool(c.poses)
           and m.controller.control_state is not None, what="the mapper is there")
    yield c, m, wire
    m.close()
    c.person.shutdown("test over")


def _answered(c: Console, cmd: pb.MapCommand) -> pb.MapStatus:
    c.wait(lambda: c.status.reply_to == cmd.request_id, what="the command is answered")
    return c.status


def test_idle_then_explore_drives_the_room_and_ends_done(mapper):
    c, m, wire = mapper
    assert c.status.explore_state == pb.EXPLORE_IDLE and c.status.activity == pb.ACTIVITY_NONE
    start_pose = c.poses[-1].map_pose
    cmd = c.control.explore(pb.ExploreLimits(time_limit_s=300, speed_cap_mps=0.1))
    st = _answered(c, cmd)
    assert st.reply_accepted and st.reply_kind == pb.MAP_COMMAND_EXPLORE
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING and c.status.activity != pb.ACTIVITY_STARTING, what="exploring")
    assert c.status.limits.time_limit_s == 300 and c.status.limits.speed_cap_mps == pytest.approx(0.1)
    assert c.status.limits.has_box                                                   # the default area is stated
    holder = c.person.control_state
    c.wait(lambda: c.person.control_state.holder_id == "fake-mapper-explore", what="the explorer holds control")
    c.wait(lambda: len(c.tiles) > 0 and c.status.frontiers_known, what="the map grows")
    seen = {s.activity for s in c.statuses}
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, timeout=25, what="the run ends")
    seen |= {s.activity for s in c.statuses}
    assert c.status.end_reason == pb.END_DONE and c.status.frontiers_left == 0
    assert {pb.ACTIVITY_STARTING, pb.ACTIVITY_DRIVING, pb.ACTIVITY_SWEEPING, pb.ACTIVITY_FINISHING} <= seen
    assert max(p.map_pose.x_m for p in c.poses) > start_pose.x_m + 1.0              # the pose moved
    assert any(t.full or t.tiles for t in c.tiles)
    c.wait(lambda: c.person.control_state.holder_id == "", what="control is released at the end")
    left = [s.frontiers_left for s in c.statuses if s.explore_state == pb.EXPLORE_EXPLORING and s.frontiers_known]
    assert left == sorted(left, reverse=True) and left[0] > left[-1]               # frontiers only go down
    assert holder is not None


def test_stop_exploring_ends_it_and_releases_control(mapper):
    c, m, _ = mapper
    c.control.explore()
    c.wait(lambda: c.person.control_state.holder_id == "fake-mapper-explore", what="the explorer holds control")
    t0 = time.monotonic()
    cmd = c.control.stop_exploring()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, what="ended")
    assert c.status.end_reason == pb.END_STOPPED_BY_REQUEST and time.monotonic() - t0 < 3
    assert _answered(c, cmd).reply_accepted
    c.wait(lambda: c.person.control_state.holder_id == "", what="released")
    assert not c.status.activity or c.status.activity == pb.ACTIVITY_NONE
    again = c.control.stop_exploring()                                              # nothing to stop
    assert not _answered(c, again).reply_accepted


def test_a_start_is_refused_while_a_person_holds_control_and_says_so(mapper):
    c, m, _ = mapper
    c.person.take()
    c.wait(lambda: c.person.holds_control, what="the person holds control")
    cmd = c.control.explore()
    st = _answered(c, cmd)
    assert not st.reply_accepted and st.reply_refusal == pb.REFUSAL_CONTROL_HELD and "person" in st.reply_text
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, what="ended")
    assert c.status.end_reason == pb.END_REFUSED and c.status.refusal == pb.REFUSAL_CONTROL_HELD
    assert c.person.holds_control and c.person.control_state.holder_id == c.person.id     # the person was not disturbed
    # The same rule for the console's model: it would not have offered the button.
    assert not c.control.availability(online=True, control=c.person.control_state, holds_control=True).explore.ok


def test_other_refusals_name_their_reason(mapper):
    c, m, _ = mapper
    m.pose_lost = True
    st = _answered(c, c.control.explore())
    assert st.reply_refusal == pb.REFUSAL_POSE_LOST and st.end_reason == pb.END_REFUSED
    m.pose_lost, m.map_unverified = False, True
    assert _answered(c, c.control.explore()).reply_refusal == pb.REFUSAL_MAP_UNVERIFIED
    m.map_unverified = False
    assert _answered(c, c.control.explore(pb.ExploreLimits(time_limit_s=99999))).reply_refusal == pb.REFUSAL_BAD_LIMITS
    c.person.take()
    c.wait(lambda: c.person.holds_control)
    c.person.stop("test")                                                           # a latched Stop
    c.wait(lambda: c.person.stopped, what="the stop is latched")
    c.person.release()
    c.wait(lambda: not c.person.control_state.holder_id and c.person.stopped, what="free but stopped")
    assert _answered(c, c.control.explore()).reply_refusal == pb.REFUSAL_STOP_LATCHED
    assert mapcontrol.REFUSAL_TEXT[pb.REFUSAL_STOP_LATCHED] in c.control.status_line()


def test_confirm_pose_lifts_the_unverified_refusal_and_not_during_a_run(mapper):
    c, m, _ = mapper
    m.map_unverified = True
    assert _answered(c, c.control.explore()).reply_refusal == pb.REFUSAL_MAP_UNVERIFIED
    st = _answered(c, c.control.confirm_pose())
    assert st.reply_accepted and st.reply_kind == pb.MAP_COMMAND_CONFIRM_POSE and not m.map_unverified
    assert _answered(c, c.control.explore(pb.ExploreLimits(time_limit_s=300, speed_cap_mps=0.1))).reply_accepted
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING, what="exploring")
    m.map_unverified = True                                                          # (a run is on: the word is refused)
    st = _answered(c, c.control.confirm_pose())
    assert not st.reply_accepted and st.reply_refusal == pb.REFUSAL_BUSY and m.map_unverified
    _answered(c, c.control.stop_exploring())


def test_the_status_says_unverified_and_the_confirm_button_follows_it(mapper):
    """MapStatus.map_unverified (rover-bot#46): the Map tab's "Confirm position" is shown only while it is set."""
    c, m, _ = mapper
    m.map_unverified = True
    c.control.explore()                                   # any answer makes the fake publish its status again
    c.wait(lambda: c.status.map_unverified, what="the status says unverified")
    assert c.control.unverified and "NOT verified" in c.control.status_line()
    can = c.control.availability(online=True, control=FREE, holds_control=False, name="hall")
    assert can.confirm_pose.ok and "where the map says" in can.confirm_pose.why
    st = _answered(c, c.control.confirm_pose())
    assert st.reply_accepted and not st.map_unverified and not c.control.unverified
    can = c.control.availability(online=True, control=FREE, holds_control=False, name="hall")
    assert not can.confirm_pose.ok and "verified already" in can.confirm_pose.why


def test_confirm_pose_finds_a_lost_pose_again_and_at_home_says_so(mapper):
    """CONFIRM_POSE on a LOST pose (rover-bot#46): the word clears it, with at_home (8) the robot stands on the home marker."""
    c, m, _ = mapper
    m.pose_lost = True
    assert _answered(c, c.control.explore()).reply_refusal == pb.REFUSAL_POSE_LOST
    can = c.control.availability(online=True, control=FREE, holds_control=False, name="hall", pose_lost=True)
    assert can.confirm_pose.ok and "LOST" in can.confirm_pose.why
    can = c.control.availability(online=True, control=FREE, holds_control=False, name="hall", pose_lost=False)
    assert not can.confirm_pose.ok and "verified already" in can.confirm_pose.why
    st = _answered(c, c.control.confirm_pose())
    assert st.reply_accepted and not m.pose_lost and not m.confirmed_at_home
    m.pose_lost = True
    st = _answered(c, c.control.confirm_pose(at_home=True))
    assert st.reply_accepted and "home marker" in st.reply_text and not m.pose_lost and m.confirmed_at_home
    assert _answered(c, c.control.explore(pb.ExploreLimits(time_limit_s=300, speed_cap_mps=0.1))).reply_accepted
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING, what="exploring")
    st = _answered(c, c.control.confirm_pose(at_home=True))                         # (a run is on: refused)
    assert not st.reply_accepted and st.reply_refusal == pb.REFUSAL_BUSY
    _answered(c, c.control.stop_exploring())


def test_load_at_home_says_so_and_the_map_is_verified(mapper):
    """MapCommand.at_home (8) on LOAD_MAP (rover-bot#46): the robot was set on the home marker; the loaded map needs no check."""
    c, m, _ = mapper
    assert _answered(c, c.control.save_map("kitchen")).reply_accepted
    cmd = c.control.load_map(" kitchen ", at_home=True)
    assert cmd.kind == pb.MAP_COMMAND_LOAD_MAP and cmd.name == "kitchen" and cmd.at_home
    loaded = _answered(c, cmd)
    assert loaded.reply_accepted and "home marker" in loaded.reply_text and not loaded.map_unverified
    assert not m.map_unverified
    # the plain load is sent only now: sent before, the mapper may have applied it (and set map_unverified) by the time
    # the line above reads the mapper's state (robo-control#191)
    plain_cmd = c.control.load_map("kitchen")
    assert not plain_cmd.at_home                                                      # a plain load carries no such word
    plain = _answered(c, plain_cmd)
    assert plain.reply_accepted and plain.map_unverified and "unverified" in plain.reply_text


def test_a_persons_take_ends_the_run_at_once_and_it_does_not_resume(mapper):
    c, m, _ = mapper
    c.control.explore()
    c.wait(lambda: c.person.control_state.holder_id == "fake-mapper-explore" and c.status.activity in
           (pb.ACTIVITY_DRIVING, pb.ACTIVITY_SWEEPING), what="exploring")
    intents = []
    c.bus.subscribe(bus.robot_key(c.rid, "cmd/intent"), lambda k, msg: intents.append((time.monotonic(), msg)))
    c.person.take()
    c.wait(lambda: c.person.holds_control, what="the person got control (a human takes from an agent)")
    t_take = time.monotonic()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, what="ended")
    assert c.status.end_reason == pb.END_STOPPED_BY_PERSON and time.monotonic() - t_take < 2
    time.sleep(1.5)                                                                 # long enough for it to resume, if it would
    assert c.status.explore_state == pb.EXPLORE_ENDED and c.person.holds_control
    late = [m_ for t, m_ in intents if t > t_take + 0.5 and m_.controller_id == "fake-mapper-explore"]
    assert not late, "the explorer went on sending intents after a person took control"


def test_the_consoles_ordinary_stop_ends_exploring(mapper):
    c, m, _ = mapper
    c.control.explore()
    c.wait(lambda: c.person.control_state.holder_id == "fake-mapper-explore", what="exploring")
    c.person.stop("STOP button")                                                    # from a console that does not hold control
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, what="ended")
    assert c.status.end_reason == pb.END_STOPPED_BY_PERSON
    time.sleep(1.0)
    assert c.status.explore_state == pb.EXPLORE_ENDED                               # and it does not start again


def test_the_time_limit_ends_the_run(mapper):
    c, m, _ = mapper
    c.control.explore(pb.ExploreLimits(time_limit_s=2))
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, timeout=15, what="ended")
    assert c.status.end_reason == pb.END_TIME_LIMIT and c.status.explore_time_s >= 2


def test_new_map_and_save(mapper):
    c, m, _ = mapper
    first = c.status.map_id
    saved = _answered(c, c.control.save_map("living room"))
    assert saved.reply_accepted and saved.map_name == "living room" and saved.saved_revision == 1
    assert not _answered(c, c.control.save_map("  ")).reply_accepted
    new = _answered(c, c.control.new_map())
    assert new.reply_accepted and new.map_id != first and new.map_name == "" and new.saved_revision == 0
    c.control.explore()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING and c.status.activity != pb.ACTIVITY_STARTING)
    busy = _answered(c, c.control.new_map())
    assert not busy.reply_accepted and busy.reply_refusal == pb.REFUSAL_BUSY          # not while it explores
    c.control.stop_exploring()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED)


def test_a_request_is_acted_on_once(mapper):
    c, m, _ = mapper
    cmd = c.control.save_map("once")
    _answered(c, cmd)
    c.bus.publish(bus.map_command_key(c.rid), cmd)                                  # the same request_id again
    time.sleep(0.5)
    assert c.status.saved_revision == 1


def test_status_is_heard_at_least_every_two_seconds_idle(mapper):
    c, m, _ = mapper
    n = len(c.statuses)
    time.sleep(2.6)
    assert len(c.statuses) > n


def test_off_limits_are_set_whole_said_in_the_status_and_drawn_in_their_layer(mapper):
    c, m, _ = mapper
    ok = _answered(c, c.control.set_off_limits([(0.5, 0.5, 1.0, 0.75), (-0.2, -0.2, 0.0, 0.0)]))
    assert ok.reply_accepted and ok.reply_kind == pb.MAP_COMMAND_SET_OFF_LIMITS
    assert mapcontrol.rects_of(ok.off_limits) == [(0.5, 0.5, 1.0, 0.75), (-0.2, -0.2, 0.0, 0.0)]
    c.wait(lambda: any(t.layer == "off_limits" for msg in c.tiles for t in msg.tiles), what="the off_limits layer")
    model = MapModel()
    for msg in list(c.tiles):
        model.apply_tiles(msg)
    layer = {(tx, ty): v for (name, tx, ty), (_, v) in model.tiles.items() if name == "off_limits"}
    assert set(layer) == {(0, 0), (-1, -1)}                       # the cells of x 0.5..1, y 0.5..0.75 and round 0
    assert int(layer[(0, 0)].sum()) == 10 * 5 and int(layer[(-1, -1)].sum()) == 4 * 4
    assert layer[(0, 0)][10, 10] == 1 and layer[(0, 0)][15, 10] == 0     # row = y cell, column = x cell
    assert not model.needs_full                                          # the layer did not break the revisions
    bad = _answered(c, c.control.set_off_limits([(0.5, 0.5, 1.0, 0.75), (0, 0, 0.01, 1)]))
    assert not bad.reply_accepted and bad.reply_refusal == pb.REFUSAL_BAD_OFF_LIMITS and "rectangle 2" in bad.reply_text
    assert len(bad.off_limits) == 2                                      # all or nothing: the old list stands
    n = len(c.tiles)
    none = _answered(c, c.control.set_off_limits([]))
    assert none.reply_accepted and list(none.off_limits) == []
    c.wait(lambda: len(c.tiles) > n, what="the layer cleared")
    for msg in list(c.tiles)[n:]:
        model.apply_tiles(msg)
    assert all(not v.any() for (name, *_), (_, v) in model.tiles.items() if name == "off_limits")


def test_a_saved_map_can_be_loaded_by_name_with_its_off_limits(mapper):
    c, m, _ = mapper
    first = c.status.map_id
    _answered(c, c.control.set_off_limits([(0.5, 0.5, 1.0, 1.0)]))
    assert _answered(c, c.control.save_map("kitchen")).reply_accepted
    new = _answered(c, c.control.new_map())
    assert new.map_id != first and list(new.off_limits) == [] and list(new.saved_maps) == ["kitchen"]
    missing = _answered(c, c.control.load_map("attic"))
    assert not missing.reply_accepted and missing.reply_refusal == pb.REFUSAL_NO_SUCH_MAP and "attic" in missing.reply_text
    loaded = _answered(c, c.control.load_map("kitchen"))
    assert loaded.reply_accepted and loaded.map_id == first and loaded.map_name == "kitchen"
    assert mapcontrol.rects_of(loaded.off_limits) == [(0.5, 0.5, 1.0, 1.0)]
    c.control.explore()                                  # a continued map is unverified: the robot will not explore it
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED and c.status.refusal == pb.REFUSAL_MAP_UNVERIFIED,
           what="refused as unverified")


def test_go_home_drives_in_phases_and_parks_with_what_it_saw(mapper):
    c, m, _ = mapper
    st = _answered(c, c.control.go_home(pb.ExploreLimits(time_limit_s=120, speed_cap_mps=0.1)))
    assert st.reply_accepted and st.reply_kind == pb.MAP_COMMAND_GO_HOME
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, timeout=25, what="the run ends")
    phases = [s.home_phase for s in c.statuses if s.explore_state == pb.EXPLORE_EXPLORING]
    assert [p for i, p in enumerate(phases) if p and p not in phases[:i]] == ["approach", "search", "final"]
    end = c.status
    assert end.end_reason == pb.END_DONE and end.home_phase == "parked" and end.home_seen
    assert 0 < end.home_park_error_m < 0.1 and "parked" in end.end_text
    assert "parked at home, marker seen" in c.control.status_line()
    # The mapper sets the parked pose as it ends the run and publishes it on its next pose tick: ENDED can be heard
    # before that pose (robo-control#191), so the pose is waited for, not read as of the status.
    c.wait(lambda: abs(c.poses[-1].map_pose.x_m) <= 0.01 and abs(c.poses[-1].map_pose.y_m) <= 0.01
           and abs(c.poses[-1].map_pose.yaw_rad) <= 0.01, what="the pose is the parked one, on the marker")
    c.wait(lambda: c.person.control_state.holder_id == "", what="control is released")


def test_go_home_without_the_marker_says_so(mapper):
    c, m, _ = mapper
    m.home_seen = False
    c.control.go_home()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, timeout=25, what="the run ends")
    assert c.status.home_phase == "parked" and not c.status.home_seen and c.status.home_park_error_m > 0.2
    assert "NOT seen" in c.control.status_line()


def test_go_home_with_no_known_way_ends_blocked(mapper):
    c, m, _ = mapper
    m.home_blocked = True
    c.control.go_home()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, timeout=10, what="the run ends")
    assert c.status.end_reason == pb.END_BLOCKED and "no known way home" in c.status.end_text and c.status.home_phase == ""


def test_go_home_follows_the_explore_rules_and_stop_ends_it(mapper):
    c, m, _ = mapper
    c.control.go_home()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING and c.status.home_phase, what="going home")
    assert "going home" in c.control.status_line()
    assert not _answered(c, c.control.go_home()).reply_accepted               # one run at a time
    c.control.stop_exploring()
    c.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, what="stopped")
    assert c.status.end_reason == pb.END_STOPPED_BY_REQUEST and c.status.home_phase == ""
    c.person.take()
    c.wait(lambda: c.person.holds_control, what="the person holds control")
    st = _answered(c, c.control.go_home())
    assert not st.reply_accepted and st.reply_refusal == pb.REFUSAL_CONTROL_HELD


def test_go_home_availability_needs_a_map_and_no_run():
    ctl = mapcontrol.MapControl(lambda cmd: None, requester="t")
    ctl.apply_status(pb.MapStatus(map_id="m", explore_state=pb.EXPLORE_IDLE))
    free = pb.ControlState(holder_id="")
    ok = ctl.availability(online=True, control=free, holds_control=False)
    assert ok.go_home.ok
    assert "no map" in ctl.availability(online=True, control=free, holds_control=False, map_loaded=False).go_home.why
    assert not ctl.availability(online=True, control=free, holds_control=True).go_home.ok
    ctl.apply_status(pb.MapStatus(map_id="m", explore_state=pb.EXPLORE_EXPLORING))
    assert "stop it first" in ctl.availability(online=True, control=free, holds_control=False).go_home.why
    cmd = ctl.go_home(pb.ExploreLimits(time_limit_s=90, speed_cap_mps=0.2, has_box=True, box_max_x_m=3))
    assert cmd.kind == pb.MAP_COMMAND_GO_HOME and cmd.limits.time_limit_s == 90 and not cmd.limits.has_box


def test_a_status_without_a_box_says_no_box_and_one_with_a_box_says_it():
    """robo-control#172: has_box false is no box, in words, and describe_limits says it too."""
    m, _, _ = _model()
    assert m.box_text() == ""                                            # nothing heard yet
    m.apply_status(_status(limits=pb.ExploreLimits(time_limit_s=600)))
    assert m.box_text() == "no box (the whole map)"
    assert "no box (the whole map)" in mapcontrol.describe_limits(pb.ExploreLimits())
    assert "default area" not in mapcontrol.describe_limits(pb.ExploreLimits())
    lim = pb.ExploreLimits(time_limit_s=600, has_box=True, box_min_x_m=-1, box_max_x_m=2, box_min_y_m=0, box_max_y_m=3)
    m.apply_status(_status(limits=lim))
    assert m.box_text() == "explore box (the last run's): x -1..2, y 0..3 m"
    m.apply_status(_status(state=pb.EXPLORE_EXPLORING, limits=lim))
    assert m.box_text() == "explore box in force: x -1..2, y 0..3 m"
