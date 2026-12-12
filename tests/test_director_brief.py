"""The director's pure parts: compass words, the brief, the answer schema and validation, the picture and the history."""
import io
import json
import math

import numpy as np
import pytest
from PIL import Image

import robo_v1_pb2 as pb
from robo.director import brief, history, render
from robo.director.brief import Obj, Past


def offer(**kw):
    cands = kw.pop("candidates", None) or [
        pb.ExploreCandidate(id=1, x_m=1.0, y_m=0.0, size_m=0.6, path_m=1.2, reachable=True, own_choice=True),
        pb.ExploreCandidate(id=2, x_m=0.0, y_m=-2.0, size_m=1.5, path_m=3.1, reachable=True, tries=3, stops=3),
        pb.ExploreCandidate(id=3, x_m=-2.0, y_m=0.0, size_m=0.4, path_m=0.0, reachable=False),
        pb.ExploreCandidate(id=4, x_m=0.0, y_m=3.0, size_m=0.8, path_m=4.0, reachable=True)]
    return pb.ExploreCandidates(map_id="m1", decision_id=kw.pop("decision_id", 3), wait_s=8.0,
                                pose=pb.Pose2D(x_m=0.0, y_m=0.0, yaw_rad=0.0), explore_time_s=95.0, path_m=6.4,
                                limits=pb.ExploreLimits(time_limit_s=600.0, director=pb.DIRECTOR_EXTERNAL),
                                candidates=cands, **kw)


# -- the contract -------------------------------------------------------------------------------------------
def test_the_contract_keys_types_delivery_and_numbers(monkeypatch):
    from robo import bus
    monkeypatch.setenv("ROBO_NS", "t42")
    assert bus.map_candidates_key("rover") == "t42/robot/rover/map/candidates" == bus.robot_key("rover", "map/candidates")
    assert bus.map_choice_key("rover") == "t42/robot/rover/map/choice"
    assert bus.message_type(bus.map_candidates_key("rover")) is pb.ExploreCandidates
    assert bus.message_type(bus.map_choice_key("rover")) is pb.ExploreChoice
    # the mapper's offer never blocks it; the director's choice is never dropped
    assert "map/candidates" in bus.DROP_ON_CONGESTION and "map/choice" not in bus.DROP_ON_CONGESTION
    nums = lambda m: {f.name: f.number for f in m.DESCRIPTOR.fields}          # noqa: E731
    assert nums(pb.ExploreCandidate) == dict(id=1, x_m=2, y_m=3, size_m=4, path_m=5, reachable=6, tries=7, stops=8, own_choice=9,
                                           unknown_m2=10)
    assert nums(pb.ExploreCandidates) == dict(header=1, map_id=2, decision_id=3, wait_s=4, pose=5, explore_time_s=6, path_m=7,
                                              limits=8, candidates=9, for_information=10)
    assert nums(pb.ExploreChoice) == dict(header=1, director=2, decision_id=3, candidate_id=4, end=5, reason=6, took_s=7, map_id=8)
    assert nums(pb.ExploreLimits)["director"] == 8 and nums(pb.MapStatus)["last_choice_source"] == 23
    assert (pb.DIRECTOR_UNSPECIFIED, pb.DIRECTOR_ONBOARD, pb.DIRECTOR_EXTERNAL) == (0, 1, 2)
    assert [pb.CHOICE_SOURCE_UNSPECIFIED, pb.CHOICE_ONBOARD, pb.CHOICE_DIRECTOR, pb.CHOICE_ONBOARD_LATE,
            pb.CHOICE_ONBOARD_INVALID, pb.CHOICE_ONBOARD_NONE_HEARD] == [0, 1, 2, 3, 4, 5]
    c = offer()
    assert pb.ExploreCandidates.FromString(c.SerializeToString()) == c


# -- the frame ----------------------------------------------------------------------------------------------
def test_compass_follows_the_lab_frame_x_south_y_east():
    assert brief.compass(1, 0) == "S" and brief.compass(-1, 0) == "N"
    assert brief.compass(0, 1) == "E" and brief.compass(0, -1) == "W"
    assert brief.compass(-1, 1) == "NE" and brief.compass(1, -1) == "SW"
    assert brief.heading_compass(0.0) == "S", "the rover begins facing south, along +x"
    assert brief.heading_compass(math.pi / 2) == "E" and brief.heading_compass(-math.pi / 2) == "W"
    assert brief.heading_compass(math.pi) == "N"


def test_the_brief_says_the_frame_and_lists_each_choosable_candidate_on_one_line():
    text = brief.brief_text(offer(), [Obj("crate", 1.2, 0.2), Obj("bin", 9.0, 9.0)], [])
    assert "SOUTH" in text and "+x is SOUTH" in text and "+y is EAST" in text and "north-up" in text
    assert "95 s of 600 s (505 s left)" in text and "6.4 m driven" in text and "facing S" in text
    lines = {ln.split(":")[0]: ln for ln in text.splitlines() if ln.startswith("#")}
    assert set(lines) == {"#1", "#2", "#4"}, "the unreachable one is not offered"
    assert "S 1.0 m" in lines["#1"] and "way 1.2 m" in lines["#1"] and "tried 0, stopped 0" in lines["#1"]
    assert "near: crate 0.3 m" in lines["#1"] and "bin" not in lines["#1"], "objects near the candidate only"
    assert "W 2.0 m" in lines["#2"] and "tried 3, stopped 3" in lines["#2"]
    assert "E 3.0 m" in lines["#4"]
    assert "Cannot be chosen, no way was found to: #3." in text
    assert "own rule" not in text, "the robot's own choice is not hinted unless the setting says so"
    assert "own rule" in brief.brief_text(offer(), [], [], brief.Settings(show_own=True))
    assert "north-up" not in brief.brief_text(offer(), [], [], brief.Settings(picture=False))


def test_a_candidate_with_a_view_gain_says_how_much_unseen_floor_a_look_would_show():
    cands = [pb.ExploreCandidate(id=1, x_m=1.0, y_m=0.0, size_m=0.6, path_m=1.2, reachable=True, unknown_m2=0.8),
             pb.ExploreCandidate(id=2, x_m=0.0, y_m=-2.0, size_m=1.5, path_m=3.1, reachable=True)]
    text = brief.brief_text(offer(candidates=cands), [], [])
    lines = {ln.split(":")[0]: ln for ln in text.splitlines() if ln.startswith("#")}
    assert "would show about 0.8 m2 of unseen floor" in lines["#1"]
    assert "would show" not in lines["#2"]
    assert "would show = the unseen floor" in text
    assert "would show" not in brief.brief_text(offer(), [], []), "no estimate anywhere: the brief is as it was"


def test_the_brief_tells_the_last_decisions_and_how_the_legs_went():
    past = [Past(1, 120.0, 2, "director", "wide", "#2 stopped the rover short (tried 0 -> 1, stopped 0 -> 1)"),
            Past(2, 40.0, 1, "on-board because late", "", "#1 driven, no stop, but still a frontier (tried 0 -> 1)")]
    text = brief.brief_text(offer(), [], past)
    assert "120 s ago chose #2 (director): #2 stopped the rover short" in text
    assert "40 s ago chose #1 (on-board because late)" in text
    assert "last decisions" not in brief.brief_text(offer(), [], [])


def test_end_is_only_offered_when_allowed():
    assert "end" not in json.dumps(brief.answer_schema([1, 2], False)["properties"])
    assert brief.answer_schema([2, 1], True)["properties"]["end"] == {"type": "boolean"}
    assert brief.answer_schema([2, 1], False)["properties"]["candidate"]["enum"] == [1, 2]
    assert "set end to true" in brief.brief_text(offer(), [], [], brief.Settings(allow_end=True))
    assert "set end to true" not in brief.brief_text(offer(), [], [])


def test_at_most_the_nearest_by_way_beyond_the_cap_and_in_id_order():
    many = [pb.ExploreCandidate(id=i, x_m=float(i), y_m=0.0, path_m=float(100 - i), reachable=True) for i in range(1, 31)]
    ids = [c.id for c in brief.offered(offer(candidates=many))]
    assert len(ids) == brief.MAX_CANDIDATES and ids == sorted(ids) and 30 in ids and 1 not in ids


# -- the answer ---------------------------------------------------------------------------------------------
@pytest.mark.parametrize("content,ok", [
    ('{"candidate": 2, "reason": "wide"}', True),
    ('{"candidate": 4, "end": false, "reason": "x"}', True),
    ('{"candidate": 3, "reason": "unreachable"}', False),     # not offered
    ('{"candidate": 9, "reason": "?"}', False),
    ('{"candidate": "2", "reason": "string id"}', False),
    ('{"candidate": 2.0, "reason": "float id"}', False),
    ('{"candidate": true, "reason": "bool id"}', False),
    ('{"reason": "no candidate"}', False),
    ('not json', False), ('[1, 2]', False), ('', False),
    ('{"candidate": 2, "end": "no", "reason": "x"}', False),
    ('{"candidate": 2, "reason": 7}', False)])
def test_an_answer_is_valid_only_when_it_names_an_offered_id(content, ok):
    assert brief.parse_answer(content, {1, 2, 4}).ok is ok


def test_the_reason_is_one_line_of_at_most_200_characters_and_end_needs_the_setting():
    v = brief.parse_answer(json.dumps({"candidate": 1, "reason": "a\nb  " + "x" * 400}), {1})
    assert v.ok and "\n" not in v.reason and len(v.reason) <= brief.REASON_MAX
    assert brief.parse_answer('{"candidate": 1, "end": true, "reason": "done"}', {1}).end is False, "end is ignored when not allowed"
    e = brief.parse_answer('{"candidate": 1, "end": true, "reason": "done"}', {1}, allow_end=True)
    assert e.ok and e.end and e.candidate == 0 and e.reason == "done"


# -- the picture --------------------------------------------------------------------------------------------
def room() -> tuple[np.ndarray, int, int]:
    """A 4 x 6 m room of free cells with a wall of occupied cells round it (cell 0.05 m), cell (0, 0) at its corner:
    array[row = cell y, col = cell x]; x is 0..4 m (south), y is 0..6 m (east)."""
    a = np.full((120, 80), -20, dtype=np.int8)
    a[0, :] = a[-1, :] = 40
    a[:, 0] = a[:, -1] = 40
    a[:, 40:] = 0                                  # the south part of the room (x > 2 m) is not seen yet
    return a, 0, 0


def test_the_picture_is_a_png_with_north_up_and_east_right():
    cands = [pb.ExploreCandidate(id=1, x_m=1.0, y_m=1.0, reachable=True), pb.ExploreCandidate(id=2, x_m=1.0, y_m=5.0, reachable=True),
             pb.ExploreCandidate(id=3, x_m=4.0, y_m=3.0, reachable=False)]
    png = render.render_png(room(), 0.05, pb.Pose2D(x_m=1.0, y_m=3.0, yaw_rad=0.0), cands, [(1.0, 3.0)], [Obj("crate", 2.0, 3.0)])
    img = Image.open(io.BytesIO(png))
    assert img.format == "PNG" and max(img.size) <= render.MAX_PX and len(png) < 60_000
    px = np.asarray(img.convert("RGB")).astype(int)

    def count(color, box):
        r0, r1, c0, c1 = box
        return int((np.abs(px[r0:r1, c0:c1] - np.array(color)).sum(axis=2) < 12).sum())
    h, w = px.shape[:2]
    # The known floor (free, light) is in the north part of the picture (x 0..2 m, the top), the unseen south (x > 2 m)
    # at the bottom is the unknown colour: up is north.
    assert count(render.FREE, (0, h // 2, 0, w)) > 5 * count(render.FREE, (3 * h // 4, h, 0, w))
    assert count(render.UNKNOWN, (3 * h // 4, h, 0, w)) > count(render.UNKNOWN, (0, h // 4, 0, w))
    # Candidate 1 (y = 1 m) is left of candidate 2 (y = 5 m): east is right. Find the orange discs' columns.
    orange = np.argwhere(np.abs(px - np.array(render.CAND)).sum(axis=2) < 12)
    assert len(orange) > 200
    cols = sorted(set(orange[:, 1]))
    left, right = [c for c in cols if c < w / 2], [c for c in cols if c >= w / 2]
    assert left and right and max(left) < min(right)


def test_the_picture_without_a_map_still_shows_the_rover_and_the_candidates():
    png = render.render_png(None, 0.05, pb.Pose2D(), [pb.ExploreCandidate(id=7, x_m=1.5, y_m=-1.0, reachable=False)])
    assert Image.open(io.BytesIO(png)).size[0] > 50


# -- the history --------------------------------------------------------------------------------------------
def test_history_settles_each_legs_outcome_from_the_next_offer():
    h = history.History()
    first = offer(decision_id=1)
    assert h.offer(first, now=100.0) is False
    h.record_sent(1, 2, False, "wide", 1.2)
    h.status(pb.MapStatus(last_choice_decision_id=1, last_choice_candidate_id=2, last_choice_source=pb.CHOICE_DIRECTOR))
    second = offer(decision_id=2)
    second.candidates[1].tries, second.candidates[1].stops = 4, 4              # #2 went from 3/3 to 4/4: a stop
    h.offer(second, now=130.0)
    assert "#2 stopped the rover short (tried 3 -> 4, stopped 3 -> 4)" in h.decisions[0].outcome
    # the mapper took its own #1 instead of the director's (late): the leg that mattered is #1's
    h.record_sent(2, 4, False, "far", 2.0)
    h.status(pb.MapStatus(last_choice_decision_id=2, last_choice_candidate_id=1, last_choice_source=pb.CHOICE_ONBOARD_LATE))
    third = offer(decision_id=3)
    third.candidates[0].tries = 1
    h.offer(third, now=160.0)
    assert h.decisions[1].outcome == "#1 driven, no stop, but still a frontier (tried 0 -> 1)"
    h.record_sent(3, 1, False, "again", 1.0)
    fourth = offer(decision_id=4, candidates=[third.candidates[1]])           # #1 is gone: reached
    h.offer(fourth, now=190.0)
    assert "no longer a frontier" in h.decisions[2].outcome
    past = h.past(now=200.0, n=5)
    assert [p.decision_id for p in past] == [1, 2, 3] and past[1].by == "on-board because late" and past[1].chosen == 1
    assert past[0].by == "director" and past[0].reason == "wide" and past[0].ago_s == pytest.approx(100.0)


def test_a_new_run_starts_the_history_afresh():
    h = history.History()
    h.offer(offer(decision_id=1), now=1.0)
    h.offer(offer(decision_id=2), now=2.0)
    assert h.offer(offer(decision_id=1), now=3.0) is True and len(h.decisions) == 1, "the decision id went back"
    other = offer(decision_id=2)
    other.map_id = "m2"
    assert h.offer(other, now=4.0) is True and len(h.decisions) == 1, "another map"


def test_the_brief_names_the_runs_box_only_when_there_is_one():
    """robo-control#172: with a box, one sentence says the robot left out candidates outside it; with none, no word of a box."""
    plain = brief.brief_text(offer(), [], [])
    assert "box" not in plain.replace("a chair, a box", "")
    msg = offer()
    msg.limits.has_box = True
    msg.limits.box_min_x_m, msg.limits.box_min_y_m, msg.limits.box_max_x_m, msg.limits.box_max_y_m = -1, -2, 3, 4
    text = brief.brief_text(msg, [], [])
    sentence = [ln for ln in text.splitlines() if ln.startswith("The run has a box")]
    assert sentence == ["The run has a box, x -1..3, y -2..4 m: candidates outside that box were left out by the robot."]
    assert len(text) - len(plain) == len(sentence[0]) + 1
