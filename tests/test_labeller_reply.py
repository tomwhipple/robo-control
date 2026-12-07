"""Reply handling (robo/labeller/reply.py): what the model said, made safe to use."""
import json

import pytest

from robo.labeller import reply
from robo.testing import labeller_bench as bench


def doc(*objs):
    return json.dumps({"objects": [{"label": l, "box": b} for l, b in objs]})


def test_a_good_reply_is_kept_whole():
    p = reply.parse_reply(doc(("desk", [0, 156, 592, 734]), ("bin", [668, 204, 1000, 872])))
    assert p.well_formed and not p.refused
    assert [(d.label, d.box) for d in p.detections] == [("desk", (0, 156, 592, 734)), ("bin", (668, 204, 1000, 872))]


def test_exact_duplicate_boxes_are_dropped_whatever_their_labels():
    p = reply.parse_reply(doc(("tag", [10, 10, 60, 60]), ("tag", [10, 10, 60, 60]), ("marker", [10, 10, 60, 60]),
                              ("tag", [10, 10, 60, 61])))
    assert [d.box for d in p.detections] == [(10, 10, 60, 60), (10, 10, 60, 61)]
    assert p.refused == {"duplicate box": 2}


def test_boxes_over_most_of_the_frame_and_the_floor_and_the_wall_are_refused():
    p = reply.parse_reply(doc(("room", [0, 0, 1000, 1000]), ("couch", [0, 0, 900, 900]), ("floor", [0, 600, 500, 800]),
                              ("wall", [0, 0, 100, 300]), ("blue carpet", [100, 700, 400, 900]),
                              ("ceiling", [0, 0, 300, 50]), ("wooden floor", [0, 600, 300, 700]),
                              ("floor lamp", [500, 100, 560, 700]), ("wall outlet", [500, 400, 520, 430]),
                              ("desk", [0, 156, 592, 734])))
    assert [d.label for d in p.detections] == ["floor lamp", "wall outlet", "desk"]
    assert p.refused == {"covers the frame": 2, "floor or wall": 5}


def test_bad_boxes_and_labels_are_refused_not_fatal():
    p = reply.parse_reply(json.dumps({"objects": [
        {"label": "a", "box": [1, 2, 3]}, {"label": "b", "box": [10, 10, 5, 50]}, {"label": "", "box": [1, 1, 50, 50]},
        {"label": "c", "box": [0, 0, 5000, 5000]}, {"label": "d", "box": ["x", 1, 2, 3]}, 7,
        {"label": "e", "box": [-10, 5, 100, 1010]}, {"label": "ok", "box": [100, 100, 200, 300]}]}))
    assert [d.label for d in p.detections] == ["e", "ok"]
    assert p.detections[0].box == (0, 5, 100, 1000), "a box a little over the edge is clamped"
    assert sum(p.refused.values()) == 6


def test_at_most_a_couple_of_dozen_objects():
    p = reply.parse_reply(doc(*[(f"thing {i}", [i * 10, 100, i * 10 + 8, 200]) for i in range(60)]))
    assert len(p.detections) == reply.MAX_OBJECTS == 24
    assert p.refused == {"over the limit": 36}
    assert len(reply.parse_reply(doc(*[(f"t{i}", [i * 10, 100, i * 10 + 8, 200]) for i in range(60)]), 5).detections) == 5


def test_a_cut_off_reply_gives_its_complete_objects():
    text = doc(("desk", [0, 156, 592, 734]), ("bin", [668, 204, 1000, 872]))
    p = reply.parse_reply(text[:text.index("668") + 4])       # cut inside the second box
    assert not p.well_formed
    assert [d.label for d in p.detections] == ["desk"]
    assert reply.parse_reply("not json at all").detections == [] and not reply.parse_reply("{}").detections


def test_the_prompt_is_the_benchmarks():
    t = reply.prompt_text(648, 486)
    assert t.startswith("This is a camera frame from a small rover") and "The image is 648 pixels wide and 486 pixels high." in t
    assert "from 0 to 1000" in t and t.endswith("and nothing else.")
    assert reply.SCHEMA["required"] == ["objects"] and reply.NUM_PREDICT == 1500


@bench.needs_bench
def test_the_recorded_replies_of_the_chosen_model_come_through_whole():
    n = 0
    for f in bench.frames():
        r = bench.raw(bench.GOOD_MODEL, f)
        p = reply.parse_reply(r["content"])
        assert p.well_formed and r["done_reason"] == "stop"
        assert len(p.detections) >= 1
        n += len(p.detections)
    assert n >= 60


@bench.needs_bench
def test_a_looping_reply_of_another_model_is_cut_down_to_its_distinct_objects():
    f = bench.BENCH / "frames" / "floor-04-pivots_020.60s_f309.jpg"
    r = bench.raw(bench.LOOPING_MODEL, f)
    assert r["done_reason"] == "length" and r["out_tokens"] == 1500
    assert r["content"].count("black computer tower") > 20, "the recording does loop"
    p = reply.parse_reply(r["content"])
    assert not p.well_formed
    boxes = [d.box for d in p.detections]
    assert len(boxes) == len(set(boxes)) and 5 <= len(boxes) <= reply.MAX_OBJECTS
    assert sum(1 for d in p.detections if d.label == "black computer tower") == 1
    assert p.refused["duplicate box"] > 20
