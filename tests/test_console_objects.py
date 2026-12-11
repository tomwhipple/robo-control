"""The Map tab's Objects choice (established / all / none): which objects get a marker and a name, the count line, the label budget
by zoom, markers for guessed footprints, and a recorded real map (the archive's snapshot of a 17 m2 room with 175 objects).
Screenshots go to build/console-shots/objects-*.png. Offscreen."""
from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo.console.tabs.map import ESTABLISHED_CONFIDENCE, MapTab
from robo.testing.slam_fake import MAP_ID
from tests.test_console_frontiers import SHOTS, T0, DOCS_IMG, make_tab, run  # noqa: F401  (run is a fixture)

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(240)
ARCHIVE = Path.home() / "rover-data/map-archive/rover/map-20261210-222933"


def obj(i, label, x, y, kfs, conf=0.5, size=(0.3, 0.3)):
    return pb.MapObject(id=i, label=label, confidence=conf, x_m=x, y_m=y, size_x_m=size[0], size_y_m=size[1], height_m=0.3,
                        keyframe_ids=list(range(kfs)), first_seen_ns=T0, last_seen_ns=T0)


def give(tab: MapTab, objs) -> None:
    tab.show_objects(pb.MapObjects(map_id=MAP_ID, revision=10**6, objects=objs, stamp_clock=pb.TIME_BASE_UTC))


def test_established_objects_get_names_and_the_rest_are_faint_dots(qtbot, run):
    tab = make_tab(qtbot, (1220, 760), run)
    give(tab, [obj(1, "chair", 1.0, 0.5, 3), obj(2, "sure", -1.0, 0.5, 1, conf=0.95), obj(3, "once", 0.0, -0.8, 1, conf=0.4)])
    c = tab.canvas
    assert c.objects_mode == "established"
    assert [o.id for o in tab.model.objects.values() if c.established(o)] == [1, 2]
    assert c.object_counts() == (2, 3)
    assert set(c.object_labels()) == {1, 2}                      # the one seen once gets no name
    assert all("%" not in t for _, t in c.object_labels().values())   # the confidence is in the tooltip, not the label
    assert "2 shown of 3 objects" in tab.info_text.text()
    tab.objects_combo.setCurrentIndex(1)
    assert c.object_counts() == (3, 3) and set(c.object_labels()) == {1, 2}   # all: a marker each, still no name for the unsure
    assert "3 objects" in tab.info_text.text() and "shown of" not in tab.info_text.text()
    tab.objects_combo.setCurrentIndex(2)
    assert c.object_counts()[0] == 0 and not c.object_labels()
    assert ESTABLISHED_CONFIDENCE == 0.5               # the labeller's convention: >= 0.5 established, at most 0.4 tentative
    give(tab, [obj(1, "edge", 0.0, 0.0, 1, conf=0.5), obj(2, "weak", 1.0, 0.0, 5, conf=0.4)])
    assert [o.id for o in tab.model.objects.values() if c.established(o)] == [1]   # sightings do not matter, confidence does


def test_the_choice_is_remembered_and_applied_at_start(qtbot, run):
    tab = make_tab(qtbot, (1220, 760), run)
    seen = []
    tab.objects_mode_changed.connect(seen.append)
    tab.objects_combo.setCurrentIndex(1)
    assert seen == ["all"]
    again = make_tab(qtbot, (1220, 760), run, objects_mode="none")
    assert again.canvas.objects_mode == "none" and again.objects_combo.currentData() == "none"


def test_the_names_grow_with_the_zoom_and_do_not_overlap(qtbot, run):
    tab = make_tab(qtbot, (1220, 760), run)
    give(tab, [obj(i, f"thing {i}", -2.0 + 0.2 * (i % 20), -1.5 + 0.35 * (i // 20), 3) for i in range(100)])
    c = tab.canvas
    c.scale = 20.0
    few = len(c.object_labels())
    c.scale = 160.0
    c.centre = (0.0, 0.0)
    many = len(c.object_labels())
    assert few <= c.label_budget() and few < many <= 30
    boxes = [(p.x(), p.y(), t) for p, t in c.object_labels().values()]
    assert len(set(boxes)) == len(boxes)


def test_a_guessed_square_footprint_is_a_marker_and_a_measured_one_is_a_box(qtbot, run):
    tab = make_tab(qtbot, (1220, 760), run)
    give(tab, [obj(1, "cup", 0, 0, 3, size=(0.2, 0.2)), obj(2, "table", 1, 0, 3, size=(0.9, 0.5))])
    c = tab.canvas
    assert not c.footprint_measured(tab.model.objects[1]) and c.footprint_measured(tab.model.objects[2])


@pytest.mark.skipif(not (ARCHIVE / "snap-0011.json").exists(), reason="the archived map is not on this machine")
def test_a_recorded_real_map_is_legible_at_the_standard_size(qtbot, run):
    snap = json.loads((ARCHIVE / "snap-0011.json").read_text())
    objs = [pb.MapObject(id=o["id"], label=o["label"], confidence=o["confidence"], x_m=o["x_m"], y_m=o["y_m"],
                         size_x_m=o["size_x_m"], size_y_m=o["size_y_m"], yaw_rad=o["yaw_rad"], height_m=o["height_m"],
                         keyframe_ids=o["keyframe_ids"]) for o in snap["objects"]]
    assert len(objs) > 100
    tab = make_tab(qtbot, (1220, 760), run)
    give(tab, objs)
    c = tab.canvas
    xs, ys = [o.x_m for o in objs], [o.y_m for o in objs]
    c.centre = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
    c.scale = min(c.width() * 0.8 / (max(xs) - min(xs)), c.height() * 0.8 / (max(ys) - min(ys)))
    shown, total = c.object_counts()
    assert shown <= total == len(objs)
    assert shown == sum(o.confidence >= 0.5 for o in objs)
    labels = c.object_labels()
    assert 0 < len(labels) <= c.label_budget()
    SHOTS.mkdir(parents=True, exist_ok=True)
    tab.grab().save(str(DOCS_IMG / "objects-recorded-1220x760.png"))
    tab.objects_combo.setCurrentIndex(1)
    tab.grab().save(str(SHOTS / "objects-recorded-all-1220x760.png"))
    print(f"real map: {shown} drawn of {total}, {len(labels)} names")
