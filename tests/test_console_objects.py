"""The Map tab's Objects choice (established / all / none): which objects get a marker and a name, the count line, the label budget
by zoom, markers for guessed footprints, and a recorded real map (the archive's snapshot of a 17 m2 room with 175 objects).
Screenshots go to build/console-shots/objects-*.png. Offscreen."""
from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo.console.tabs.map import FAINT_NAMES_SCALE, MapTab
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


def drawn(tab: MapTab) -> tuple[list[int], list[int]]:
    """The ids drawn in full and those that are faint dots."""
    objs, c = tab.model.objects.values(), tab.canvas
    return [o.id for o in objs if c.object_drawn(o)], [o.id for o in objs if c.object_faint(o)]


def test_established_objects_get_names_and_the_rest_are_faint_dots(qtbot, run):
    tab = make_tab(qtbot, (1220, 760), run)
    give(tab, [obj(1, "chair", 1.0, 0.5, 3), obj(2, "sure", -1.0, 0.5, 1, conf=0.95), obj(3, "once", 0.0, -0.8, 1, conf=0.4)])
    c = tab.canvas
    c.auto_fit, c.scale, c.centre = False, 100.0, (0.0, 0.0)
    assert c.objects_mode == "established"
    assert drawn(tab) == ([1, 2], [3]) and c.object_counts() == (2, 3)
    assert set(c.object_labels()) == {1, 2}                      # the one seen once gets no name
    assert all("%" not in t for _, t in c.object_labels().values())   # the confidence is in the tooltip, not the label
    assert "2 shown of 3 objects, the rest faint" in tab.info_text.text()
    tab.objects_combo.setCurrentIndex(1)                         # all: a marker and a name for each
    assert drawn(tab) == ([1, 2, 3], []) and set(c.object_labels()) == {1, 2, 3}
    assert "3 objects" in tab.info_text.text() and "shown of" not in tab.info_text.text()
    tab.objects_combo.setCurrentIndex(2)
    assert drawn(tab) == ([], []) and not c.object_labels()
    assert "0 shown of 3 objects" in tab.info_text.text() and "faint" not in tab.info_text.text()
    tab.objects_combo.setCurrentIndex(0)
    give(tab, [obj(1, "edge", 0.0, 0.0, 1, conf=0.5), obj(2, "weak", 1.0, 0.0, 5, conf=0.4)])
    assert drawn(tab) == ([1], [2])                              # the labeller's word (the confidence) decides, not the pictures


def test_a_faint_object_is_a_small_dot_that_the_mouse_and_the_zoom_name(qtbot, run):
    tab = make_tab(qtbot, (1220, 760), run)
    c = tab.canvas
    c.auto_fit, c.scale, c.centre = False, 100.0, (0.0, 0.0)
    give(tab, [obj(1, "chair", -1.0, 0.5, 3), obj(3, "once", 0.0, -0.8, 1, conf=0.4)])

    def ink() -> int:
        """Pixels near the faint object that differ from the picture with no objects."""
        at = c.to_screen(0.0, -0.8)
        with_, c.objects_mode = c.grab().toImage(), "none"
        without, c.objects_mode = c.grab().toImage(), "established"
        return sum(with_.pixel(x, y) != without.pixel(x, y) for x in range(int(at.x()) - 40, int(at.x()) + 40)
                   for y in range(int(at.y()) - 40, int(at.y()) + 40))
    assert 4 <= ink() <= 40                                       # there, and small
    c.hover_at(c.to_screen(0.0, -0.8))
    assert c.hovered == 3 and 3 in c.object_labels() and drawn(tab) == ([1, 3], [])      # under the mouse: in full, with its name
    c.hover_at(None)
    assert 3 not in c.object_labels()
    c.scale = FAINT_NAMES_SCALE
    c.centre = (-0.5, 0.0)
    assert set(c.object_labels()) == {1, 3} and drawn(tab) == ([1], [3])        # zoomed in: named, still a faint dot


def test_the_established_names_come_before_the_faint_ones(qtbot, run):
    tab = make_tab(qtbot, (1220, 760), run)
    c = tab.canvas
    c.auto_fit, c.scale, c.centre = False, FAINT_NAMES_SCALE, (0.0, 0.0)
    give(tab, [obj(1, "weak", 0.0, 0.0, 9, conf=0.4), obj(2, "sure", 0.02, 0.0, 3)])      # names that cannot both be written
    assert set(c.object_labels()) == {2}


def test_a_faint_object_can_be_combined_and_separated(qtbot, run):
    tab = make_tab(qtbot, (1220, 760), run)
    c = tab.canvas
    c.auto_fit, c.scale, c.centre = False, 100.0, (0.0, 0.0)
    give(tab, [obj(1, "chair", -0.5, 0.0, 3), obj(3, "once", 0.5, 0.0, 2, conf=0.4)])
    sent = []
    tab.edit_requested.connect(sent.append)
    c.select_in_band(c.to_screen(-1.0, 0.5), c.to_screen(1.0, -0.5))
    assert c.selection == {1, 3} and tab.combine_action.isEnabled()
    c.click_at(c.to_screen(0.5, 0.0))
    assert c.selection == {3} and drawn(tab) == ([1, 3], []) and tab.separate_action.isEnabled()      # selected: in full
    c.click_at(c.to_screen(-0.5, 0.0), toggle=True)
    tab.combine_action.trigger()
    assert list(sent[0].object_ids) == [1, 3]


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
