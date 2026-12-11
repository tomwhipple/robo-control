"""The Map tab's Frontiers layer (robo-control#124): the markers and their numbers over the fake mapper's map and over a recorded
real session, the legend, the checkbox, the hover and click words, the screenshots (build/console-shots/frontiers-*.png). Offscreen."""
from __future__ import annotations

import os
from pathlib import Path

import numpy as np
import pytest
from PyQt6.QtCore import QEvent, QPoint, QPointF
from PyQt6.QtGui import QHelpEvent, QImage
from PyQt6.QtWidgets import QToolTip

import robo_v1_pb2 as pb
from robo.console.tabs import map as maptab
from robo.console.tabs.map import FRONTIER_COLOUR, MapTab
from robo.logger import reader
from robo.testing.slam_fake import MAP_ID, FakeSlam
from tests.test_console_map import feed
from tests.test_schematic import description

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(240)
T0 = 1_700_000_000_000_000_000
SHOTS = Path(os.environ.get("ROBO_SHOTS", "build/console-shots"))
class _DocImages:
    """ROBO_DOC_SHOTS=<dir> (docs/img) also gets the pictures docs/console.md shows; unset, nothing is written there."""
    def __truediv__(self, name: str) -> Path:
        d = os.environ.get("ROBO_DOC_SHOTS")
        return Path(d) / name if d else SHOTS / ("doc-" + name)


DOCS_IMG = _DocImages()
SIZES = {"1220x760": (1220, 760), "2560x1440": (2560, 1440)}


def cand(i, x, y, size=1.0, path=2.5, reach=True, tries=0, stops=0, own=False, unk=1.5):
    return pb.ExploreCandidate(id=i, x_m=x, y_m=y, size_m=size, path_m=path if reach else 0, reachable=reach, tries=tries,
                               stops=stops, own_choice=own, unknown_m2=unk)


def offer(decision, cands, t=None):
    return pb.ExploreCandidates(map_id=MAP_ID, decision_id=decision, wait_s=8.0, explore_time_s=decision * 20.0 if t is None else t,
                                pose=pb.Pose2D(x_m=1.2, y_m=0.0), candidates=cands)


def two_decisions(tab: MapTab) -> None:
    """Decision 1 offers #2 #4 #7 #9; decision 2 offers #4 #7 #12 #18 #30, takes #30 where the robot's own pick is #12."""
    tab.show_status(pb.MapStatus(map_id=MAP_ID, explore_state=pb.EXPLORE_EXPLORING, director=pb.DIRECTOR_EXTERNAL))
    tab.show_candidates(offer(1, [cand(2, 1.2, -0.95, 0.8), cand(4, 0.0, 1.8, 1.0, stops=1, tries=1), cand(7, 1.95, 1.2, 0.5),
                                  cand(9, -0.9, -0.6, 0.6, own=True)]))
    tab.show_candidates(offer(2, [cand(4, 0.0, 1.8, 1.0, stops=1, tries=2), cand(7, 1.95, 1.2, 0.5, tries=1),
                                  cand(12, -0.9, 0.4, 0.9, own=True, unk=2.4), cand(18, 2.85, -0.9, 0.4, reach=False, unk=0),
                                  cand(30, 2.7, 0.2, 2.2, path=3.1, unk=3.3)]))
    tab.show_choice(pb.ExploreChoice(director="qwen4@mac", decision_id=2, candidate_id=30, map_id=MAP_ID,
                                     reason="Frontier #30 is untried, has a long 2.2 m edge, the most promising candidate"))
    tab.show_status(pb.MapStatus(map_id=MAP_ID, explore_state=pb.EXPLORE_EXPLORING, director=pb.DIRECTOR_EXTERNAL,
                                 last_choice_decision_id=2, last_choice_candidate_id=30, last_choice_source=pb.CHOICE_DIRECTOR))


@pytest.fixture(scope="module")
def run():
    return FakeSlam(robot="rover").messages(40.0, T0)


def make_tab(qtbot, size, run, **kw) -> MapTab:
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08), **kw)
    qtbot.addWidget(t)
    t.resize(*size)
    t.show()
    feed(t, run)
    t.canvas.fit()
    return t


def pixels(img: QImage) -> np.ndarray:
    img = img.convertToFormat(QImage.Format.Format_RGBA8888)
    return np.frombuffer(img.constBits().asstring(img.sizeInBytes()), dtype=np.uint8).reshape(img.height(), img.width(), 4)


def ink(tab: MapTab, at, r: int = 14) -> int:
    """How much the frontier layer changes the picture in a box round a map point: the summed difference of the canvas drawn
    with it and without it (faint markers have no pure colour to count)."""
    on = pixels(tab.canvas.grab().toImage())[:, :, :3].astype(int)
    tab.canvas.frontiers_on = False
    try:
        off = pixels(tab.canvas.grab().toImage())[:, :, :3].astype(int)
    finally:
        tab.canvas.frontiers_on = True
    c = tab.canvas.to_screen(*at)
    x0, y0 = int(c.x()) - r, int(c.y()) - r
    return int(np.abs(on - off)[max(y0, 0):y0 + 2 * r, max(x0, 0):x0 + 2 * r].sum())


def frontier_pixels(tab: MapTab, at=None, r: int | None = None) -> int:
    """Pixels of the frontier colour (within a few levels) in the canvas, or in a box of radius r around a map point."""
    px = pixels(tab.canvas.grab().toImage())[:, :, :3].astype(int)
    hit = np.abs(px - np.array([34, 211, 238])).sum(axis=2) < 40
    if at is not None:
        c = tab.canvas.to_screen(*at)
        x0, y0 = int(c.x()) - r, int(c.y()) - r
        hit = hit[max(y0, 0):y0 + 2 * r, max(x0, 0):x0 + 2 * r]
    return int(hit.sum())


def test_every_frontier_offered_is_drawn_at_its_place_with_its_number_and_the_legend_says_what_the_looks_mean(qtbot, run):
    t = make_tab(qtbot, (1220, 760), run)
    two_decisions(t)
    labels = t.canvas.frontier_labels()
    assert {2, 4, 7, 9, 12, 18, 30} <= set(labels), "the ones offered now and those of decision 1"
    assert {labels[i][1] for i in (4, 7, 12, 18, 30)} == {"#4", "#7", "#12", "#18", "#30"}
    for i in (7, 12, 30):
        f = t.board.get(i)
        assert frontier_pixels(t, (f.cand.x_m, f.cand.y_m), 14) > 25, f"#{i} is drawn at its place"
    px = pixels(t.canvas.grab().toImage())[:, :, :3].astype(int)

    def near(i: int, rgb) -> int:                    # #4 has the red of a stopped leg, #18 the grey of no way
        c = t.canvas.to_screen(t.board.get(i).cand.x_m, t.board.get(i).cand.y_m)
        box = px[int(c.y()) - 12:int(c.y()) + 12, int(c.x()) - 12:int(c.x()) + 12]
        return int((np.abs(box - np.array(rgb)).sum(axis=2) < 40).sum())
    assert near(4, (239, 68, 68)) > 10 and near(18, (139, 147, 165)) > 10
    rows = [text for _, text in t.canvas.legend_rows()]
    for want in ("frontier #n (hollow: tried)", "frontier taken, line to it", "robot's own pick, not taken",
                 "a leg stopped short of it", "no way found to it", "offered earlier, not now"):
        assert want in rows
    assert t.board.chosen_id() == 30 and t.board.own_id() == 12


def test_the_numbers_do_not_overlap_each_other_or_the_object_names_at_the_small_size(qtbot, run):
    t = make_tab(qtbot, (1220, 760), run)
    two_decisions(t)
    c = t.canvas
    fm = maptab.QFontMetrics(c._label_font())
    boxes = {i: maptab.QRectF(at.x() - 2, at.y() - fm.ascent() - 1, fm.horizontalAdvance(s) + 4, fm.height() + 2)
             for i, (at, s) in c.frontier_labels().items()}
    objs = [maptab.QRectF(at.x() - 2, at.y() - fm.ascent() - 1, fm.horizontalAdvance(s) + 4, fm.height() + 2)
            for at, s in c.object_labels().values()]
    ids = sorted(boxes)
    for a in ids:
        assert not any(boxes[a].intersects(boxes[b]) for b in ids if b > a), f"#{a} overlaps a number"
        assert not any(boxes[a].intersects(o) for o in objs), f"#{a} overlaps an object's name"
        assert maptab.QRectF(0, 0, c.width(), c.height()).contains(boxes[a])
    assert {4, 7, 12, 18, 30} <= set(boxes)


def test_the_screenshots_at_the_two_sizes(qtbot, run):
    SHOTS.mkdir(parents=True, exist_ok=True)
    for name, size in SIZES.items():
        t = make_tab(qtbot, size, run)
        two_decisions(t)
        img = t.grab().toImage()
        path = SHOTS / f"frontiers-{name}.png"
        assert img.save(str(path)) and path.stat().st_size > 5000
        if name == "1220x760":                        # the picture docs/console.md shows
            img.save(str(DOCS_IMG / "frontiers-1220x760.png"))
        t.canvas.grab().toImage().save(str(SHOTS / f"frontiers-{name}-map.png"))
        assert frontier_pixels(t) > 300


def test_the_layer_box_hides_the_markers_and_is_remembered(qtbot, run):
    t = make_tab(qtbot, (1220, 760), run)
    two_decisions(t)
    seen: list[bool] = []
    t.frontiers_shown_changed.connect(seen.append)
    assert t.frontier_box.isChecked() and t.canvas.frontiers_on
    on = frontier_pixels(t)
    t.frontier_box.setChecked(False)
    assert seen == [False] and not t.canvas.frontiers_on and frontier_pixels(t) < on // 20
    assert not any("frontier" in text for _, text in t.canvas.legend_rows())
    assert t.canvas.frontier_at(t.canvas.to_screen(2.7, 0.2)) == 0
    t.frontier_box.setChecked(True)
    assert seen == [False, True] and frontier_pixels(t) == on
    off = make_tab(qtbot, (1220, 760), run, frontiers_shown=False)
    two_decisions(off)
    assert not off.frontier_box.isChecked() and frontier_pixels(off) < on // 20
    assert make_tab(qtbot, (1220, 760), run, frontiers_shown=True).frontier_box.isChecked()


def test_hover_and_click_give_the_numbers_and_for_the_chosen_one_the_reason(qtbot, run):
    t = make_tab(qtbot, (1220, 760), run)
    two_decisions(t)
    c = t.canvas
    at = c.to_screen(2.7, 0.2)
    tip = c.frontier_tip(at)
    assert "Frontier #30: offered at decision 2" in tip and "way 3.1 m, edge 2.2 m, unseen floor 3.3 m2" in tip
    assert "chosen for this leg by director qwen4@mac" in tip and "most promising candidate" in tip
    stopped = c.frontier_tip(c.to_screen(0.0, 1.8))
    assert "tried 2, stopped short 1" in stopped and "chosen" not in stopped
    assert "not reachable" in c.frontier_tip(c.to_screen(2.85, -0.9))
    assert "offered at decision 1, not since" in c.frontier_tip(c.to_screen(1.2, -0.95))
    assert c.frontier_tip(c.to_screen(-0.2, -0.2)) == ""
    c.hover_at(at)
    assert c.hovered_frontier == 30
    c.hover_at(QPointF(5, 5))
    assert c.hovered_frontier == 0
    ev = QHelpEvent(QEvent.Type.ToolTip, QPoint(int(at.x()), int(at.y())), c.mapToGlobal(QPoint(int(at.x()), int(at.y()))))
    assert c.event(ev)                              # the tooltip event is answered, with the words, not hidden
    QToolTip.hideText()                             # a tip left showing outlives the canvas and crashes the next event pass
    c.click_at(at)
    assert c.selected_frontier == 30 and "Frontier #30" in t.selected_text.text() and "most promising" in t.selected_text.text().replace("\n", " ")
    c.click_at(QPointF(5, 5))
    assert c.selected_frontier == 0


def test_a_newer_decision_replaces_the_markers_and_the_old_ones_are_faint_and_a_new_run_clears_them(qtbot, run):
    t = make_tab(qtbot, (1220, 760), run)
    two_decisions(t)
    assert t.canvas.frontier_labels().keys() >= {2, 9}, "from decision 1: kept, with their numbers"
    gone = (1.2, -0.95)                              # #2: only offered at decision 1
    faint = ink(t, gone)
    live_ink = ink(t, (2.7, 0.2))
    assert 0 < faint < live_ink, "an earlier one is fainter than one offered now"
    t.show_candidates(offer(3, [cand(31, 2.7, 0.9, 0.7), cand(12, -0.9, 0.4, 0.9, own=True)]))
    assert [f.id for f in t.board.current()] == [12, 31] and 30 in t.canvas.frontier_labels()
    assert 4 in {f.id for f in t.board.earlier()}
    assert t.board.chosen_id() == 0 and "frontier taken, line to it" not in [x for _, x in t.canvas.legend_rows()]
    before_end = ink(t, (-0.9, 0.4), 12)
    t.show_status(pb.MapStatus(map_id=MAP_ID, explore_state=pb.EXPLORE_ENDED))
    after_end = ink(t, (-0.9, 0.4), 12)
    assert t.board.run_over and 0 < after_end < before_end, "the run is over: drawn fainter, not gone"
    t.show_status(pb.MapStatus(map_id=MAP_ID, explore_state=pb.EXPLORE_EXPLORING))
    assert len(t.board) == 0 and not t.canvas.frontier_labels() and frontier_pixels(t) < 20
    two_decisions(t)
    t.show_candidates(offer(1, [cand(1, 1.0, 1.0)]))                         # ids restart: a new run
    assert [f.id for f in t.board.current()] == [1] and t.board.earlier() == []
    t.show_candidates(pb.ExploreCandidates(map_id="another", decision_id=2, wait_s=8.0, candidates=[cand(1, 1.0, 1.0)]))
    assert t.board.map_id == "another" and len(t.board) == 1


def test_the_ended_run_is_drawn_fainter_and_without_its_line(qtbot, run):
    t = make_tab(qtbot, (1220, 760), run)
    two_decisions(t)
    live = ink(t, (2.7, 0.2))
    t.show_status(pb.MapStatus(map_id=MAP_ID, explore_state=pb.EXPLORE_ENDED, director=pb.DIRECTOR_EXTERNAL,
                               last_choice_decision_id=2, last_choice_candidate_id=30))
    assert 0 < ink(t, (2.7, 0.2)) < live
    assert "frontier taken, line to it" not in [x for _, x in t.canvas.legend_rows()]


@pytest.mark.parametrize("orientation", ["down", "right", "up", "left"])
def test_the_markers_follow_the_views_orientation(qtbot, run, orientation):
    t = make_tab(qtbot, (1220, 760), run, orientation=orientation)
    two_decisions(t)
    for i in (12, 30):
        f = t.board.get(i)
        assert frontier_pixels(t, (f.cand.x_m, f.cand.y_m), 14) > 25
        assert t.canvas.frontier_at(t.canvas.to_screen(f.cand.x_m, f.cand.y_m)) == i


# -- the home marker ---------------------------------------------------------------------------------------------
def yellow_near(tab: MapTab, x: float, y: float, r: int = 4) -> int:
    px = pixels(tab.canvas.grab().toImage())[:, :, :3].astype(int)
    hit = np.abs(px - np.array([250, 204, 21])).sum(axis=2) < 24         # (the objects' amber is 60 away)
    c = tab.canvas.to_screen(x, y)
    x0, y0 = int(c.x()) - r, int(c.y()) - r
    return int(hit[max(y0, 0):y0 + 2 * r, max(x0, 0):x0 + 2 * r].sum())


def home_status(**kw) -> pb.MapStatus:
    kw.setdefault("explore_state", pb.EXPLORE_IDLE)
    return pb.MapStatus(map_id=MAP_ID, home_map=True, **kw)


def zoomed(t: MapTab) -> None:
    t.canvas.auto_fit = False
    t.canvas.scale, t.canvas.centre = 240.0, (0.0, 0.0)
    t.canvas.update()


def test_the_home_marker_is_drawn_only_where_the_mapper_says_the_map_has_one(qtbot, run):
    t = make_tab(qtbot, (1220, 760), run)
    zoomed(t)
    t.show_status(pb.MapStatus(map_id=MAP_ID, explore_state=pb.EXPLORE_IDLE))              # says nothing about home
    assert not t.canvas.home_shown() and yellow_near(t, 0.0, 0.0, 60) == 0
    assert "home marker is drawn only" in t.home_box.toolTip() and "home marker" not in [x for _, x in t.canvas.legend_rows()]
    t.show_status(home_status())
    assert t.canvas.home_shown() and yellow_near(t, 0.0, 0.0, 60) > 100
    assert "home marker (tape triangle)" in [x for _, x in t.canvas.legend_rows()]
    t.show_status(pb.MapStatus(map_id=MAP_ID, explore_state=pb.EXPLORE_IDLE))              # another map without one
    assert yellow_near(t, 0.0, 0.0, 60) == 0


@pytest.mark.parametrize("orientation", ["down", "right", "up", "left"])
def test_the_home_triangle_has_its_true_size_and_its_point_toward_plus_x_in_every_view(qtbot, run, orientation):
    t = make_tab(qtbot, (1220, 760), run, orientation=orientation)
    zoomed(t)
    t.show_status(home_status())
    side, r = 0.30, 0.30 / 3 ** 0.5
    assert yellow_near(t, r, 0.0, 4) > 3, "the point, toward +x"
    assert yellow_near(t, -r / 2, side / 2, 4) > 3 and yellow_near(t, -r / 2, -side / 2, 4) > 3, "the two other corners"
    assert yellow_near(t, -r, 0.0, 3) == 0 and yellow_near(t, 0.0, 0.0, 3) < 12, "an outline: nothing at the back or at the centre"
    assert yellow_near(t, 0.0, 0.0, 70) < yellow_near(t, 0.0, 0.0, 200) + 1
    far = t.canvas.to_screen(side / 2 * 1.6, 0.0)                    # 30 cm is 72 px at this scale: nothing beyond 1.6 x half a side
    assert yellow_near(t, side * 1.6, side * 1.6, 4) == 0 and far is not None


def test_the_home_layer_box_hides_it_and_is_remembered_and_the_marker_names_itself(qtbot, run):
    t = make_tab(qtbot, (1220, 760), run)
    zoomed(t)
    seen: list[bool] = []
    t.home_shown_changed.connect(seen.append)
    t.show_status(home_status(home_fixes=3, home_fix_age_s=12.0, home_fix_shift_m=0.21))
    assert t.home_box.isChecked() and t.home_box.text() == "Home"
    tip = t.canvas.home_tip(t.canvas.to_screen(0.0, 0.0))
    assert "origin: (0, 0), heading 0" in tip and "12 s ago, moved the pose 21 cm (3 applied" in tip
    assert t.canvas.home_tip(t.canvas.to_screen(1.0, 1.0)) == ""
    assert t.canvas.frontier_tip(t.canvas.to_screen(0.0, 0.0)) == ""
    t.show_status(home_status())
    assert "No home fix applied" in t.canvas.home_tip(t.canvas.to_screen(0.0, 0.0))
    t.home_box.setChecked(False)
    assert seen == [False] and yellow_near(t, 0.0, 0.0, 60) == 0 and t.canvas.home_tip(t.canvas.to_screen(0, 0)) == ""
    off = make_tab(qtbot, (1220, 760), run, home_shown=False)
    off.show_status(home_status())
    assert not off.home_box.isChecked() and not off.canvas.home_shown()
    assert make_tab(qtbot, (1220, 760), run).home_box.isChecked()


def test_home_with_frontiers_and_objects_in_the_screenshot_keeps_the_names_apart(qtbot, run):
    SHOTS.mkdir(parents=True, exist_ok=True)
    for name, size in SIZES.items():
        t = make_tab(qtbot, size, run)
        t.show_status(home_status(home_fixes=1, home_fix_age_s=40.0, home_fix_shift_m=0.12))
        two_decisions(t)
        t.show_status(home_status(explore_state=pb.EXPLORE_EXPLORING, director=pb.DIRECTOR_EXTERNAL, last_choice_decision_id=2,
                                  last_choice_candidate_id=30, last_choice_source=pb.CHOICE_DIRECTOR))
        fm = maptab.QFontMetrics(t.canvas._label_font())
        homes = t.canvas.home_rects()
        assert len(homes) == 2
        for at, text in list(t.canvas.object_labels().values()) + list(t.canvas.frontier_labels().values()):
            box = maptab.QRectF(at.x() - 2, at.y() - fm.ascent() - 1, fm.horizontalAdvance(text) + 4, fm.height() + 2)
            assert not any(box.intersects(h) for h in homes), f"{text} lies over the home marker at {name}"
        assert t.grab().toImage().save(str(SHOTS / f"frontiers-home-{name}.png"))


# -- a recorded real session ---------------------------------------------------------------------------------
SESSIONS = Path(os.environ.get("ROBO_LAB_SESSIONS", Path.home() / "lab-sessions" / "robo"))
WANT = {"pose", "map/tiles", "map/stations", "map/objects", "map/status", "map/candidates", "map/choice"}


TYPES = {"pose": pb.PoseEstimate, "map/tiles": pb.MapTiles, "map/stations": pb.MapStations, "map/objects": pb.MapObjects,
         "map/status": pb.MapStatus, "map/candidates": pb.ExploreCandidates, "map/choice": pb.ExploreChoice}


def _suffix(key: str) -> str:
    return key.split("/robot/", 1)[-1].split("/", 1)[-1]


def _recorded():
    """The newest session (of the last few) that holds real ExploreCandidates: its relevant messages in time order."""
    dirs = sorted((p for p in SESSIONS.glob("*") if (p / "bus.mcap").exists()), key=lambda p: (p / "bus.mcap").stat().st_mtime,
                  reverse=True)
    for d in dirs[:4]:
        recs = [r for r in reader.iter_messages(d) if _suffix(r.key) in WANT]
        for r in recs:                               # a recording made before a type was registered holds its bytes
            if isinstance(r.message, bytes):
                r.message = TYPES[_suffix(r.key)].FromString(r.message)
        if sum(1 for r in recs if _suffix(r.key) == "map/candidates") >= 20:
            return d, recs
    return None, []


def test_a_recorded_real_session_replays_into_the_board_and_the_picture(qtbot):
    d, recs = _recorded()
    if not recs:
        pytest.skip("no recorded session with ExploreCandidates under " + str(SESSIONS))
    cands = [r for r in recs if _suffix(r.key) == "map/candidates"]
    runs, cur = [], []
    for r in cands:                                  # a run: decision ids rise; they restart with the next run
        if cur and r.message.decision_id <= cur[-1].message.decision_id:
            runs.append(cur)
            cur = []
        cur.append(r)
    runs.append(cur)
    longest = max(runs, key=len)
    k = min(len(longest) - 1, max(5, len(longest) * 2 // 3))
    target = longest[k]
    until = target.log_time + 3_000_000_000           # its choice and status follow it, but never the next decision
    if k + 1 < len(longest):
        until = min(until, longest[k + 1].log_time - 1)
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08))
    qtbot.addWidget(t)
    t.resize(1220, 760)
    t.show()
    start = longest[0].log_time
    handlers = {"pose": t.show_pose, "map/tiles": t.show_tiles, "map/stations": t.show_stations, "map/objects": t.show_objects,
                "map/status": t.show_status, "map/candidates": t.show_candidates, "map/choice": t.show_choice}
    for r in recs:
        if r.log_time > until:
            break
        if r.log_time >= start - 600_000_000_000 or _suffix(r.key) in ("map/tiles", "map/stations", "map/objects"):
            handlers[_suffix(r.key)](r.message)
    t.canvas.fit()
    b = t.board
    want = target.message
    assert b.decision == want.decision_id and {f.id for f in b.current()} == {c.id for c in want.candidates}
    assert b.earlier(), "the frontiers of the decisions before this one are remembered"
    assert len(b.current()) >= 2
    if b.chosen_id():
        assert b.chosen_id() in {f.id for f in b.current()}
    labels = t.canvas.frontier_labels()
    assert {f.id for f in b.current() if t.canvas.rect().contains(t.canvas.to_screen(f.cand.x_m, f.cand.y_m).toPoint())} <= set(labels)
    SHOTS.mkdir(parents=True, exist_ok=True)
    assert t.grab().toImage().save(str(SHOTS / "frontiers-recorded-1220x760.png"))
    t.grab().toImage().save(str(DOCS_IMG / "frontiers-recorded-1220x760.png"))
    t.canvas.grab().toImage().save(str(SHOTS / "frontiers-recorded-map.png"))
    print(f"recorded session {d.name}: decision {b.decision} of {len(longest)}, {len(b.current())} offered, "
          f"{len(b.earlier())} earlier, chosen #{b.chosen_id()}\n" + "\n".join(b.lines()))
