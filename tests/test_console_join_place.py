"""Placing map B over map A by hand in the join preview (rover-bot#164, docs/2026-12-20-join-alignment-ui.md): the geometry alone, the Map tab
with real mouse and key events, and the window against the fake mapper, down to the MapCommand it receives."""
from __future__ import annotations

import math
import os
import random

import numpy as np
import pytest
from PyQt6.QtCore import QPoint, QPointF, Qt

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import mapcontrol, slam
from robo.console import join_place as jp
from robo.console.join_preview import A_RGB, JoinPreview, SavedGrids, occupancy_rgba
from robo.console.settings import Settings
from robo.console.tabs.map import ORIENTATIONS
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_pad import FakePadBackend
from robo.testing.slam_fake import FakeMapper
from tests.test_console_join import (A_BLOCK, B_BLOCK, FREE_RAW, T, Clock, answer, colour_at, grid, idle, report, said,  # noqa: F401
                                     tab, wire)

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(120)

K, Mod, Left, Right = Qt.Key, Qt.KeyboardModifier, Qt.MouseButton.LeftButton, Qt.MouseButton.RightButton
ALT, ALT_SHIFT = Mod.AltModifier, Mod.AltModifier | Mod.ShiftModifier
NO_TRANSFORM = dict(joined=False, has_transform=False, has_solved_origin=False)
TOO_THIN = "too little evidence: matches: 3 matches from 1 stations of B"


# -- the geometry, no Qt ------------------------------------------------------------------------------------
def test_turning_about_a_point_keeps_it_and_recovers_the_origin():
    rng = random.Random(164)
    for _ in range(200):
        t = (rng.uniform(-30, 30), rng.uniform(-30, 30), rng.uniform(-math.pi, math.pi))      # (B's origin far off the pivot)
        pivot, angle = (rng.uniform(-5, 5), rng.uniform(-5, 5)), rng.uniform(-7, 7)
        new = jp.turned_about(t, pivot, angle)
        under = jp.a_to_b(t, *pivot)                                   # the point of B that lies on the pivot
        assert mapcontrol.b_to_a(new, *under) == pytest.approx(pivot, abs=1e-9)
        q = (rng.uniform(-5, 5), rng.uniform(-5, 5))                  # any other turns round it, counterclockwise, at its distance
        was, now = mapcontrol.b_to_a(t, *q), mapcontrol.b_to_a(new, *q)
        a0 = math.atan2(was[1] - pivot[1], was[0] - pivot[0])
        a1 = math.atan2(now[1] - pivot[1], now[0] - pivot[0])
        assert math.dist(was, pivot) == pytest.approx(math.dist(now, pivot), abs=1e-9)
        assert math.remainder(a1 - a0 - angle, 2 * math.pi) == pytest.approx(0, abs=1e-6)
        assert mapcontrol.b_to_a(new, 0, 0) == pytest.approx(new[:2])  # the pose's x, y IS B's origin
        assert abs(new[2]) <= math.pi and not mapcontrol.align_problem(new)
        back = jp.turned_about(new, pivot, -angle)
        assert back[:2] == pytest.approx(t[:2], abs=1e-9) and math.remainder(back[2] - t[2], 2 * math.pi) == pytest.approx(0, abs=1e-9)


def test_a_quarter_turn_by_hand():
    # B's origin 1 m to the right of the pivot goes 1 m above it; its +x then points up
    new = jp.turned_about((3.0, 1.0, 0.0), (2.0, 1.0), math.pi / 2)
    assert new == pytest.approx((2.0, 2.0, math.pi / 2))
    assert mapcontrol.b_to_a(new, 1.0, 0.0) == pytest.approx((2.0, 3.0))


def test_a_to_b_is_the_way_back_and_the_middles_meet():
    t = (1.5, -2.0, 2.2)
    assert jp.a_to_b(t, *mapcontrol.b_to_a(t, 0.3, 4.0)) == pytest.approx((0.3, 4.0))
    a, b = (0.0, 0.0, 4.0, 2.0), (10.0, 20.0, 12.0, 26.0)
    t = jp.middle_on_middle(a, b)
    assert t[2] == 0.0 and mapcontrol.b_to_a(t, *jp.middle(b)) == pytest.approx((2.0, 1.0))


def test_the_middle_of_the_overlap():
    a, b = (0.0, 0.0, 4.0, 4.0), (0.0, 0.0, 4.0, 4.0)
    assert jp.overlap_middle(a, b, (0.0, 0.0, 0.0)) == pytest.approx((2.0, 2.0))
    assert jp.overlap_middle(a, b, (3.0, 2.0, 0.0)) == pytest.approx((3.5, 3.0))
    assert jp.overlap_middle(a, b, (5.0, 0.0, 0.0)) is None
    assert jp.overlap_middle(a, b, (4.0, 0.0, 0.0)) is None            # edge on edge: no area
    assert jp.overlap_middle(a, (-9.0, -9.0, 9.0, 9.0), (2.0, 2.0, 0.6)) == pytest.approx((2.0, 2.0))      # A wholly inside B
    # a small B turned by 45 degrees about A's corner: the quarter of the diamond that is inside, a triangle pair symmetric about the diagonal
    x, y = jp.overlap_middle(a, (-1.0, -1.0, 1.0, 1.0), (0.0, 0.0, math.pi / 4))
    assert x == pytest.approx(y) and x == pytest.approx(math.sqrt(2) / 3)


def test_the_known_rectangle_is_the_floor_seen_not_the_whole_tile():
    cells = np.full((slam.TILE_CELLS, slam.TILE_CELLS), slam.layer_spec("occupancy").unknown_raw, dtype=np.int8)
    cells[4:10, 20:30] = FREE_RAW                                      # rows are y: 4..9, columns x: 20..29
    g = SavedGrids(Clock())
    for m in slam.tile_messages("m", 1, 0, [(-1, 0, "occupancy", cells)], [slam.layer_spec("occupancy")], full=True):
        m.saved_map = "hall"
        g.apply(m)
    mirror = g.grid("hall")
    rgba, x0, y0 = occupancy_rgba(mirror, A_RGB)
    c, w = mirror.cell_m, slam.TILE_CELLS
    assert jp.known_rect(rgba, x0, y0, c) == pytest.approx(((20 - w) * c, 4 * c, (30 - w) * c, 10 * c))
    empty = np.zeros((4, 6, 4), dtype=np.uint8)
    assert jp.known_rect(empty, 1, 2, 0.5) == pytest.approx((0.5, 1.0, 3.5, 3.0))


# -- what the answer means: the brief's table ---------------------------------------------------------------
CONTRA = "the operator's alignment is contradicted: the evidence puts B at (0.1, 0.0) m (chi-square 25.8, the limit 14.2)"
AMBIGUOUS = "the matches are ambiguous: a rival set has 7 claims"


@pytest.mark.parametrize("rep, code, words, own, kind, says", [
    (dict(has_align=True), 0, "would join", "", jp.AGREED, "without your placement and agree"),
    (dict(has_align=True, has_align_off=True, align_off_m=0.21, align_off_heading_rad=math.radians(-2)), 0, "", "", jp.AGREED,
     "ended 0.21 m and -2.0 deg from where you put it"),
    (dict(has_align=True, align_decided=True), 0, "", TOO_THIN, jp.DECIDED, "LOOK AT THE WALLS before Join"),
    (dict(has_align=True, align_decided=True, dry_run=False), 0, "", "", jp.DECIDED, "LOOK AT THE WALLS of the joined map"),
    (dict(has_align=True, has_align_off=True, joined=False, has_solved_origin=False), pb.REFUSAL_JOIN_REFUSED, CONTRA, "", jp.CONTRADICTED,
     "Robot's answer"),
    (dict(has_align=True, **NO_TRANSFORM), pb.REFUSAL_JOIN_REFUSED, CONTRA, TOO_THIN, jp.CONTRADICTED, "nowhere by itself"),
    (dict(has_align=True, **NO_TRANSFORM), pb.REFUSAL_JOIN_REFUSED, "ambiguous: two sets: place B more closely", AMBIGUOUS, jp.REFUSED,
     "more closely"),
    (dict(has_align=True, **NO_TRANSFORM), pb.REFUSAL_JOIN_REFUSED, "the operator's alignment is NOT checked: no match", TOO_THIN,
     jp.NOT_JUDGED, "better does not help"),
    (dict(has_align=True, **NO_TRANSFORM), pb.REFUSAL_JOIN_REFUSED, AMBIGUOUS, AMBIGUOUS, jp.NOT_JUDGED, "never judged"),
    (dict(has_align=True, joined=False), pb.REFUSAL_JOIN_REFUSED, AMBIGUOUS, AMBIGUOUS, jp.NOT_JUDGED, "never judged"),   # with a transform too
    (dict(has_align=True, **NO_TRANSFORM), pb.REFUSAL_JOIN_REFUSED, "too uncertain", "", jp.REFUSED, "refused"),
    (None, pb.REFUSAL_BAD_ALIGNMENT, "the alignment is not usable", "", jp.UNUSABLE, "a fault of this console"),
    (None, pb.REFUSAL_BUSY, "another join is being computed", "", jp.NOT_JUDGED, "not checked"),
    (dict(), 0, "would join", "", jp.IGNORED, "joins A and B by the matches alone"),
    (NO_TRANSFORM, pb.REFUSAL_JOIN_REFUSED, TOO_THIN, TOO_THIN, jp.IGNORED, "refused A and B by the matches alone"),
])
def test_what_the_answer_says_about_the_placement(rep, code, words, own, kind, says):
    got = jp.outcome(report(7, **rep) if rep is not None else None, code, words, own)
    assert got[0] == kind and says in got[1], got


def test_a_preview_goes_back_to_the_robots_own_verdict():
    pv = JoinPreview("lab", "hall", request_id=7, report=report(7, **NO_TRANSFORM), refusal=TOO_THIN, refusal_code=pb.REFUSAL_JOIN_REFUSED)
    pv.note_own()
    assert pv.shown() is None and pv.join_problem() == ""              # no placement: Join is as it was
    pv.placed = (1.0, 2.0, 0.1)
    assert pv.unchecked() and "Check it first" in pv.join_problem() and pv.outcome() == ("", "") and "not checked" in pv.headline()
    pv.check_sent(8)
    pv.note_own()                                                      # (not the own verdict: this one carries a placement)
    assert pv.computing() and not pv.unchecked() and "being checked" in pv.join_problem() and pv.own[1] == TOO_THIN
    pv.report = report(8, has_align=True, align_decided=True)
    assert pv.join_problem() == "" and pv.shown() == pv.answer() and pv.other() == (1.0, 2.0, 0.1)
    pv.placed = (1.1, 2.0, 0.1)                                        # moved again: that verdict is of something else
    assert pv.unchecked() and pv.join_problem() and pv.shown() == (1.1, 2.0, 0.1) and pv.other() == pv.answer()
    pv.clear_placement()
    assert pv.placed is None and pv.refusal == TOO_THIN and pv.report.request_id == 7 and pv.shown() is None and pv.other() is None


# -- the tab --------------------------------------------------------------------------------------------------
@pytest.fixture
def open_preview(tab):
    """Opens the preview with both grids there; `verdict(**)` answers the newest command. .sent: every MapCommand the tab asked to send."""
    class Open:
        def __init__(self) -> None:
            self.tab, self.canvas, self.sent = tab, tab.canvas, []
            tab.command_requested.connect(self.sent.append)

        def preview(self, **kw):
            tab.preview_button.click()
            for m in answer("lab", A_BLOCK) + answer("hall", B_BLOCK, map_id="m2"):
                tab.show_saved_tiles(m)
            self.verdict(**kw)
            return self.canvas.preview

        def verdict(self, words: str = "would join", code: int = 0, **kw) -> None:
            cmd = self.sent[-1]
            if cmd.has_align:
                kw = dict(has_align=True, align_x_m=cmd.align_x_m, align_y_m=cmd.align_y_m, align_heading_rad=cmd.align_heading_rad) | kw
            rep = report(cmd.request_id, dry_run=cmd.dry_run, **kw)
            tab.show_status(idle(reply_to=cmd.request_id, reply_kind=cmd.kind, reply_accepted=rep.joined, reply_text=words,
                                 reply_refusal=code or (0 if rep.joined else pb.REFUSAL_JOIN_REFUSED), join=rep))
    return Open()


def px(c, x: float, y: float) -> QPoint:
    return c.to_screen(x, y).toPoint()


def drag(qtbot, c, a: QPoint, b: QPoint, mods=Mod.NoModifier, release: bool = True) -> None:
    qtbot.mousePress(c, Left, mods, a)
    qtbot.mouseMove(c, (a + b) / 2)
    qtbot.mouseMove(c, b)
    if release:
        qtbot.mouseRelease(c, Left, mods, b)


def sent_align(cmd: pb.MapCommand) -> tuple[float, float, float]:
    assert cmd.has_align
    return cmd.align_x_m, cmd.align_y_m, cmd.align_heading_rad


def test_drag_check_and_join_send_the_same_numbers_and_a_move_sends_nothing(qtbot, open_preview):
    o = open_preview
    tab, c = o.tab, o.canvas
    assert not tab.place_button.isVisible()
    width = tab.side_scroll.widget().minimumSizeHint().width()
    pv = o.preview()
    assert tab.place_button.isEnabled() and not tab.check_button.isEnabled() and tab.join_button.isEnabled()
    assert not tab.clear_place_button.isEnabled() and not tab.place_text.isVisible()
    tab.place_button.click()
    start = pv.solved()
    assert c.placing and pv.placed is None and pv.shown(True) == start             # from the solve's origin, not the transform
    assert "not moved yet" in tab.place_text.text() and tab.join_button.isEnabled()
    assert tab.side_scroll.widget().minimumSizeHint().width() == width             # the new buttons do not push the side panel wider
    n = len(o.sent)
    a = px(c, *mapcontrol.b_to_a(start, 1.0, 1.0))                                # on B's floor
    b = a + QPoint(60, -35)
    view = (c.scale, c.centre)
    drag(qtbot, c, a, b)
    (x0, y0), (x1, y1) = c.to_map(QPointF(a)), c.to_map(QPointF(b))
    assert pv.placed == pytest.approx((start[0] + x1 - x0, start[1] + y1 - y0, start[2]))
    assert (c.scale, c.centre) == view and len(o.sent) == n                       # the view stayed, nothing went out
    x, y, h = pv.placed
    assert tab.place_text.text() == f"B at x {x:+.2f} m, y {y:+.2f} m\nturned {math.degrees(h):+.1f} deg\nplaced by hand, not checked"
    r, g, bl = colour_at(tab, *mapcontrol.b_to_a(pv.placed, 1.75, 0.5))           # B's wall is drawn where it was put
    assert r > 200 and 110 < g < 180 and bl < 110
    assert not tab.join_button.isEnabled() and "Check it first" in tab.join_button.toolTip()
    tab.check_button.click()
    cmd = o.sent[-1]
    assert len(o.sent) == n + 1 and cmd.dry_run and (cmd.join_a, cmd.join_b) == ("lab", "hall")
    assert sent_align(cmd) == pytest.approx(pv.placed, abs=1e-5)
    assert "being checked" in tab.place_text.text() and not tab.check_button.isEnabled()
    o.verdict(has_align_off=True, align_off_m=0.2)
    assert pv.outcome()[0] == jp.AGREED and pv.shown(True) == pv.solved() and pv.other(True) == pv.placed
    assert tab.join_button.isEnabled() and "with your placement" in pv.headline()
    assert (c.scale, c.centre) == view                                            # the verdict does not move the view either
    tab.check_button.click()                                                      # checked again: where the operator put it, not where B is drawn
    assert sent_align(o.sent[-1]) == sent_align(cmd)
    o.verdict(has_align_off=True, align_off_m=0.2)
    tab.join_button.click()
    cmd2 = o.sent[-1]
    assert not cmd2.dry_run and sent_align(cmd2) == sent_align(cmd)


@pytest.mark.parametrize("orientation", sorted(ORIENTATIONS))
def test_what_the_mouse_holds_of_b_stays_under_it_however_the_map_is_turned(qtbot, open_preview, orientation):
    o = open_preview
    c = o.canvas
    c.set_orientation(orientation)
    pv = o.preview()
    o.tab.place_button.click()
    c.zoom_at(0.7, QPointF(c.rect().center()))
    a = px(c, *mapcontrol.b_to_a(pv.shown(True), 1.0, 1.0))
    held = jp.a_to_b(pv.shown(True), *c.to_map(QPointF(a)))
    drag(qtbot, c, a, a + QPoint(-41, 23))
    at = c.to_screen(*mapcontrol.b_to_a(pv.placed, *held))
    assert (at.x(), at.y()) == pytest.approx((a.x() - 41, a.y() + 23), abs=1e-6)
    # Shift+drag, a quarter turn round the pivot from screen right to screen up: counterclockwise, the held point ends on the new ray
    before, pivot = pv.placed, c.turn_pivot()
    p = c.to_screen(*pivot)
    right, up = QPointF(p.x() + 90, p.y()).toPoint(), QPointF(p.x(), p.y() - 90).toPoint()
    held = jp.a_to_b(before, *c.to_map(QPointF(right)))
    drag(qtbot, c, right, up, Mod.ShiftModifier)
    assert math.degrees(math.remainder(pv.placed[2] - before[2], 2 * math.pi)) == pytest.approx(90, abs=1.0)
    assert mapcontrol.b_to_a(pv.placed, *jp.a_to_b(before, *pivot)) == pytest.approx(pivot, abs=1e-6)        # the pivot stayed
    at = c.to_screen(*mapcontrol.b_to_a(pv.placed, *held))
    assert (at.x(), at.y()) == pytest.approx((up.x(), up.y()), abs=2.0)
    # a key step goes the way the arrow points on the screen
    t = pv.placed
    c.nudge_b(0.5, 0.0)
    moved = c.to_screen(*pv.placed[:2]) - c.to_screen(*t[:2])
    assert (moved.x(), moved.y()) == pytest.approx((0.5 * c.scale, 0.0), abs=1e-6)
    c.nudge_b(0.0, 0.5)
    moved = c.to_screen(*pv.placed[:2]) - c.to_screen(*t[:2])
    assert (moved.x(), moved.y()) == pytest.approx((0.5 * c.scale, 0.5 * c.scale), abs=1e-6)


def test_beside_b_a_drag_pans_and_a_click_or_a_dropped_drag_places_nothing(qtbot, open_preview):
    o = open_preview
    c = o.canvas
    pv = o.preview()
    o.tab.place_button.click()
    on_b = px(c, *mapcontrol.b_to_a(pv.shown(True), 1.0, 1.0))
    beside = QPoint(c.width() - 5, c.height() // 2)
    assert c.over_b(QPointF(on_b)) and not c.over_b(QPointF(beside))
    centre = c.centre
    drag(qtbot, c, beside, beside + QPoint(-50, 10))
    assert pv.placed is None and c.centre != centre
    on_b = px(c, *mapcontrol.b_to_a(pv.shown(True), 1.0, 1.0))
    qtbot.mouseClick(c, Left, pos=on_b)
    qtbot.mousePress(c, Left, pos=on_b)
    qtbot.mouseMove(c, on_b + QPoint(2, 1))                           # a hand that shakes is not a placement
    qtbot.mouseRelease(c, Left, pos=on_b + QPoint(2, 1))
    assert pv.placed is None
    drag(qtbot, c, on_b, on_b + QPoint(30, 30), release=False)
    assert pv.placed is not None
    qtbot.mousePress(c, Right, pos=on_b + QPoint(30, 30))             # a right click gives back what was before: here, none
    qtbot.mouseMove(c, on_b + QPoint(60, 60))
    qtbot.mouseRelease(c, Left, pos=on_b + QPoint(60, 60))
    assert pv.placed is None and o.tab.join_button.isEnabled()
    o.tab.place_button.click()                                        # let go of B: the drag on it pans, as before
    centre = c.centre
    drag(qtbot, c, on_b, on_b + QPoint(30, 30))
    drag(qtbot, c, on_b, on_b + QPoint(30, 30), Mod.ShiftModifier)
    assert pv.placed is None and c.centre != centre


def test_fine_steps_from_the_keyboard_only_while_placing(qtbot, open_preview):
    o = open_preview
    tab, c = o.tab, o.canvas
    tab.activateWindow()
    qtbot.waitUntil(tab.isActiveWindow, timeout=3000)
    pv = o.preview()
    qtbot.keyClick(tab, K.Key_Left, ALT)
    assert pv.placed is None
    tab.place_button.click()
    t = pv.shown(True)
    qtbot.keyClick(tab, K.Key_Left)                                    # a bare arrow is the robot's
    assert pv.placed is None
    qtbot.keyClick(tab, K.Key_Right, ALT)
    moved = c.to_screen(*pv.placed[:2]) - c.to_screen(*t[:2])
    assert (moved.x(), moved.y()) == pytest.approx((jp.NUDGE_M * c.scale, 0.0), abs=1e-6)
    qtbot.keyClick(tab, K.Key_Up, ALT)
    qtbot.keyClick(tab, K.Key_Down, ALT)
    qtbot.keyClick(tab, K.Key_Left, ALT)
    assert pv.placed == pytest.approx(t, abs=1e-9)
    pivot = c.turn_pivot()
    for _ in range(4):
        qtbot.keyClick(tab, K.Key_Left, ALT_SHIFT)
    assert pv.placed[2] - t[2] == pytest.approx(4 * jp.NUDGE_RAD) and c.turn_pivot() == pivot
    for _ in range(4):
        qtbot.keyClick(tab, K.Key_Right, ALT_SHIFT)
    assert pv.placed == pytest.approx(t, abs=1e-9)                     # the same point all the way: there and back is nothing


def test_refused_without_a_transform_b_starts_with_its_middle_on_as(qtbot, open_preview):
    o = open_preview
    tab, c = o.tab, o.canvas
    pv = o.preview(words=TOO_THIN, **NO_TRANSFORM)
    b_wall = (1.75, 0.5)
    assert pv.shown(False) is None and tab.place_button.isEnabled()
    tab.place_button.click()
    t = pv.shown(True)
    assert t == jp.middle_on_middle(pv.known("a"), pv.known("b")) and pv.placed is None
    assert colour_at(tab, *mapcontrol.b_to_a(t, *b_wall))[0] > 200     # drawn, with no transform
    assert "its middle on A's" in " ".join(tab.place_text.text().split()) and not tab.check_button.isEnabled()
    at = px(c, *mapcontrol.b_to_a(t, 1.0, 1.0))
    drag(qtbot, c, at, at + QPoint(25, 0))
    assert not tab.robot_answer_button.isEnabled() and "no answer of its own" in tab.robot_answer_button.toolTip()
    tab.check_button.click()
    o.verdict(align_decided=True, matches_used=3)
    assert pv.outcome()[0] == jp.DECIDED and tab.join_button.isEnabled() and "look at the walls" in said(tab)
    # no placement: the first verdict and its words again, and a Join without numbers
    tab.clear_place_button.click()
    assert pv.placed is None and not c.placing and TOO_THIN in pv.headline() and TOO_THIN in said(tab)
    assert "operator's alignment" not in said(tab) and not tab.place_text.isVisible()
    tab.join_button.click()
    assert not o.sent[-1].has_align and not o.sent[-1].dry_run


def test_a_contradicted_placement_stays_and_the_robots_answer_can_be_taken(qtbot, open_preview):
    o = open_preview
    tab, c = o.tab, o.canvas
    pv = o.preview()
    tab.place_button.click()
    view = (c.scale, c.centre)
    c.nudge_b(1.5, 0.0)
    placed = pv.placed
    tab.check_button.click()
    o.verdict(words=CONTRA, joined=False, has_solved_origin=False, has_align_off=True, align_off_m=1.5)
    assert (c.scale, c.centre) == view                                 # the picture is not framed anew under the operator's hand
    assert pv.shown(True) == placed and pv.other(True) == pytest.approx(T, abs=1e-6)     # B where it was put, the evidence's dashed
    assert not tab.join_button.isEnabled() and "evidence puts B elsewhere" in tab.join_button.toolTip()
    assert CONTRA in pv.headline() and "contradicted" in said(tab) and "press Robot's answer" in said(tab)
    tab.robot_answer_button.click()
    assert pv.placed == pytest.approx(T, abs=1e-6) and pv.unchecked() and not tab.join_button.isEnabled()
    assert "B was moved since" in said(tab)
    tab.check_button.click()
    assert sent_align(o.sent[-1]) == pytest.approx(T, abs=1e-6)


def test_matches_that_contradict_each_other_never_judged_the_placement(open_preview):
    o = open_preview
    pv = o.preview(words=AMBIGUOUS, **NO_TRANSFORM)
    o.tab.place_button.click()
    o.canvas.nudge_b(0.1, 0.0)
    o.tab.check_button.click()
    o.verdict(words=AMBIGUOUS, **NO_TRANSFORM)
    assert pv.outcome()[0] == jp.NOT_JUDGED and "never judged" in said(o.tab) and not o.tab.join_button.isEnabled()


def test_an_older_mapper_ignored_the_placement_and_join_is_not_offered_with_it(open_preview):
    o = open_preview
    tab = o.tab
    pv = o.preview()
    tab.place_button.click()
    o.canvas.nudge_b(0.1, 0.0)
    tab.check_button.click()
    o.verdict(has_align=False)
    assert pv.outcome()[0] == jp.IGNORED and "IGNORED" in pv.headline() and "from before placements" in said(tab)
    assert not tab.join_button.isEnabled() and not tab.join_load_button.isEnabled() and pv.shown(True) == pv.placed
    tab.clear_place_button.click()
    assert tab.join_button.isEnabled()
    tab.join_button.click()
    assert not o.sent[-1].has_align


def test_a_placement_does_not_survive_another_a_or_b_nor_a_new_preview(open_preview):
    o = open_preview
    tab = o.tab
    names = ["lab", "hall", "den"]
    tab.show_status(idle(saved_maps=names))
    pv = o.preview()
    tab.show_status(idle(saved_maps=names))
    tab.place_button.click()
    o.canvas.nudge_b(0.1, 0.0)
    assert pv.placed is not None
    tab.join_b.setCurrentText("den")
    assert pv.placed is None and not o.canvas.placing and not tab.place_button.isEnabled()
    tab.join_button.click()
    assert o.sent[-1].join_b == "den" and not o.sent[-1].has_align
    o.verdict()
    tab.join_b.setCurrentText("hall")
    assert pv.placed is None and tab.place_button.isEnabled()         # back again: still none
    tab.show_status(idle(saved_maps=names))
    tab.place_button.click()
    o.canvas.nudge_b(0.1, 0.0)
    tab.preview_button.click()
    assert not o.sent[-1].has_align and o.canvas.preview.placed is None and not o.canvas.placing
    o.verdict()
    tab.show_status(idle(saved_maps=["lab", "den"]))                  # the robot lost B: the picks change without a click
    assert tab.join_b.currentText() == "den" and o.canvas.preview.placed is None


def test_a_check_still_out_when_the_placement_is_dropped_changes_nothing(open_preview):
    o = open_preview
    pv = o.preview()
    own = pv.headline()
    o.tab.place_button.click()
    o.canvas.nudge_b(0.1, 0.0)
    o.tab.check_button.click()
    o.tab.clear_place_button.click()
    assert pv.headline() == own
    o.verdict(words=CONTRA, joined=False, has_align_off=True)
    assert pv.headline() == own and pv.placed is None and not pv.refused()


def test_while_b_is_placed_ctrl_z_does_not_undo_an_object_edit(open_preview):
    tab = open_preview.tab
    open_preview.preview()
    tab.edits.can_send, tab.edits.newest = (lambda: True), (lambda: object())        # an edit that could be undone
    tab.refresh_edit_actions()
    assert tab.undo_action.isEnabled()
    tab.place_button.click()
    assert not tab.undo_action.isEnabled() and all(k.isEnabled() for k in tab.place_keys)
    tab.close_preview_button.click()
    assert tab.undo_action.isEnabled() and not any(k.isEnabled() for k in tab.place_keys) and not open_preview.canvas.placing


# -- in the window, against the fake mapper: what is on the wire ---------------------------------------------
@pytest.fixture
def rig(qtbot, wire, tmp_path, monkeypatch):  # noqa: F811
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    mapper = FakeMapper(wire.bus(), wire.description, speed=4.0)
    for name, block in (("lab", A_BLOCK), ("hall", B_BLOCK)):
        mapper.saved[name] = (f"id-{name}", [])
        mapper.saved_grids[name] = (f"id-{name}", 1, [(0, 0, "occupancy", grid(block))])
    commands: list[pb.MapCommand] = []
    wire.bus().subscribe(robo_bus.map_command_key(wire.description.id), lambda _k, m: commands.append(m), pb.MapCommand)
    mapper.start()
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    win.activateWindow()
    qtbot.waitUntil(win.isActiveWindow, timeout=3000)
    qtbot.waitUntil(lambda: win._state is not None and win.tabs.indexOf(win.map_tab) >= 0, timeout=10000)
    win.tabs.setCurrentWidget(win.map_tab)
    qtbot.waitUntil(lambda: win.map_tab.preview_button.isEnabled(), timeout=10000)
    yield win, mapper, commands
    win.shutdown()
    mapper.close()
    win.close()
    win.deleteLater()


def intents(wire, win):  # noqa: F811
    return [m for m in wire.adapter.messages("cmd/intent") if m.controller_id == win.controller.id]


def test_a_pair_the_matches_cannot_place_is_placed_checked_and_joined(qtbot, rig):
    win, mapper, commands = rig
    t, c = win.map_tab, win.map_tab.canvas
    mapper.join_plan.update(x=1.0, y=0.4, heading=math.radians(8), needs_align=True, used=3)
    t.join_a.setCurrentText("lab")
    t.join_b.setCurrentText("hall")
    t.preview_button.click()
    pv = c.preview
    qtbot.waitUntil(lambda: pv.refused() and t.place_button.isEnabled(), timeout=10000)
    assert pv.transform() is None and "too thin alone" in pv.headline()
    t.place_button.click()
    start = pv.shown(True)
    at = px(c, *mapcontrol.b_to_a(start, 1.0, 1.0))
    drag(qtbot, c, at, at + (px(c, 3.5, 0.0) - px(c, 0.0, 0.0)))       # far off: contradicted
    n = len(commands)
    t.check_button.click()
    qtbot.waitUntil(lambda: pv.outcome()[0] == jp.CONTRADICTED, timeout=10000)
    assert [(m.dry_run, m.has_align) for m in commands[n:]] == [(True, True)]
    assert sent_align(commands[-1]) == pytest.approx(pv.placed, abs=1e-5) and not t.join_button.isEnabled()
    # near it now: B's middle where the plan has it, then turned by the keys
    middle = jp.middle(pv.known("b"))
    here, there = mapcontrol.b_to_a(pv.placed, *middle), mapcontrol.b_to_a((1.0, 0.4, math.radians(8)), *middle)
    c.fit()
    a = px(c, *here)
    drag(qtbot, c, a, a + (px(c, *there) - px(c, *here)))
    for _ in range(10):
        qtbot.keyClick(win, K.Key_Left, ALT_SHIFT)
    assert math.degrees(pv.placed[2]) == pytest.approx(5.0)
    assert len(commands) == n + 1                                      # (the moves and the keys sent nothing)
    qtbot.waitUntil(t.check_button.isEnabled, timeout=5000)
    t.check_button.click()
    qtbot.waitUntil(lambda: pv.outcome()[0] == jp.DECIDED and t.join_button.isEnabled(), timeout=10000)
    assert "LOOK AT THE WALLS" in pv.outcome()[1]
    t.join_button.click()
    qtbot.waitUntil(lambda: "join-lab-hall" in t.control.status.saved_maps, timeout=10000)
    check, join = commands[-2:]
    assert check.dry_run and not join.dry_run and sent_align(check) == sent_align(join) == pytest.approx(pv.placed, abs=1e-5)


def test_an_older_mapper_on_the_wire(qtbot, rig):
    win, mapper, _commands = rig
    t, c = win.map_tab, win.map_tab.canvas
    mapper.knows_align = False
    t.join_a.setCurrentText("lab")
    t.join_b.setCurrentText("hall")
    t.preview_button.click()
    qtbot.waitUntil(lambda: c.preview.solved() is not None and t.place_button.isEnabled(), timeout=10000)
    t.place_button.click()
    c.nudge_b(0.3, 0.0)
    qtbot.waitUntil(t.check_button.isEnabled, timeout=5000)
    t.check_button.click()
    qtbot.waitUntil(lambda: c.preview.outcome()[0] == jp.IGNORED, timeout=10000)
    assert not t.join_button.isEnabled()


def test_the_placing_keys_never_drive_the_robot_and_a_key_let_go_under_alt_is_let_go(qtbot, wire, rig):  # noqa: F811
    win, _mapper, _commands = rig
    t = win.map_tab
    t.preview_button.click()
    qtbot.waitUntil(t.place_button.isEnabled, timeout=10000)
    t.place_button.click()
    win.take_control()
    qtbot.waitUntil(lambda: win.controller.holds_control, timeout=3000)
    for key, mods in ((K.Key_Up, ALT), (K.Key_Left, ALT_SHIFT)):
        n = len(intents(wire, win))
        qtbot.keyPress(win, key, mods)
        qtbot.waitUntil(lambda n=n: len(intents(wire, win)) > n + 4, timeout=3000)
        assert all(v == 0 for m in intents(wire, win)[n:] for k, v in m.channels.items() if k in ("linear", "angular"))
        qtbot.keyRelease(win, key, mods)
    assert t.canvas.preview.placed is not None
    qtbot.keyPress(win, K.Key_W)                                       # driving: the bare key still does
    qtbot.waitUntil(lambda: intents(wire, win)[-1].channels["linear"] > 0, timeout=3000)
    qtbot.keyRelease(win, K.Key_W, ALT)                                # let go with Alt down: it must not go on driving
    qtbot.waitUntil(lambda: intents(wire, win)[-1].channels["linear"] == 0, timeout=3000)


def test_a_driving_key_let_go_in_an_open_drop_down_is_let_go(qtbot, wire, rig):  # noqa: F811
    win, _mapper, _commands = rig
    win.take_control()
    qtbot.waitUntil(lambda: win.controller.holds_control and len(intents(wire, win)) > 2, timeout=3000)   # (a key held from before drives nothing)
    qtbot.keyPress(win, K.Key_W)
    qtbot.waitUntil(lambda: any(m.channels["linear"] > 0 for m in intents(wire, win)), timeout=3000)
    box = win.map_tab.join_b
    box.showPopup()                                                    # a window of its own: the release goes to it
    popup = box.view()
    assert popup.window() is not win
    qtbot.keyRelease(popup, K.Key_W)
    qtbot.waitUntil(lambda: intents(wire, win)[-1].channels["linear"] == 0, timeout=3000)
    box.hidePopup()


def test_space_is_stop_with_alt_down_and_a_preview_button_focused(qtbot, wire, rig):  # noqa: F811
    win, _mapper, commands = rig
    t = win.map_tab
    t.preview_button.click()
    qtbot.waitUntil(t.place_button.isEnabled, timeout=10000)
    t.place_button.click()
    win.take_control()
    qtbot.waitUntil(lambda: win.controller.holds_control and len(intents(wire, win)) > 2, timeout=3000)   # (a key held from before drives nothing)
    qtbot.keyPress(win, K.Key_W)
    qtbot.waitUntil(lambda: any(m.channels["linear"] > 0 for m in intents(wire, win)), timeout=3000)
    for button in (t.place_button, t.check_button):
        was = t.place_button.isChecked()
        stops = []
        win.stop = lambda why, stops=stops: stops.append(why)          # (the real one is tested where it lives)
        qtbot.keyClick(button, K.Key_Space, ALT)
        assert stops == ["Space key"] and t.place_button.isChecked() == was
        del win.stop
    qtbot.keyRelease(win, K.Key_W)
