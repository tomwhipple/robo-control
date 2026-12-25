"""The Map tab's Join control (rover-bot#164): pick A and B from the saved maps, Preview (a dry run whose verdict places B's grid over
A's), Join and Join and load; the saved maps' grids asked for by name (MapRequest.saved_map); alone and against the fake mapper."""
from __future__ import annotations

import math
import os

import numpy as np
import pytest
from PyQt6.QtCore import QPoint, Qt

import robo_v1_pb2 as pb
from robo import mapcontrol, slam
from robo.console.join_preview import (A_RGB, ASK_AGAIN_S, ASK_MAX, B_RGB, OLD_MAPPER_TEXT, JoinPreview, SavedGrids,
                                       occupancy_rgba)
from robo.console.settings import Settings
from robo.console.tabs.map import MapTab
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_pad import FakePadBackend
from robo.testing.slam_fake import FakeMapper
from robo.testing.wire import Wire
from tests.test_schematic import description

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(120)

FREE = pb.ControlState(holder_id="")
N = slam.TILE_CELLS
SURE = 30            # raw occupancy: 3.0 log-odds, drawn fully opaque
FREE_RAW = -20
T = (0.5, 0.3, math.radians(30.0))


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


def grid(block: tuple[int, int, int, int]) -> np.ndarray:
    """One tile: free floor, and a sure wall over cells x0..x1, y0..y1 (exclusive ends; row 0 is the lowest y)."""
    cells = np.full((N, N), FREE_RAW, dtype=np.int8)
    x0, y0, x1, y1 = block
    cells[y0:y1, x0:x1] = SURE
    return cells


def answer(name: str, block: tuple[int, int, int, int], map_id: str = "m1", rev: int = 3, saved: bool = True) -> list[pb.MapTiles]:
    out = slam.tile_messages(map_id, rev, 0, [(0, 0, "occupancy", grid(block))], [slam.layer_spec("occupancy")], full=True)
    for m in out:
        if saved:
            m.saved_map = name
    return out


A_BLOCK = (10, 10, 20, 20)       # A's wall: 0.5 .. 1.0 m in x and y
B_BLOCK = (30, 5, 40, 15)        # B's wall in B's frame: 1.5 .. 2.0 m in x, 0.25 .. 0.75 m in y


def report(rid: int, **kw) -> pb.MapJoinReport:
    base = dict(request_id=rid, dry_run=True, map_a="lab", map_b="hall", joined=True, result_name="join-lab-hall", has_transform=True,
                t_x_m=T[0], t_y_m=T[1], t_heading_rad=T[2], t_sd_m=0.03, t_sd_heading_rad=0.02, matches_used=14, matches_left_out=3,
                home_used=True, stations_a=12, stations_b=9, seconds=2.5, has_solved_origin=True, b_origin_x_m=0.51,
                b_origin_y_m=0.29, b_origin_heading_rad=T[2] + 0.004)
    base.update(kw)
    return pb.MapJoinReport(**base)


# -- no Qt: the grids, their pictures, the preview's words ------------------------------------------------
def test_a_saved_maps_grid_is_held_by_name_and_an_old_mappers_answer_is_dropped():
    g = SavedGrids(Clock())
    assert g.grid("lab") is None
    got = [g.apply(m) for m in answer("lab", A_BLOCK)]
    assert got[-1] == "lab" and g.grid("lab") is not None and not g.old_mapper
    assert g.apply(answer("lab", A_BLOCK)[0]) is None                  # the same revision again: nothing new
    assert g.apply(answer("hall", B_BLOCK, saved=False)[0]) is None    # the live map, from a mapper that ignores the name
    assert g.old_mapper and g.grid("hall") is None


def test_a_grid_is_fetched_again_a_few_times_then_given_up_on():
    clock = Clock()
    g = SavedGrids(clock)
    for _ in range(ASK_MAX):
        assert g.to_ask("lab") and not g.to_ask("lab")                 # requested: not again at once
        g.started("lab")
        clock.t += 30.0                                                # a fetch out longer than any pause is never asked again
        assert not g.to_ask("lab") and not g.given_up("lab")
        g.ended("lab")
        assert not g.to_ask("lab")                                     # the pause counts from its end
        clock.t += ASK_AGAIN_S
    assert not g.to_ask("lab") and g.given_up("lab")
    g.reset("lab")
    assert g.to_ask("lab") and not g.given_up("lab")
    for m in answer("lab", A_BLOCK):
        g.apply(m)
    clock.t += ASK_AGAIN_S
    assert not g.to_ask("lab")                                         # held whole: never asked again


def test_a_request_the_bridge_did_not_start_is_not_counted():
    clock = Clock()
    g = SavedGrids(clock)
    for _ in range(3 * ASK_MAX):                                       # (a fetch of it out already, or the bus closed)
        assert g.to_ask("lab")
        clock.t += ASK_AGAIN_S
    assert not g.given_up("lab") and g.asked.get("lab") is None


def test_the_tab_counts_only_fetches_the_bridge_started(tab):
    asked: list[str] = []
    tab.saved_map_requested.connect(asked.append)
    tab.preview_button.click()
    assert asked == ["lab", "hall"]
    tab.saved_map_fetching("lab", True)                                # the bridge began A's only (B's: one was out already)
    assert tab.saved_grids.asked["lab"][1] == 1 and "hall" not in tab.saved_grids.asked
    assert not tab.saved_grids.to_ask("lab")                           # out: never requested again meanwhile
    tab.saved_map_fetching("lab", False)
    assert tab.saved_grids.fetching == set() and not tab.saved_grids.given_up("lab")


def test_the_picture_has_the_highest_y_on_top_and_the_walls_opaque():
    g = SavedGrids(Clock())
    for m in answer("lab", A_BLOCK):
        g.apply(m)
    rgba, x0, y0 = occupancy_rgba(g.grid("lab"), A_RGB)
    assert rgba.shape == (N, N, 4) and (x0, y0) == (0, 0)
    row = N - 1 - 15                                                   # cell y 15, counted from the top
    assert tuple(rgba[row, 15]) == (*A_RGB, 255)
    assert rgba[row, 25, 3] == 38 and tuple(rgba[row, 25, :3]) == A_RGB  # free floor: a faint wash
    empty = slam.MapMirror()
    assert occupancy_rgba(empty, A_RGB) is None


def test_the_preview_says_computing_the_verdict_or_the_refusal_and_frames_b_where_t_puts_it():
    pv = JoinPreview("lab", "hall", request_id=7)
    assert pv.computing() and "computing" in pv.headline() and pv.transform() is None
    pv.report = report(7, running=True, joined=False)
    assert pv.computing() and pv.transform() is None                  # the running report has no verdict yet
    pv.report = report(7)
    assert not pv.computing() and pv.transform() == pytest.approx(T) and pv.solved()[0] == pytest.approx(0.51)
    assert pv.headline().endswith("would join, 14 matches used, 3 left out, home used")
    img = np.zeros((N, N, 4), dtype=np.uint8)
    pv.pictures = {"a": (img, 0, 0, 0.05), "b": (img, 0, 0, 0.05)}
    x0, y0, x1, y1 = pv.bounds_m()
    corner = mapcontrol.b_to_a(T, 3.2, 3.2)
    assert x0 == pytest.approx(min(0.0, mapcontrol.b_to_a(T, 0, 3.2)[0])) and y1 == pytest.approx(max(3.2, corner[1]))
    refused = JoinPreview("lab", "hall", request_id=8, refusal="another join is being computed")
    assert refused.refused() and not refused.computing()
    assert refused.headline().endswith("REFUSED: another join is being computed")
    late = JoinPreview("lab", "hall", request_id=9, report=report(9, joined=False), refusal="the two maps do not agree")
    assert late.refused() and "REFUSED: the two maps do not agree" in late.headline()


def test_join_lines_say_bs_origin_after_the_solve():
    lines = mapcontrol.join_lines(report(7))
    assert any(line.startswith("B's origin after the solve: x +0.510 m, y +0.290 m") for line in lines)
    assert not any("after the solve" in line for line in mapcontrol.join_lines(report(7, has_solved_origin=False)))
    assert mapcontrol.join_transform(report(7), solved=True)[0] == pytest.approx(0.51)
    assert mapcontrol.join_transform(report(7, has_transform=False)) is None
    x, y = mapcontrol.b_to_a((1.0, 2.0, math.pi / 2), 1.0, 0.0)
    assert (x, y) == pytest.approx((1.0, 3.0))


def test_join_can_says_why_not():
    clock = Clock()
    m = mapcontrol.MapControl(lambda _c: None, clock=clock)
    assert "not online" in m.join_can("a", "b", "", online=False)[0].why
    assert "not been heard" in m.join_can("a", "b", "", online=True)[0].why
    m.apply_status(pb.MapStatus(map_id="m", saved_maps=["lab"]))
    assert "fewer than two" in m.join_can("lab", "x", "", online=True)[0].why
    m.apply_status(pb.MapStatus(map_id="m", saved_maps=["lab", "hall", "join-lab-hall"]))
    assert "same map" in m.join_can("lab", "lab", "", online=True)[0].why
    assert "no saved map called 'den'" in m.join_can("lab", "den", "", online=True)[0].why
    preview, join = m.join_can("lab", "hall", "", online=True)
    assert preview.ok and not join.ok and "'join-lab-hall' already" in join.why     # the default name is taken
    preview, join = m.join_can("lab", "hall", "both", online=True)
    assert preview.ok and join.ok and "'both'" in join.why
    m.apply_status(pb.MapStatus(map_id="m", saved_maps=["lab", "hall"], explore_state=pb.EXPLORE_EXPLORING))
    assert "stop the run first" in m.join_can("lab", "hall", "", online=True)[1].why
    m.apply_status(pb.MapStatus(map_id="m", saved_maps=["lab", "hall"], join=pb.MapJoinReport(request_id=5, running=True)))
    assert "being computed" in m.join_can("lab", "hall", "", online=True)[0].why


def test_continue_can_says_why_not():
    m = mapcontrol.MapControl(lambda _c: None, clock=Clock())

    def can(a: str = "lab", name: str = "", known: bool = True, lost: bool = False, online: bool = True) -> mapcontrol.Can:
        return m.continue_can(a, name, online=online, pose_known=known, pose_lost=lost)

    assert "not online" in can(online=False).why and "not been heard" in can().why
    m.apply_status(pb.MapStatus(map_id="m"))
    assert "no saved map to go on with" in can(a="").why
    m.apply_status(pb.MapStatus(map_id="m", saved_maps=["lab"]))                    # one saved map is enough: B is the map being built
    ok = can()
    assert ok.ok and "as 'm'" in ok.why and "'join-lab-m'" in ok.why
    assert "no saved map called 'den'" in can(a="den").why
    assert "LOST" in can(lost=True).why and "not said where it is" in can(known=False).why
    assert "another name" in can(name="lab").why and "another name" in can(name="m").why
    assert can(name="both").ok
    m.apply_status(pb.MapStatus(map_id="m", map_name="lab", saved_maps=["lab"]))
    assert "is the map the robot is on" in can().why
    m.apply_status(pb.MapStatus(map_id="m", map_name="porch", saved_maps=["lab", "porch", "join-lab-porch"]))
    assert "'join-lab-porch' already" in can().why
    m.apply_status(pb.MapStatus(map_id="m", saved_maps=["lab"], map_unverified=True))
    assert "confirm it first" in can().why
    m.apply_status(pb.MapStatus(map_id="m", saved_maps=["lab"], explore_state=pb.EXPLORE_EXPLORING))
    assert "stop the run first" in can().why
    m.apply_status(pb.MapStatus(map_id="m", saved_maps=["lab"], join=pb.MapJoinReport(request_id=5, running=True)))
    assert "being computed" in can().why


# -- the tab ----------------------------------------------------------------------------------------------
@pytest.fixture
def tab(qtbot):
    t = MapTab(description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08))
    qtbot.addWidget(t)
    t.resize(1180, 760)
    t.show()
    t.set_control_context(True, FREE, False)
    t.show_status(idle())
    return t


def idle(**kw) -> pb.MapStatus:
    kw.setdefault("saved_maps", ["lab", "hall"])
    kw.setdefault("explore_state", pb.EXPLORE_IDLE)
    return pb.MapStatus(map_id="m", **kw)


def said(tab) -> str:
    """The join's words as one line (the label wraps them to fit the side panel)."""
    return " ".join(tab.join_text.text().split())


def colour_at(tab, x: float, y: float) -> tuple[int, int, int]:
    img = tab.canvas.grab().toImage()
    p = tab.canvas.to_screen(x, y)
    dpr = img.devicePixelRatio()
    c = img.pixelColor(int(p.x() * dpr), int(p.y() * dpr))
    return c.red(), c.green(), c.blue()


def test_preview_sends_a_dry_run_asks_for_both_grids_and_draws_b_moved_by_the_verdict(tab):
    sent: list[pb.MapCommand] = []
    asked: list[str] = []
    tab.command_requested.connect(sent.append)
    tab.saved_map_requested.connect(asked.append)
    assert (tab.join_a.currentText(), tab.join_b.currentText()) == ("lab", "hall")
    assert tab.join_name.placeholderText() == "join-lab-hall" and tab.preview_button.isEnabled()
    assert not tab.close_preview_button.isVisible()
    tab.preview_button.click()
    cmd = sent[-1]
    assert cmd.kind == pb.MAP_COMMAND_JOIN_MAPS and cmd.dry_run and (cmd.join_a, cmd.join_b) == ("lab", "hall") and not cmd.load_joined
    assert asked == ["lab", "hall"]
    pv = tab.canvas.preview
    assert pv is not None and pv.request_id == cmd.request_id and "computing" in pv.headline()
    assert tab.close_preview_button.isVisible() and not tab.preview_button.isEnabled()
    assert not tab.mark_button.isEnabled() and "close the join's preview" in tab.mark_button.toolTip()
    tab.show_status(idle(join=report(cmd.request_id, running=True, joined=False, has_transform=False, has_solved_origin=False)))
    assert pv.computing() and "computing" in said(tab)
    for m in answer("lab", A_BLOCK) + answer("hall", B_BLOCK, map_id="m2"):
        tab.show_saved_tiles(m)
    assert set(pv.pictures) == {"a", "b"}
    bx, by = mapcontrol.b_to_a(T, 1.75, 0.5)                          # B's wall's middle, in A's frame
    assert colour_at(tab, bx, by)[0] < 120                             # no verdict yet: B is not drawn
    tab.show_status(idle(reply_to=cmd.request_id, reply_kind=pb.MAP_COMMAND_JOIN_MAPS, reply_accepted=True,
                         reply_text="would join 'lab' and 'hall' as 'join-lab-hall': nothing saved", join=report(cmd.request_id)))
    assert pv.transform() == pytest.approx(T, abs=1e-6) and pv.solved() is not None
    assert "would join" in pv.headline() and "B's origin after the solve" in said(tab)
    r, g, b = colour_at(tab, bx, by)
    assert r > 200 and 110 < g < 180 and b < 110, (r, g, b)          # B's wall, orange, where the transform puts it
    r, g, b = colour_at(tab, 0.75, 0.75)
    assert g > 150 and b > 150, (r, g, b)                              # A's wall, grey, where it is
    assert tab.preview_button.isEnabled()
    tab.close_preview_button.click()
    assert tab.canvas.preview is None and not tab.close_preview_button.isVisible() and tab.mark_button.isEnabled()


@pytest.mark.parametrize("follow", [True, False], ids=["follow", "fit"])
def test_closing_the_preview_gives_the_live_view_back_as_it_was(qtbot, tab, follow):
    tab.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(x_m=0.4, y_m=-0.3), state=pb.POSE_TRACKING))
    tab.follow_box.setChecked(follow)
    c = tab.canvas
    if not follow:
        c.scale, c.centre, c.auto_fit = 77.0, (2.5, -1.25), False      # a view the operator chose
    before = (c.scale, c.centre, c.auto_fit, c.follow)
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.preview_button.click()
    for m in answer("lab", A_BLOCK) + answer("hall", B_BLOCK, map_id="m2"):
        tab.show_saved_tiles(m)
    tab.show_status(idle(reply_to=sent[-1].request_id, reply_kind=pb.MAP_COMMAND_JOIN_MAPS, reply_accepted=True,
                         join=report(sent[-1].request_id)))           # the verdict: B placed, the view framed to both
    qtbot.mousePress(c, Qt.MouseButton.LeftButton, pos=QPoint(300, 300))
    qtbot.mouseMove(c, QPoint(340, 320))
    qtbot.mouseMove(c, QPoint(400, 360))
    qtbot.mouseRelease(c, Qt.MouseButton.LeftButton, pos=QPoint(400, 360))
    c.wheelEvent(WheelUp(c.rect().center().toPointF()))                # a pan and a zoom in the preview
    assert (c.scale, c.centre) != before[:2] and not c._preview_fit
    assert tab.follow_box.isChecked() == follow                        # the live view's Follow is not touched
    tab.close_preview_button.click()
    assert (c.scale, c.auto_fit, c.follow) == (before[0], before[2], before[3])
    assert c.centre == pytest.approx((0.4, -0.3) if follow else before[1])
    assert tab.follow_box.isChecked() == follow
    tab.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(x_m=1.0, y_m=0.5), state=pb.POSE_TRACKING))
    assert c.centre == pytest.approx((1.0, 0.5) if follow else before[1])   # following again (or the view kept)


def test_follow_switched_during_a_preview_is_taken_up_when_it_closes(tab):
    tab.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(x_m=0.4, y_m=-0.3), state=pb.POSE_TRACKING))
    tab.preview_button.click()
    tab.follow_box.setChecked(True)
    assert not tab.canvas.follow                                       # the preview is not followed
    tab.close_preview_button.click()
    assert tab.canvas.follow and tab.canvas.centre == pytest.approx((0.4, -0.3))


class WheelUp:
    """Enough of a QWheelEvent for MapCanvas.wheelEvent: one notch up at `at`."""

    def __init__(self, at) -> None:
        self._at = at

    def angleDelta(self) -> QPoint:
        return QPoint(0, 120)

    def position(self):
        return self._at


def test_a_refused_preview_says_the_robots_words(tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.preview_button.click()
    cmd = sent[-1]
    tab.show_status(idle(reply_to=cmd.request_id, reply_kind=pb.MAP_COMMAND_JOIN_MAPS, reply_accepted=False,
                         reply_refusal=pb.REFUSAL_BUSY, reply_text="another join is being computed"))
    pv = tab.canvas.preview
    assert pv.refused() and pv.headline().endswith("REFUSED: another join is being computed")
    assert "join refused: another join" in said(tab)
    # refused after it was computed: the report and the words
    tab.preview_button.click()
    cmd = sent[-1]
    tab.show_status(idle(reply_to=cmd.request_id, reply_kind=pb.MAP_COMMAND_JOIN_MAPS, reply_accepted=False,
                         reply_refusal=pb.REFUSAL_JOIN_REFUSED, reply_text="too few matches agree (3 of 9)",
                         join=report(cmd.request_id, joined=False, has_solved_origin=False)))
    pv = tab.canvas.preview
    assert "REFUSED: too few matches agree (3 of 9)" in pv.headline() and pv.transform() is not None
    assert "REFUSED" in said(tab) and "refused: too few matches agree" in said(tab)


def test_an_old_mapper_gets_the_verdict_and_words_for_the_missing_picture(tab):
    tab.preview_button.click()
    for m in answer("lab", A_BLOCK, saved=False):                       # the live map, not the saved one
        tab.show_saved_tiles(m)
    assert tab.canvas.preview.pictures == {} and tab.canvas.preview.note == OLD_MAPPER_TEXT
    assert "does not send a saved map's grid" in said(tab)


def test_join_and_join_and_load_send_the_name_and_a_taken_name_is_refused_here(tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.show_status(idle(saved_maps=["lab", "hall", "join-lab-hall"]))
    assert not tab.join_button.isEnabled() and "already" in tab.join_button.toolTip()
    tab.join_name.setText("both")
    assert tab.join_button.isEnabled() and tab.join_load_button.isEnabled()
    tab.join_button.click()
    cmd = sent[-1]
    assert cmd.kind == pb.MAP_COMMAND_JOIN_MAPS and cmd.name == "both" and not cmd.dry_run and not cmd.load_joined
    assert not tab.join_button.isEnabled()                              # waiting for the answer
    tab.show_status(idle(saved_maps=["lab", "hall", "join-lab-hall", "both"], reply_to=cmd.request_id,
                         reply_kind=pb.MAP_COMMAND_JOIN_MAPS, reply_accepted=True, reply_text="joined",
                         join=report(cmd.request_id, dry_run=False, result_name="both")))
    assert "joined, saved as 'both'" in said(tab)
    tab.preview_button.click()
    assert tab.canvas.preview is not None
    tab.show_status(idle(saved_maps=["lab", "hall", "join-lab-hall", "both"], reply_to=sent[-1].request_id,
                         reply_kind=pb.MAP_COMMAND_JOIN_MAPS, reply_accepted=True, join=report(sent[-1].request_id)))
    tab.join_name.setText("both 2")
    tab.join_load_button.click()
    assert sent[-1].load_joined and sent[-1].name == "both 2" and not sent[-1].dry_run
    assert tab.canvas.preview is None                                    # the joined map comes up as the live one


def test_the_join_is_off_while_a_run_is_on(tab):
    tab.show_status(idle(explore_state=pb.EXPLORE_EXPLORING))
    assert not tab.preview_button.isEnabled() and "stop the run first" in tab.preview_button.toolTip()
    tab.show_status(idle(saved_maps=["lab"]))
    assert "fewer than two" in tab.preview_button.toolTip()


def placed_at(tab, **kw) -> None:
    tab.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(x_m=1.0, y_m=0.5), state=pb.POSE_TRACKING, **kw))


def test_continue_a_from_here_sends_a_and_the_name_and_says_where_the_robot_is(tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    tab.show_status(idle(saved_maps=["lab"]))
    assert not tab.continue_button.isEnabled() and "not said where it is" in tab.continue_button.toolTip()
    placed_at(tab)
    tab.show_status(idle(saved_maps=["lab"]))
    assert tab.continue_button.isEnabled() and not tab.join_button.isEnabled()      # one saved map: nothing to join it with but this one
    tab.join_name.setText("both")
    tab.continue_button.click()
    cmd = sent[-1]
    assert (cmd.kind, cmd.join_a, cmd.join_b, cmd.name) == (pb.MAP_COMMAND_JOIN_AND_CONTINUE, "lab", "", "both")
    assert not cmd.dry_run and not cmd.has_align
    assert not tab.continue_button.isEnabled()                                      # waiting for the answer
    tab.show_status(idle(saved_maps=["lab", "m", "both"], reply_to=cmd.request_id, reply_kind=cmd.kind, reply_accepted=True, join=report(
        cmd.request_id, dry_run=False, map_b="m", result_name="both", continue_here=True, continued=True, has_carried_pose=True,
        carried_x_m=1.25, carried_y_m=-0.4)))
    assert "x +1.250 m, y -0.400 m" in said(tab) and "continuing: the mapper restarts on it" in said(tab)
    assert not tab.continue_button.isEnabled() and "restarting" in tab.continue_button.toolTip()


def test_continue_takes_a_placement_only_of_a_and_the_map_the_robot_is_on(tab):
    sent: list[pb.MapCommand] = []
    tab.command_requested.connect(sent.append)
    placed_at(tab)
    for here, taken in (("hall", True), ("", False)):          # hall is the map the robot is on; then it is on a map with no name
        tab.show_status(idle(map_name=here))
        tab.preview_button.click()
        tab.show_status(idle(map_name=here, reply_to=sent[-1].request_id, reply_kind=pb.MAP_COMMAND_JOIN_MAPS, reply_accepted=True,
                             join=report(sent[-1].request_id)))
        tab.canvas.preview.placed = (0.4, 0.3, 0.5)
        tab.show_status(idle(map_name=here))
        assert tab.continue_button.isEnabled() != taken        # (not checked yet: the same rule as Join's)
        if taken:
            assert "Check it first" in tab.continue_button.toolTip()
            tab.canvas.preview.check_sent(77)
            tab.show_status(idle(map_name=here, join=report(77, has_align=True, align_x_m=0.4, align_y_m=0.3, align_heading_rad=0.5)))
        tab.continue_button.click()
        assert sent[-1].kind == pb.MAP_COMMAND_JOIN_AND_CONTINUE and sent[-1].has_align == taken
        assert tab.canvas.preview is None
        tab.show_status(idle(map_name=here, reply_to=sent[-1].request_id, reply_kind=sent[-1].kind, reply_accepted=False,
                             reply_refusal=pb.REFUSAL_JOIN_REFUSED, reply_text="too few matches"))
        assert "too few matches" in said(tab)


# -- in the window, against the fake mapper ----------------------------------------------------------------
@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


@pytest.fixture
def rig(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    mapper = FakeMapper(wire.bus(), wire.description, speed=4.0).start()
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    qtbot.waitUntil(lambda: win._state is not None and win.tabs.indexOf(win.map_tab) >= 0, timeout=10000)
    win.tabs.setCurrentWidget(win.map_tab)
    qtbot.waitUntil(lambda: win.map_tab.explore_button.isEnabled(), timeout=10000)
    yield win, mapper
    win.shutdown()
    mapper.close()
    win.deleteLater()


def test_preview_from_the_window_against_the_fake_mapper(qtbot, rig):
    win, mapper = rig
    t = win.map_tab
    t.explore_button.click()
    qtbot.waitUntil(lambda: t.model.revision > 0 and t.stop_button.isEnabled(), timeout=10000)
    t.stop_button.click()
    qtbot.waitUntil(lambda: t.control.status.explore_state == pb.EXPLORE_ENDED, timeout=8000)
    for name in ("lab", "hall"):
        t.map_name.setText(name)
        qtbot.waitUntil(lambda: t.save_button.isEnabled(), timeout=5000)
        t.save_button.click()
        qtbot.waitUntil(lambda name=name: name in t.control.status.saved_maps, timeout=5000)
    qtbot.waitUntil(lambda: t.preview_button.isEnabled(), timeout=5000)
    t.join_a.setCurrentText("lab")
    t.join_b.setCurrentText("hall")
    t.preview_button.click()
    pv = t.canvas.preview
    qtbot.waitUntil(lambda: pv.transform() is not None and set(pv.pictures) == {"a", "b"}, timeout=10000)
    assert pv.solved() is not None and "would join" in pv.headline()
    assert {"lab", "hall"} <= set(mapper.saved_map_requests)
    assert "join-lab-hall" not in t.control.status.saved_maps            # a dry run saves nothing
    t.close_preview_button.click()
    # a mapper from before saved maps were served answers with the map it is on: the console says so
    mapper.serves_saved_maps = False
    qtbot.waitUntil(lambda: t.preview_button.isEnabled(), timeout=5000)
    t.preview_button.click()
    pv = t.canvas.preview
    qtbot.waitUntil(lambda: pv.note == OLD_MAPPER_TEXT and pv.transform() is not None, timeout=10000)
    assert pv.pictures == {}


def test_join_and_load_from_the_window_brings_the_joined_map_up(qtbot, rig):
    win, mapper = rig
    t = win.map_tab
    for name in ("lab", "hall"):
        t.map_name.setText(name)
        qtbot.waitUntil(lambda: t.save_button.isEnabled(), timeout=5000)
        t.save_button.click()
        qtbot.waitUntil(lambda name=name: name in t.control.status.saved_maps, timeout=5000)
    t.join_a.setCurrentText("lab")
    t.join_b.setCurrentText("hall")
    mapper.restart_s = 3.0                                               # silent meanwhile, as the rover's mapper is
    qtbot.waitUntil(lambda: t.join_load_button.isEnabled(), timeout=5000)
    t.join_load_button.click()
    qtbot.waitUntil(lambda: t.control.status.map_name == "join-lab-hall" and not t.control.restarting, timeout=10000)
    assert {"lab", "hall", "join-lab-hall"} <= set(t.control.status.saved_maps)
    qtbot.waitUntil(lambda: t.model.map_id == t.control.status.map_id, timeout=10000)      # and it is the map drawn


def test_continue_from_the_window_goes_on_with_the_joined_map(qtbot, rig):
    win, mapper = rig
    t = win.map_tab
    t.map_name.setText("lab")
    qtbot.waitUntil(lambda: t.save_button.isEnabled(), timeout=5000)
    t.save_button.click()
    qtbot.waitUntil(lambda: "lab" in t.control.status.saved_maps, timeout=5000)
    qtbot.waitUntil(lambda: "is the map the robot is on" in t.continue_button.toolTip(), timeout=5000)
    mapper.restart_s = 3.0                                               # silent meanwhile, as the rover's mapper is
    t.new_map_button.click()
    qtbot.waitUntil(lambda: t.control.status.map_name == "" and t.continue_button.isEnabled(), timeout=10000)
    here = t.control.status.map_id
    t.continue_button.click()
    qtbot.waitUntil(lambda: t.control.status.map_name == f"join-lab-{here}" and not t.control.restarting, timeout=10000)
    assert {"lab", here} <= set(t.control.status.saved_maps) and not t.control.status.map_unverified
    qtbot.waitUntil(lambda: t.model.map_id == t.control.status.map_id, timeout=10000)      # and it is the map drawn
