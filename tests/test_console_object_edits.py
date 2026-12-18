"""The Map tab's edits of the labelled objects (robo-control#99): select (click, Ctrl+click, Shift+drag), the right-click menu,
combine, separate and undo as `ObjectEdit`s, the acks, the edits list, the backlog line, the operator's marks, and the archive of the
log. A fake labeller answers on the tab's own signals and, in one test, over a real bus; one test drives the real `Labeller` with a
stored history. Offscreen. Screenshots go to build/console-shots/object-edits-*.png."""
from __future__ import annotations

import json
import os
from pathlib import Path

import pytest
from PyQt6.QtCore import QEvent, QPoint, QPointF, Qt
from PyQt6.QtGui import QContextMenuEvent, QImage, QMouseEvent, QPainter
from PyQt6.QtWidgets import QApplication

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.console import objectedits, theme
from robo.console.settings import Settings
from robo.console.tabs.map import MapTab
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_pad import FakePadBackend
from robo.testing.slam_fake import MAP_ID
from robo.testing.wire import Wire
from tests.test_console_frontiers import SHOTS, T0, make_tab, run  # noqa: F401  (run is a fixture)

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(120)
K = pb.ObjectEditKind
Mod = Qt.KeyboardModifier


def obj(i, label, x, y, kfs=(), size=(0.4, 0.4)):
    return pb.MapObject(id=i, label=label, confidence=0.8, x_m=x, y_m=y, size_x_m=size[0], size_y_m=size[1], height_m=0.3,
                        keyframe_ids=list(kfs), first_seen_ns=T0, last_seen_ns=T0)


def objects_msg(objs, revision, waiting=0, named=0):
    return pb.MapObjects(map_id=MAP_ID, revision=revision, objects=objs, stamp_clock=pb.TIME_BASE_UTC,
                         keyframes_waiting=waiting, keyframes_named=named)


class FakeLabeller:
    """What the labeller does with an edit, with none of its work: it answers on the tab's signals the way the service does (the
    new objects, then the ack, then the log)."""

    def __init__(self, tab: MapTab, objs) -> None:
        self.tab = tab
        self.objs = {o.id: o for o in objs}
        self.revision = 10**6
        self.records: list[pb.ObjectEditRecord] = []
        self.before: dict[int, dict] = {}
        self.seen: list[pb.ObjectEdit] = []
        self.hold = False                    # True: do not answer (the test answers by hand)
        self.refuse: tuple[int, str] | None = None
        tab.edit_requested.connect(self.receive)
        self.publish()

    def publish(self) -> None:
        self.revision += 1
        self.tab.show_objects(objects_msg(list(self.objs.values()), self.revision))

    def receive(self, msg: pb.ObjectEdit) -> None:
        self.seen.append(msg)
        if not self.hold:
            self.answer(msg)

    def answer(self, msg: pb.ObjectEdit) -> None:
        ack = pb.ObjectEditAck(map_id=msg.map_id, sender=msg.sender, edit_id=msg.edit_id)
        if self.refuse is not None:
            ack.refusal, ack.detail = self.refuse
            self.tab.show_edit_ack(ack)
            return
        rec = pb.ObjectEditRecord(sender=msg.sender, edit_id=msg.edit_id, kind=msg.kind, object_ids=msg.object_ids,
                                  keyframe_ids=msg.keyframe_ids, undo_edit_id=msg.undo_edit_id, time_ns=T0 + len(self.records) * 10**9)
        self.before[msg.edit_id] = dict(self.objs)
        if msg.kind == K.OBJECT_EDIT_COMBINE:
            parts = [self.objs[i] for i in msg.object_ids]
            keep = min(parts, key=lambda o: o.id)
            for o in parts:
                if o is not keep:
                    del self.objs[o.id]
            keep.keyframe_ids[:] = sorted({k for o in parts for k in o.keyframe_ids})
            keep.operator_edited = True
            keep.merged_from[:] = [o.id for o in parts if o is not keep]
            ack.detail, rec.result_ids[:] = "combined", [keep.id]
        elif msg.kind == K.OBJECT_EDIT_SEPARATE:
            o = self.objs[msg.object_ids[0]]
            new = pb.MapObject()
            new.CopyFrom(o)
            new.id = max(self.objs) + 1
            new.keyframe_ids[:] = list(msg.keyframe_ids)
            new.operator_edited = True
            o.keyframe_ids[:] = [k for k in o.keyframe_ids if k not in set(msg.keyframe_ids)]
            self.objs[new.id] = new
            ack.detail, rec.result_ids[:] = "separated", [o.id, new.id]
        else:
            target = next(r for r in self.records if r.edit_id == msg.undo_edit_id)
            target.undone = True
            self.objs = dict(self.before[target.edit_id])
            ack.detail = "undone"
        ack.accepted = True
        self.records.append(rec)
        self.publish()
        self.tab.show_edit_ack(ack)
        self.tab.show_edit_log(pb.ObjectEditLog(map_id=MAP_ID, edits=self.records))


def screen(tab: MapTab, x: float, y: float) -> QPointF:
    return tab.canvas.to_screen(x, y)


def mouse(kind, w, p: QPointF, mods=Mod.NoModifier, button=Qt.MouseButton.LeftButton):
    held = button if kind != QEvent.Type.MouseButtonRelease else Qt.MouseButton.NoButton
    return QMouseEvent(kind, p, w.mapToGlobal(p), button, held, mods)


def click(tab: MapTab, x, y, mods=Mod.NoModifier) -> None:
    c, p = tab.canvas, screen(tab, x, y)
    c.mousePressEvent(mouse(QEvent.Type.MouseButtonPress, c, p, mods))
    c.mouseReleaseEvent(mouse(QEvent.Type.MouseButtonRelease, c, p, mods))


def band(tab: MapTab, a: QPointF, b: QPointF, mods=Mod.ShiftModifier) -> None:
    c = tab.canvas
    c.mousePressEvent(mouse(QEvent.Type.MouseButtonPress, c, a, mods))
    c.mouseMoveEvent(mouse(QEvent.Type.MouseMove, c, b, mods))
    c.mouseReleaseEvent(mouse(QEvent.Type.MouseButtonRelease, c, b, mods))


def right_click(tab: MapTab, x, y) -> None:
    c, p = tab.canvas, screen(tab, x, y).toPoint()
    c.contextMenuEvent(QContextMenuEvent(QContextMenuEvent.Reason.Mouse, p, c.mapToGlobal(p)))


@pytest.fixture
def room(qtbot, run):
    """A tab with five objects far enough apart to click one by one, the fake labeller behind it."""
    tab = make_tab(qtbot, (1220, 760), run, keyframe_mirror="")
    c = tab.canvas
    c.auto_fit, c.scale, c.centre = False, 90.0, (0.0, 0.0)
    kfs = sorted(tab.model.keyframes)
    objs = [obj(1, "chair", -1.5, 0.5, kfs[:3]), obj(2, "chair", -0.5, 0.5, kfs[3:5]), obj(3, "bin", 0.5, 0.5, kfs[1:2]),
            obj(4, "desk", 1.5, 0.5, kfs[:1]), obj(5, "box", 0.5, -0.8, kfs[2:4])]
    lab = FakeLabeller(tab, objs)
    tab.edits.set_map(MAP_ID)
    return tab, lab


# -- selecting ---------------------------------------------------------------------------------------------
def test_click_ctrl_click_and_rubber_band_select(room):
    tab, _ = room
    c = tab.canvas
    click(tab, -1.5, 0.5)
    assert c.selection == {1} and c.selected == 1
    click(tab, -0.5, 0.5, Mod.ControlModifier)
    assert c.selection == {1, 2} and c.selected == 2
    click(tab, -1.5, 0.5, Mod.ControlModifier)                       # Ctrl+click on a selected one takes it out
    assert c.selection == {2}
    click(tab, 1.5, 0.5)                                            # a plain click replaces the selection
    assert c.selection == {4}
    click(tab, 3.0, 3.0)                                            # on nothing: nothing selected
    assert c.selection == set() and c.selected == 0
    band(tab, screen(tab, -2.0, 0.0), screen(tab, 1.0, 1.0))        # Shift+drag: the objects inside
    assert c.selection == {1, 2, 3}
    assert "3 selected" in tab.info_text.text()
    band(tab, screen(tab, 1.0, -1.2), screen(tab, 0.0, -0.4), Mod.ShiftModifier | Mod.ControlModifier)   # with Ctrl: added
    assert c.selection == {1, 2, 3, 5}
    before = tuple(c.centre)
    c.mousePressEvent(mouse(QEvent.Type.MouseButtonPress, c, QPointF(400, 400)))             # a plain drag still pans
    c.mouseMoveEvent(mouse(QEvent.Type.MouseMove, c, QPointF(460, 400)))
    c.mouseReleaseEvent(mouse(QEvent.Type.MouseButtonRelease, c, QPointF(460, 400)))
    assert tuple(c.centre) != before and c.selection == {1, 2, 3, 5}


def test_selected_objects_are_drawn_apart_from_the_rest(room):
    tab, _ = room
    c = tab.canvas

    def ring_pixels() -> int:
        img = c.grab().toImage().convertToFormat(QImage.Format.Format_RGB32)
        n = 0
        for y in range(0, img.height(), 2):
            for x in range(0, img.width(), 2):
                px = img.pixelColor(x, y)
                if px.blue() > 200 and px.green() > 150 and px.red() < 90:
                    n += 1
        return n
    none = ring_pixels()
    band(tab, screen(tab, -2.0, 0.0), screen(tab, 1.0, 1.0))
    assert ring_pixels() > none + 40


# -- the menu and the three edits ----------------------------------------------------------------------------
def test_right_click_on_a_selection_offers_combine_and_the_edit_goes_out_disabled_until_answered(room):
    tab, lab = room
    lab.hold = True
    band(tab, screen(tab, -2.0, 0.0), screen(tab, 0.0, 1.0))
    right_click(tab, -0.5, 0.5)
    assert [a.text() for a in tab.context_menu.actions()] == ["Combine 2 objects", "Undo last edit"]
    assert tab.combine_action.isEnabled() and not tab.undo_action.isEnabled()
    tab.combine_action.trigger()
    msg = lab.seen[-1]
    assert (msg.kind, list(msg.object_ids), msg.map_id) == (K.OBJECT_EDIT_COMBINE, [1, 2], MAP_ID) and msg.edit_id
    assert msg.sender == "console"
    assert not tab.combine_action.isEnabled() and not tab.undo_action.isEnabled() and not tab.separate_action.isEnabled()
    assert "waiting for the labeller" in tab.info_text.text()
    assert len(tab.model.objects) == 5                               # the console changed nothing itself
    lab.answer(msg)
    assert len(tab.model.objects) == 4 and tab.model.objects[1].operator_edited
    assert "combine: combined" in tab.info_text.text()
    assert tab.undo_action.isEnabled() and tab.undo_action.shortcut().toString() == "Ctrl+Z"
    assert tab.canvas.selection == {1}                               # the object that is gone left the selection


def test_a_single_object_offers_separate_and_a_right_click_outside_the_selection_selects_it(room):
    tab, _ = room
    click(tab, -1.5, 0.5)
    click(tab, -0.5, 0.5, Mod.ControlModifier)
    right_click(tab, 0.5, 0.5)                                       # on a third object: the selection becomes that one
    assert tab.canvas.selection == {3}
    assert [a.text() for a in tab.context_menu.actions()] == ["Separate...", "Undo last edit"]
    assert not tab.separate_action.isEnabled()                       # one picture only: nothing to separate
    right_click(tab, -1.5, 0.5)
    assert tab.separate_action.isEnabled()


def test_separate_dialog_shows_the_keyframes_and_sends_the_ticked_ones(qtbot, room):
    tab, lab = room
    click(tab, -1.5, 0.5)
    tab.separate_action.trigger()
    dlg = tab.separate_dialog
    qtbot.addWidget(dlg)
    assert sorted(dlg.boxes) == sorted(tab.model.objects[1].keyframe_ids) and len(dlg.boxes) == 3
    text = " ".join(b.text() for b in dlg.boxes.values())
    assert "station" in text and "bearing" in text                   # said in words whatever happens to the pictures
    ok = dlg.buttons.button(dlg.buttons.StandardButton.Ok)
    assert not ok.isEnabled()
    for b in dlg.boxes.values():
        b.setChecked(True)
    assert not ok.isEnabled()                                        # all of them leaves nothing behind
    first = sorted(dlg.boxes)[0]
    dlg.boxes[sorted(dlg.boxes)[1]].setChecked(False)
    assert ok.isEnabled() and len(dlg.picked()) == 2
    dlg.accept()
    msg = lab.seen[-1]
    assert msg.kind == K.OBJECT_EDIT_SEPARATE and list(msg.object_ids) == [1] and first in msg.keyframe_ids
    assert len(tab.model.objects) == 6 and "separate: separated" in tab.info_text.text()


def test_a_keyframe_the_console_never_received_is_named_not_pictured(qtbot, room):
    tab, _ = room
    tab.model.objects[2].keyframe_ids.extend([9001])
    dlg = objectedits.SeparateDialog(tab.model.objects[2], tab.model, tab.images, tab._ref)
    qtbot.addWidget(dlg)
    assert any("9001 (not received)" in b.text() for b in dlg.boxes.values())
    assert "cannot be shown" in dlg.note.text()


def test_undo_by_menu_shortcut_and_the_list(room):
    tab, lab = room
    band(tab, screen(tab, -2.0, 0.0), screen(tab, 0.0, 1.0))
    tab.combine_action.trigger()                                     # edit 1
    click(tab, 1.5, 0.5)
    click(tab, 0.5, 0.5, Mod.ControlModifier)
    tab.combine_action.trigger()                                     # edit 2
    assert len(tab.model.objects) == 3
    log = tab.edits.log
    assert [r.undone for r in log.edits] == [False, False]
    assert set(tab.edits_panel.buttons) == {r.edit_id for r in log.edits}      # "Undo" on each in force
    assert all("<s>" not in lab_.text() for lab_ in tab.edits_panel.labels)
    tab.undo_action.trigger()                                        # the newest in force: edit 2
    assert len(tab.model.objects) == 4 and lab.seen[-1].undo_edit_id == log.edits[1].edit_id
    assert [r.undone for r in tab.edits.log.edits] == [False, True, False]     # the undo is a record too
    assert [("<s>" in lab_.text()) for lab_ in tab.edits_panel.labels] == [False, True, False]
    first = tab.edits.log.edits[0].edit_id
    assert set(tab.edits_panel.buttons) == {first}                   # an undone edit and an undo have no Undo
    tab.edits_panel.buttons[first].click()                           # undo edit 1 from the list
    assert len(tab.model.objects) == 5 and lab.seen[-1].undo_edit_id == first
    assert not tab.undo_action.isEnabled()


def test_a_refusal_is_said_in_words_and_busy_is_tried_once_more(room):
    tab, lab = room
    band(tab, screen(tab, -2.0, 0.0), screen(tab, 0.0, 1.0))
    lab.refuse = (pb.OBJECT_EDIT_REFUSAL_BAD_REQUEST, "objects 1 and 2 were separated by an edit in force")
    tab.combine_action.trigger()
    assert "refused: objects 1 and 2 were separated" in tab.info_text.text()
    assert tab.combine_action.isEnabled() and len(tab.model.objects) == 5
    lab.refuse = (pb.OBJECT_EDIT_REFUSAL_BUSY, "")
    n = len(lab.seen)
    tab.combine_action.trigger()
    assert len(lab.seen) == n + 2 and lab.seen[-1].edit_id == lab.seen[-2].edit_id     # the same edit, sent again once
    assert "refused" in tab.info_text.text() and "busy" in tab.info_text.text()
    assert tab.combine_action.isEnabled()                                                  # and then it is the operator's turn


def test_an_edit_nobody_answers_is_given_up(room, qtbot):
    tab, lab = room
    lab.hold = True
    band(tab, screen(tab, -2.0, 0.0), screen(tab, 0.0, 1.0))
    tab.combine_action.trigger()
    assert not tab.combine_action.isEnabled()
    tab.edits._gave_up()
    assert tab.combine_action.isEnabled() and "no answer" in tab.info_text.text()


def test_an_ack_for_another_consoles_edit_is_ignored(room):
    tab, lab = room
    lab.hold = True
    band(tab, screen(tab, -2.0, 0.0), screen(tab, 0.0, 1.0))
    tab.combine_action.trigger()
    msg = lab.seen[-1]
    tab.show_edit_ack(pb.ObjectEditAck(map_id=MAP_ID, sender="console someone else", edit_id=msg.edit_id, accepted=True, detail="combined"))
    assert tab.edits.waiting
    tab.show_edit_ack(pb.ObjectEditAck(map_id=MAP_ID, sender=msg.sender, edit_id=msg.edit_id + 1, accepted=True, detail="combined"))
    assert tab.edits.waiting


# -- the labeller's own splits -------------------------------------------------------------------------------
def split_log(undone=False, edits=()):
    return pb.ObjectEditLog(map_id=MAP_ID, edits=edits, splits=[
        pb.ObjectSplitRecord(split_id=3, time_ns=T0 + 10**9, object_ids=[1] if undone else [1, 2], keyframe_ids=[41], undone=undone)])


def test_an_automatic_split_is_listed_with_its_own_undo(room):
    tab, lab = room
    lab.hold = True
    early = pb.ObjectEditRecord(sender="console a", edit_id=5, kind=K.OBJECT_EDIT_COMBINE, object_ids=[4, 5], time_ns=T0)
    late = pb.ObjectEditRecord(sender="console a", edit_id=6, kind=K.OBJECT_EDIT_COMBINE, object_ids=[6, 7], time_ns=T0 + 2 * 10**9)
    tab.show_edit_log(split_log(edits=[early, late]))
    panel = tab.edits_panel
    assert [("automatic split" in x.text(), "#4, #5" in x.text()) for x in panel.labels] == [(False, True), (True, False), (False, False)]
    assert "labeller: automatic split into #1, #2 (both in keyframe 41)" in panel.labels[1].text()
    assert set(panel.buttons) == {5, 6} and set(panel.split_buttons) == {3}
    panel.split_buttons[3].click()
    msg = lab.seen[-1]
    assert (msg.kind, msg.undo_split_id, msg.undo_edit_id, msg.map_id) == (K.OBJECT_EDIT_UNDO_SPLIT, 3, 0, MAP_ID) and msg.edit_id
    assert "undo of the split sent, waiting for the labeller" in tab.info_text.text()
    assert not panel.split_buttons[3].isEnabled() and not panel.buttons[5].isEnabled()       # none while one is out
    tab.show_edit_ack(pb.ObjectEditAck(map_id=MAP_ID, sender=msg.sender, edit_id=msg.edit_id, accepted=True, detail="the split is undone"))
    mine = pb.ObjectEditRecord(sender=msg.sender, edit_id=msg.edit_id, kind=msg.kind, object_ids=[1, 2], undo_split_id=3, time_ns=T0 + 3 * 10**9)
    tab.show_edit_log(split_log(undone=True, edits=[early, late, mine]))
    assert not panel.split_buttons and "<s>" in panel.labels[1].text() and "undo of the automatic split of #1, #2" in panel.labels[3].text()
    assert set(panel.buttons) == {5, 6, msg.edit_id}                  # that undo is an edit: it has an Undo, and Ctrl+Z takes it back
    tab.undo_action.trigger()
    assert (lab.seen[-1].kind, lab.seen[-1].undo_edit_id) == (K.OBJECT_EDIT_UNDO, msg.edit_id)


def test_undo_last_edit_is_never_an_automatic_split_and_a_refusal_is_said(room):
    tab, lab = room
    tab.show_edit_log(split_log())
    assert not tab.undo_action.isEnabled() and not tab.edits_panel.empty.isVisibleTo(tab.edits_panel)
    lab.refuse = (pb.OBJECT_EDIT_REFUSAL_UNKNOWN_EDIT, "no such automatic split in force")
    tab.edits_panel.split_buttons[3].click()
    assert "undo of the split refused: no such automatic split in force" in tab.info_text.text()
    assert tab.edits_panel.split_buttons[3].isEnabled()


def test_the_real_labellers_split_is_undone_from_the_list(qtbot, run, tmp_path):
    from tests.test_labeller_edits import labeller_with_split
    lab, rb = labeller_with_split(tmp_path)
    tab = make_tab(qtbot, (1220, 760), run, keyframe_mirror="")
    handlers = {"map/objects": tab.show_objects, "map/object_edit_ack": tab.show_edit_ack, "map/object_edits": tab.show_edit_log}

    def feed_back() -> None:
        for key, msg in lab.bus.published:
            handlers[key.split("robot/rover/")[-1]](msg)
        lab.bus.published.clear()

    def to_labeller(msg: pb.ObjectEdit) -> None:
        lab._handle_edit("rover", msg)
        feed_back()
    tab.edit_requested.connect(to_labeller)
    feed_back()
    assert set(tab.model.objects) == {1, 3}
    tab.edits_panel.split_buttons[1].click()
    assert set(tab.model.objects) == {1} and tab.model.objects[1].operator_edited
    assert "undo of the split: the split is undone" in tab.info_text.text()
    tab.undo_action.trigger()
    assert set(tab.model.objects) == {1, 3} and set(tab.edits_panel.split_buttons) == {1}


def test_the_fake_rooms_labeller_has_a_split_to_undo(qtbot, run):
    """What `make console-fake ARGS=--slam` shows: the two bins the fake labeller split, the undo, and the undo of that."""
    from robo.testing.slam_fake import SPLIT, FakeLabeller
    from tests.test_labeller_edits import FakeBus
    tab = make_tab(qtbot, (1220, 760), run, keyframe_mirror="")
    bus = FakeBus()
    fake = FakeLabeller(bus, "rover")
    handlers = {"map/objects": tab.show_objects, "map/object_edit_ack": tab.show_edit_ack, "map/object_edits": tab.show_edit_log}

    def feed_back(msg=None) -> None:
        if msg is not None:
            fake._on_edit("", msg)
        for key, m in bus.published:
            handlers[key.split("robot/rover/")[-1]](m)
        bus.published.clear()
    tab.edit_requested.connect(feed_back)
    fake.publish(next(m for _, m, _ in reversed(run) if isinstance(m, pb.MapObjects)))
    feed_back()
    n = len(tab.model.objects)
    assert set(SPLIT) <= set(tab.model.objects)
    assert tab.canvas.object_counts() == (n - 1, n)                   # and one object it does not stand by: a faint dot
    tab.edits_panel.split_buttons[1].click()
    assert len(tab.model.objects) == n - 1 and tab.model.objects[SPLIT[0]].merged_from == [SPLIT[1]]
    tab.undo_action.trigger()
    assert len(tab.model.objects) == n and set(tab.edits_panel.split_buttons) == {1}
    tab.canvas.set_selection({1, 3})
    tab.combine_action.trigger()
    assert "combine refused" in tab.info_text.text()


# -- what the objects and the status line say ----------------------------------------------------------------
def test_the_backlog_shows_while_there_is_one_and_is_hidden_at_zero(room):
    tab, lab = room
    assert "labelling" not in tab.info_text.text()
    tab.show_objects(objects_msg(list(lab.objs.values()), lab.revision + 1, waiting=17, named=9))
    assert "labelling: 17 waiting, 9 named" in tab.info_text.text()
    tab.show_objects(objects_msg(list(lab.objs.values()), lab.revision + 2))
    assert "labelling" not in tab.info_text.text()


def test_an_operator_made_object_says_so_in_the_details_and_the_hover(room):
    tab, lab = room
    band(tab, screen(tab, -2.0, 0.0), screen(tab, 0.0, 1.0))
    tab.combine_action.trigger()
    click(tab, -1.5, 0.5)
    assert "made or changed by an operator (combined from #2)" in " ".join(tab.selected_text.text().split())   # the text is wrapped
    tab.canvas.hovered = 1
    tab._refresh_peek()
    assert "operator-edited, combined from #2" in tab.peek.note


def test_a_new_map_forgets_the_edits_of_the_last(room):
    tab, lab = room
    band(tab, screen(tab, -2.0, 0.0), screen(tab, 0.0, 1.0))
    tab.combine_action.trigger()
    assert tab.edits.log is not None
    tab.show_objects(pb.MapObjects(map_id="another-map", revision=1, stamp_clock=pb.TIME_BASE_UTC))
    assert tab.edits.log is None and tab.canvas.selection == set() and not tab.edits_panel.buttons


# -- in the window, over a bus ----------------------------------------------------------------------------------
@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


def test_an_edit_goes_over_the_bus_to_a_labeller_and_its_ack_comes_back(qtbot, wire, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings("rover", tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    qtbot.waitUntil(lambda: win._state is not None, timeout=8000)
    try:
        rid = wire.description.id
        got: list[pb.ObjectEdit] = []

        def labeller(_key, msg):                      # the labeller's end: take the edit, answer it, publish the log
            got.append(msg)
            wire.adapter_bus.publish(busmod.map_object_edit_ack_key(rid), pb.ObjectEditAck(
                map_id=msg.map_id, sender=msg.sender, edit_id=msg.edit_id, accepted=True, detail="combined"))
            wire.adapter_bus.publish(busmod.robot_key(rid, "map/object_edits"), pb.ObjectEditLog(
                map_id=msg.map_id, edits=[pb.ObjectEditRecord(sender=msg.sender, edit_id=msg.edit_id, kind=msg.kind,
                                                              object_ids=msg.object_ids, time_ns=T0)]))
        wire.adapter_bus.subscribe(busmod.map_object_edit_key(rid), labeller)
        edit_menu = next(a.menu() for a in win.menuBar().actions() if a.text() == "&Edit")
        assert [a.text() for a in edit_menu.actions()] == ["Combine objects", "Separate...", "Undo last edit"]
        tab = win.map_tab
        objs = [obj(1, "chair", -1.0, 0.0), obj(2, "chair", 0.0, 0.0)]
        tab.show_objects(objects_msg(objs, 10**6))
        tab.canvas.set_selection({1, 2})
        assert tab.edits.sender == "console test console"
        tab.combine_action.trigger()
        qtbot.waitUntil(lambda: bool(got) and not tab.edits.waiting, timeout=8000)
        assert got[0].kind == K.OBJECT_EDIT_COMBINE and list(got[0].object_ids) == [1, 2]
        assert "combine: combined" in tab.info_text.text()
        qtbot.waitUntil(lambda: tab.edits.log is not None and len(tab.edits.log.edits) == 1, timeout=8000)
        assert set(tab.edits_panel.buttons) == {got[0].edit_id}
    finally:
        win.shutdown()
        win.deleteLater()


# -- the real labeller ---------------------------------------------------------------------------------------
def test_the_real_labeller_combines_and_undoes_what_the_tab_asks(qtbot, run, tmp_path):
    from tests.test_labeller_edits import labeller_with_map, multi
    lab, rb = labeller_with_map(tmp_path)
    shown = {o.id for o in rb.store.snapshot()}
    pairs = [t for t in multi(rb) if t.id in shown]               # objects the labeller publishes (the tentative ones are not)
    assert len(pairs) >= 2
    sent = len(lab.bus.published)
    rb.revision = 1                                                  # the revision the labeller publishes its edits at
    lab._publish("rover", rb.store.map_id, rb.revision, rb.store.snapshot())
    tab = make_tab(qtbot, (1220, 760), run, keyframe_mirror="")
    state = {"i": 0}

    def feed_back() -> None:
        for key, msg in lab.bus.published[state["i"]:]:
            {"map/objects": tab.show_objects, "map/object_edit_ack": tab.show_edit_ack,
             "map/object_edits": tab.show_edit_log}.get(key.split("robot/rover/")[-1], lambda m: None)(msg)
        state["i"] = len(lab.bus.published)

    def to_labeller(msg: pb.ObjectEdit) -> None:
        lab._handle_edit("rover", msg)
        feed_back()
    tab.edit_requested.connect(to_labeller)
    feed_back()
    n = len(tab.model.objects)
    assert n == len(rb.store.snapshot()) and tab.model.map_id == rb.store.map_id
    a, b = pairs[0].id, pairs[1].id
    tab.canvas.set_selection({a, b})
    tab.combine_action.trigger()
    assert len(tab.model.objects) == n - 1 and tab.model.objects[min(a, b)].operator_edited
    assert tab.model.objects[min(a, b)].merged_from == [max(a, b)]
    assert "combine: combined" in tab.info_text.text() and len(tab.edits.log.edits) == 1
    tab.undo_action.trigger()
    assert len(tab.model.objects) == n and "undo: undone" in tab.info_text.text()
    assert tab.edits.log.edits[0].undone
    assert sent >= 0


# -- the pictures for the PR -----------------------------------------------------------------------------------
@pytest.fixture
def dark_theme():
    """The console's own theme for a picture (the tests run without it); the application is left as it was."""
    app = QApplication.instance()
    was = (app.style().objectName(), app.palette(), app.styleSheet())
    theme.apply(app)
    yield
    app.setStyle(was[0])
    app.setPalette(was[1])
    app.setStyleSheet(was[2])


def test_screenshots_a_selection_with_the_menu_and_the_edits_list(qtbot, room, dark_theme):
    tab, lab = room
    tab.resize(1500, 860)
    qtbot.wait(50)
    SHOTS.mkdir(parents=True, exist_ok=True)
    band(tab, screen(tab, -2.0, 0.0), screen(tab, 0.0, 1.0))
    right_click(tab, -0.5, 0.5)
    base = tab.grab().toImage().convertToFormat(QImage.Format.Format_ARGB32)
    menu = tab.context_menu
    menu.adjustSize()
    pic = menu.grab().toImage()
    p = QPainter(base)
    at = tab.mapFromGlobal(menu.pos()) if menu.isVisible() else screen(tab, -0.5, 0.5).toPoint() + tab.canvas.mapTo(tab, QPoint(0, 0))
    p.drawImage(at, pic)
    p.end()
    path = SHOTS / "object-edits-selection-menu.png"
    assert base.save(str(path)) and path.stat().st_size > 5000
    tab.combine_action.trigger()
    click(tab, 0.5, 0.5)
    click(tab, 1.5, 0.5, Mod.ControlModifier)
    tab.combine_action.trigger()
    tab.undo_action.trigger()
    tab.canvas.set_selection({1})
    qtbot.wait(50)
    bar = tab.side_scroll.verticalScrollBar()                         # the side panel scrolls: bring the list up (vertically only)
    bar.setValue(tab.edits_panel.mapTo(tab.side_scroll.widget(), QPoint(0, 0)).y() - 6)
    qtbot.wait(50)
    side = tab.grab().toImage()
    path = SHOTS / "object-edits-list.png"
    assert side.save(str(path)) and path.stat().st_size > 5000
    assert [r.undone for r in tab.edits.log.edits] == [False, True, False]


# -- the archive -------------------------------------------------------------------------------------------------
def test_the_archive_keeps_the_edit_log_with_the_snapshot(tmp_path):
    from robo.maps import archiver, store
    arch = store.Archive(tmp_path)
    ar = archiver.Archiver(arch, namespace="t")
    rec = pb.ObjectEditRecord(sender="console x", edit_id=77, kind=K.OBJECT_EDIT_COMBINE, object_ids=[1, 2], time_ns=T0,
                              undone=True, result_ids=[1])
    ar.feed(busmod.robot_key("rover", "map/object_edits"), pb.ObjectEditLog(map_id="m1", edits=[rec]), T0)
    mp = ar.r["rover"].maps["m1"]
    assert mp.object_edits == [{"sender": "console x", "edit_id": 77, "kind": "OBJECT_EDIT_COMBINE", "object_ids": [1, 2],
                                "keyframe_ids": [], "undo_edit_id": 0, "time_ns": T0, "undone": True, "result_ids": [1]}]
    o = obj(1, "chair", 0, 0)
    o.operator_edited, o.merged_from[:] = True, [2]
    assert archiver.object_dict(o)["merged_from"] == [2] and archiver.object_dict(o)["operator_edited"] is True
    json.dumps(mp.object_edits)                                       # a snapshot is JSON
