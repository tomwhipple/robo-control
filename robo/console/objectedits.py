"""The operator's edits of the map's objects, from the console's side (docs/labeller.md, "Operator edits").

`EditClient` holds the one edit that is out (an `ObjectEdit` waits for its `ObjectEditAck`), the log the labeller last published
(`ObjectEditLog`) and the words for the status line. It never changes an object: the labeller does, and the result is the next
`MapObjects`. It sends nothing itself, it emits `edit_ready(msg)` and the window gives that to the bus bridge, so no send happens
on the GUI thread's account here. `EditsPanel` lists the log, `SeparateDialog` lets the operator tick the pictures that show
another thing.
"""
from __future__ import annotations

import math
import time

from PyQt6.QtCore import QObject, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QPixmap
from PyQt6.QtWidgets import (QCheckBox, QDialog, QDialogButtonBox, QHBoxLayout, QLabel, QPushButton, QScrollArea, QSizePolicy,
                             QVBoxLayout, QWidget)

import robo_v1_pb2 as pb
from robo.console import theme

ACK_TIMEOUT_S = 12.0            # an edit with no answer this long is given up: the labeller is down or the bus is
THUMB_W = 160
UNDO_W = 64
KIND_WORDS = {pb.OBJECT_EDIT_COMBINE: "combine", pb.OBJECT_EDIT_SEPARATE: "separate", pb.OBJECT_EDIT_UNDO: "undo",
              pb.OBJECT_EDIT_UNDO_SPLIT: "undo of the split"}
REFUSAL_WORDS = {
    pb.OBJECT_EDIT_REFUSAL_BAD_REQUEST: "the labeller did not accept the request",
    pb.OBJECT_EDIT_REFUSAL_OTHER_MAP: "the labeller is labelling another map",
    pb.OBJECT_EDIT_REFUSAL_BUSY: "the labeller is busy rebuilding",
}


def undoable(rec: pb.ObjectEditRecord) -> bool:
    return rec.kind in (pb.OBJECT_EDIT_COMBINE, pb.OBJECT_EDIT_SEPARATE, pb.OBJECT_EDIT_UNDO_SPLIT) and not rec.undone


def newest_in_force(log: pb.ObjectEditLog | None) -> pb.ObjectEditRecord | None:
    for rec in reversed(list(log.edits) if log is not None else []):
        if undoable(rec):
            return rec
    return None


def clock_text(time_ns: int) -> str:
    return time.strftime("%H:%M:%S", time.localtime(time_ns / 1e9)) if time_ns else "?"


def describe(rec: pb.ObjectEditRecord, times: dict[int, str] | None = None) -> str:
    """The edit in words; an undo names the edit it took back by the time it was made (`times`: edit id to clock text)."""
    ids = ", ".join(f"#{i}" for i in rec.object_ids)
    if rec.kind == pb.OBJECT_EDIT_COMBINE:
        return f"combine {ids}"
    if rec.kind == pb.OBJECT_EDIT_SEPARATE:
        return f"separate {len(rec.keyframe_ids)} picture(s) from {ids}"
    if rec.kind == pb.OBJECT_EDIT_UNDO_SPLIT:
        return f"undo of the automatic split of {ids}"
    return f"undo of the edit of {(times or {}).get(rec.undo_edit_id, '?')}"


def describe_split(rec: pb.ObjectSplitRecord) -> str:
    kfs = ", ".join(str(k) for k in rec.keyframe_ids)
    return f"automatic split into {', '.join(f'#{i}' for i in rec.object_ids)} (both in keyframe {kfs})"


class EditClient(QObject):
    edit_ready = pyqtSignal(object)      # an ObjectEdit for the bus bridge to publish
    changed = pyqtSignal()               # the pending edit, the log or the status words changed

    def __init__(self, parent: QObject | None = None, clock=time.time_ns) -> None:
        super().__init__(parent)
        self.sender = "console"
        self.map_id = ""
        self.log: pb.ObjectEditLog | None = None
        self.pending: pb.ObjectEdit | None = None
        self.status = ""                 # the words about the last edit: what is waited for, what was done, why not
        self._retried = False
        self._clock = clock
        self._last_id = 0
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.setInterval(int(ACK_TIMEOUT_S * 1000))
        self._timer.timeout.connect(self._gave_up)

    # -- what may be done now ------------------------------------------------------------------------------
    @property
    def waiting(self) -> bool:
        return self.pending is not None

    def can_send(self) -> bool:
        return self.pending is None and bool(self.map_id)

    def newest(self) -> pb.ObjectEditRecord | None:
        return newest_in_force(self.log)

    # -- the actions ---------------------------------------------------------------------------------------
    def combine(self, object_ids: list[int]) -> bool:
        if len(set(object_ids)) < 2:
            return False
        return self._send(pb.OBJECT_EDIT_COMBINE, object_ids=sorted(set(object_ids)))

    def separate(self, object_id: int, keyframe_ids: list[int]) -> bool:
        if not keyframe_ids:
            return False
        return self._send(pb.OBJECT_EDIT_SEPARATE, object_ids=[object_id], keyframe_ids=sorted(set(keyframe_ids)))

    def undo(self, edit_id: int | None = None) -> bool:
        if edit_id is None:
            rec = self.newest()
            if rec is None:
                return False
            edit_id = rec.edit_id
        return self._send(pb.OBJECT_EDIT_UNDO, undo_edit_id=edit_id)

    def undo_split(self, split_id: int) -> bool:
        """Take back a split the labeller made by itself (ObjectEditLog.splits)."""
        return self._send(pb.OBJECT_EDIT_UNDO_SPLIT, undo_split_id=split_id)

    def _send(self, kind: int, object_ids=(), keyframe_ids=(), undo_edit_id: int = 0, undo_split_id: int = 0) -> bool:
        if not self.can_send():
            return False
        eid = max(self._clock() // 1000, self._last_id + 1)        # rising, in microseconds
        self._last_id = eid
        msg = pb.ObjectEdit(map_id=self.map_id, sender=self.sender, edit_id=eid, kind=kind, object_ids=object_ids,
                            keyframe_ids=keyframe_ids, undo_edit_id=undo_edit_id, undo_split_id=undo_split_id)
        self.pending, self._retried = msg, False
        self.status = f"{KIND_WORDS[kind]} sent, waiting for the labeller"
        self._timer.start()
        self.edit_ready.emit(msg)
        self.changed.emit()
        return True

    # -- what comes back -----------------------------------------------------------------------------------
    def on_ack(self, ack: pb.ObjectEditAck) -> None:
        p = self.pending
        if p is None or ack.sender != p.sender or ack.edit_id != p.edit_id:
            return                                           # an answer to another console's edit
        if not ack.accepted and ack.refusal == pb.OBJECT_EDIT_REFUSAL_BUSY and not self._retried:
            self._retried = True                             # BUSY: the same edit, once more (the labeller answers a repeat alike)
            self.status = f"{KIND_WORDS[p.kind]}: the labeller is busy, sending again"
            self.edit_ready.emit(p)
            self.changed.emit()
            return
        self._timer.stop()
        self.pending = None
        word = KIND_WORDS[p.kind]
        if ack.accepted:
            self.status = f"{word}: {ack.detail or 'done'}"
        else:
            why = ack.detail or REFUSAL_WORDS.get(ack.refusal, "refused")
            self.status = f"{word} refused: {why}"
        self.changed.emit()

    def on_log(self, log: pb.ObjectEditLog) -> None:
        if self.map_id and log.map_id and log.map_id != self.map_id:
            return
        self.log = log
        self.changed.emit()

    def set_map(self, map_id: str) -> None:
        """The robot is on another map: its edits and any edit waiting belong to the last one."""
        if map_id == self.map_id:
            return
        self.map_id, self.log, self.pending, self.status = map_id, None, None, ""
        self._timer.stop()
        self.changed.emit()

    def _gave_up(self) -> None:
        if self.pending is not None:
            self.status = f"{KIND_WORDS[self.pending.kind]}: no answer from the labeller (is it running?)"
            self.pending = None
            self.changed.emit()


class EditsPanel(QWidget):
    """The operators' edits and the labeller's own splits in the order they were made: who and when, an undone one struck
    through, "Undo" on each in force."""
    undo_clicked = pyqtSignal(object)   # an edit id (64 bits: not an int signal)
    undo_split_clicked = pyqtSignal(int)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(2)
        self.title = QLabel("Edits of the objects")
        self.title.setStyleSheet(f"color:{theme.TEXT}; font-weight:bold;")
        lay.addWidget(self.title)
        self.rows = QVBoxLayout()
        self.rows.setSpacing(2)
        lay.addLayout(self.rows)
        self.empty = QLabel("none yet: select objects, then right-click")
        self.empty.setStyleSheet(f"color:{theme.MUTED};")
        lay.addWidget(self.empty)
        self.buttons: dict[int, QPushButton] = {}            # edit id -> its Undo
        self.split_buttons: dict[int, QPushButton] = {}      # split id -> its Undo
        self.labels: list[QLabel] = []
        self.enabled_now = True

    def show_log(self, log: pb.ObjectEditLog | None, enabled: bool) -> None:
        self.enabled_now = enabled
        while self.rows.count():
            item = self.rows.takeAt(0)
            if item.widget() is not None:
                item.widget().deleteLater()
        self.buttons.clear()
        self.split_buttons.clear()
        self.labels.clear()
        edits = list(log.edits) if log is not None else []
        splits = list(log.splits) if log is not None else []
        self.empty.setVisible(not edits and not splits)
        times = {r.edit_id: clock_text(r.time_ns) for r in edits}
        for rec in sorted([*edits, *splits], key=lambda r: r.time_ns):
            split = isinstance(rec, pb.ObjectSplitRecord)
            row = QWidget()
            h = QHBoxLayout(row)
            h.setContentsMargins(0, 0, 0, 0)
            when = clock_text(rec.time_ns)
            text = f"{when}  " + (f"labeller: {describe_split(rec)}" if split else f"{rec.sender or '?'}: {describe(rec, times)}")
            lab = QLabel(f"<s>{text}</s>" if rec.undone else text)
            lab.setTextFormat(Qt.TextFormat.RichText)
            lab.setStyleSheet(f"color:{theme.MUTED if rec.undone else theme.TEXT};")
            lab.setWordWrap(True)
            lab.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)   # never widens the side panel
            self.labels.append(lab)
            if not rec.undone if split else undoable(rec):      # the button is first: never the part the narrow side panel cuts off
                b = QPushButton("Undo")
                b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
                b.setFixedWidth(UNDO_W)
                b.setEnabled(enabled)
                b.clicked.connect(self._clicked)
                if split:
                    self.split_buttons[rec.split_id] = b
                else:
                    self.buttons[int(rec.edit_id)] = b
                h.addWidget(b)
            else:
                h.addSpacing(UNDO_W + h.spacing())
            h.addWidget(lab, 1)
            self.rows.addWidget(row)

    def _clicked(self, _checked: bool = False) -> None:
        for buttons, signal in ((self.buttons, self.undo_clicked), (self.split_buttons, self.undo_split_clicked)):
            for i, b in buttons.items():
                if b is self.sender():
                    signal.emit(i)
                    return


class SeparateDialog(QDialog):
    """The pictures an object was seen in, as thumbnails: the operator ticks those that show another thing. When a picture cannot
    be had the row says which keyframe it is (station and bearing) in words."""

    def __init__(self, obj: pb.MapObject, model, images, ref, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle(f"Separate from {obj.label or 'object'} #{obj.id}")
        self.obj, self.model, self.images, self._ref = obj, model, images, ref
        self.boxes: dict[int, QCheckBox] = {}
        self.pics: dict[int, QLabel] = {}
        self._urls: dict[int, str] = {}
        lay = QVBoxLayout(self)
        lay.addWidget(QLabel("Tick the pictures that show a different thing. They leave this object and become their own."))
        inner = QWidget()
        il = QVBoxLayout(inner)
        for kid in obj.keyframe_ids:
            kf = model.keyframes.get(kid)
            row = QHBoxLayout()
            box = QCheckBox(self._caption(kid, kf))
            box.stateChanged.connect(self._ticked)
            self.boxes[kid] = box
            pic = QLabel("")
            pic.setFixedWidth(THUMB_W)
            self.pics[kid] = pic
            if kf is not None and kf.image_url:
                self._urls[kid] = kf.image_url
            row.addWidget(pic)
            row.addWidget(box, 1)
            il.addLayout(row)
        il.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(inner)
        scroll.setMinimumHeight(260)
        lay.addWidget(scroll, 1)
        self.note = QLabel("")
        self.note.setStyleSheet(f"color:{theme.WARN};")
        lay.addWidget(self.note)
        self.buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        self.buttons.button(QDialogButtonBox.StandardButton.Ok).setText("Separate")
        self.buttons.accepted.connect(self.accept)
        self.buttons.rejected.connect(self.reject)
        lay.addWidget(self.buttons)
        self.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose, False)
        self.resize(520, 440)
        self.refresh_pictures()
        self._ticked()

    def _caption(self, kid: int, kf) -> str:
        if kf is None:
            return f"keyframe {kid} (not received)"
        return f"keyframe {kid}, station {kf.station_id}, bearing {math.degrees(kf.pan_rad):+.0f} deg"

    def refresh_pictures(self) -> None:
        """Fill in the pictures that have arrived; ask for the rest (the fetch is off the GUI thread). A picture that cannot be
        had leaves its words."""
        problems = []
        for kid, url in self._urls.items():
            kf = self.model.keyframes[kid]
            img = self.images.get(url, self._ref(kf))
            pic = self.pics[kid]
            if img is not None and not img.isNull():
                pic.setPixmap(QPixmap.fromImage(img).scaledToWidth(THUMB_W, Qt.TransformationMode.SmoothTransformation))
            elif self.images.pending(url):
                pic.setText("loading...")
            else:
                pic.setText("no picture")
                problems.append(self.images.problem(url))
        missing = len(self.boxes) - len(self._urls)
        if problems or missing:
            self.note.setText("Some pictures cannot be shown; the keyframe numbers, stations and bearings are above.")
        else:
            self.note.setText("")

    def picked(self) -> list[int]:
        return [k for k, b in self.boxes.items() if b.isChecked()]

    def _ticked(self, _state: int = 0) -> None:
        n, total = len(self.picked()), len(self.boxes)
        ok = 0 < n < total               # all of them would leave nothing to separate from, none nothing to do
        self.buttons.button(QDialogButtonBox.StandardButton.Ok).setEnabled(ok)
        self.buttons.button(QDialogButtonBox.StandardButton.Ok).setToolTip(
            "" if ok else "tick some of the pictures, but not all of them")
