"""Setup tab: game-controller binding, live view and mapping; the keyboard map; the robot connection and
this machine's lab server endpoint."""
from __future__ import annotations

import sys
from pathlib import Path

from PyQt6.QtCore import QEvent, QSize, Qt, pyqtSignal
from PyQt6.QtWidgets import (QAbstractItemView, QCheckBox, QComboBox, QFormLayout, QGroupBox, QHBoxLayout,
                             QHeaderView, QLabel, QListWidget, QListWidgetItem, QPushButton, QSizePolicy, QSlider,
                             QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from robo.console import theme
from robo.console.connection import RobotConnectionBox
from robo.console.gamepad import (AXES, BUTTONS, DEFAULT_LABELS, LABEL_SETS, PadMapping, axis_labels,
                                  button_labels)
from robo.console.inputs import ChannelRoles
from robo.console.pad_binding import PadBinding
from robo.console.widgets import Notice
from robo.console.pad_view import DEFAULT_LAYOUT, LAYOUTS, PadView
from robo.console.usb_scan import EMPTY_TEXT, UsbDevice, UsbScanner, pad_hint
from robo.controller import Controller, role_name

KEYS = [("W / ↑", "forward"), ("S / ↓", "back"), ("A / ←", "turn left"), ("D / →", "turn right"),
        ("Shift", "full speed while held"), ("Q / E", "pan left / right, 5° a press"),
        ("Space / Esc", "STOP"), ("T", "take control"), ("R", "release control"),
        ("H", "HOME (needs control)"),
        ("⌘N" if sys.platform == "darwin" else "Ctrl+N", "New Connection…")]


def keys_for(roles: ChannelRoles, has_arm: bool = False) -> list[tuple[str, str]]:
    """The key table for a robot: sideways only where it has a sideways channel, Q / E for its aim."""
    out = []
    for k, what in KEYS:
        if k == "Q / E":
            if roles.aim == "pan":
                out.append((k, what))
            elif roles.aim:
                out.append((k, f"{roles.aim} up / down"))      # 1/36 of its range a press (console.md)
            continue
        out.append((k, what))
        if k == "D / →" and roles.strafe:
            out.append(("Z / C", "sideways left / right"))
    if has_arm:
        out.append(("no key", "ARM / DISARM (button)"))     # the safety bar's button only, never a key
    return out


ROW_H = 22     # a key-table row; compact so the KEYBOARD panel fits the console's minimum window


def _caption(text: str) -> QLabel:
    lab = QLabel(text)
    lab.setStyleSheet(f"color:{theme.MUTED}; font-size:11px;")
    lab.setWordWrap(True)
    return lab


class _AtItsHeight(QWidget):
    """Holds one widget whose lines wrap at exactly the height it needs for the width it is given. A box
    layout allots such a widget its smallest height and stretches its neighbours instead, so in a short
    window its lines ran into each other; this holder has one fixed height at a time, which a layout keeps."""

    def __init__(self, inner: QWidget) -> None:
        super().__init__()
        self.inner = inner
        inner.setParent(self)
        inner.installEventFilter(self)
        self.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
        self._fit()

    def _need(self, width: int) -> int:
        h = self.inner.heightForWidth(width) if self.inner.hasHeightForWidth() else -1
        return h if h > 0 else self.inner.sizeHint().height()

    def _fit(self) -> None:
        width = max(self.width(), self.minimumSizeHint().width())
        height = self._need(width)
        if self.minimumHeight() != height or self.maximumHeight() != height:
            self.setFixedHeight(height)
        self.inner.setGeometry(0, 0, self.width(), height)

    def resizeEvent(self, ev) -> None:
        super().resizeEvent(ev)
        self._fit()

    def eventFilter(self, obj, ev) -> bool:
        if obj is self.inner and ev.type() == QEvent.Type.LayoutRequest:     # its text changed
            self.updateGeometry()
            self._fit()
        return super().eventFilter(obj, ev)

    def sizeHint(self) -> QSize:
        hint = self.inner.sizeHint()
        return QSize(max(hint.width(), self.minimumSizeHint().width()), self._need(max(self.width(), 1)))

    def minimumSizeHint(self) -> QSize:
        width = max(self.inner.minimumSizeHint().width(), self.inner.minimumWidth())
        return QSize(width, self._need(max(self.width(), width)))


class _CanShrink(QWidget):
    """Holds one widget and hides from the layout around it that its height depends on its width. A box
    layout takes such a widget's height-for-width as a height it cannot go below, so a panel with a
    wrapped caption could not give way in a short window, however small its own minimum."""

    def __init__(self, inner: QWidget) -> None:
        super().__init__()
        self.inner = inner
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(inner)

    def hasHeightForWidth(self) -> bool:
        return False

    def sizeHint(self) -> QSize:
        return self.inner.sizeHint()

    def minimumSizeHint(self) -> QSize:
        return self.inner.minimumSizeHint()


class SetupTab(QWidget):
    mapping_changed = pyqtSignal()
    max_speed_changed = pyqtSignal(float)
    look_changed = pyqtSignal(str, str)   # drawing layout, face-button label set

    def __init__(self, binding: PadBinding, mapping: PadMapping, max_speed: float, controller: Controller,
                 parent: QWidget | None = None, *, layout: str = DEFAULT_LAYOUT, labels: str = DEFAULT_LABELS,
                 usb_scanner: UsbScanner | None = None, config_base: Path | None = None) -> None:
        super().__init__(parent)
        self.binding, self.mapping, self.controller = binding, mapping, controller
        self.roles = ChannelRoles.of(controller.description)
        self.keys = keys_for(self.roles, controller.has_arm)
        self._pad_keys: list[str] = []
        self._loading = False
        self._labels = labels if labels in LABEL_SETS else DEFAULT_LABELS
        self._usb_devices: list[UsbDevice] = []
        self._pad_refreshes = 0
        self.usb = usb_scanner if usb_scanner is not None else UsbScanner(self)
        self.usb.scanned.connect(self.set_usb_devices)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(6)
        self.banner = Notice("#24364f")
        self.banner.label.setWordWrap(True)
        self.banner.show_text("Setup: controller and keyboard input is not sent to the robot "
                              "(STOP still works)")
        outer.addWidget(self.banner)
        lay = QHBoxLayout()
        outer.addLayout(lay, 1)
        lay.setContentsMargins(10, 4, 10, 10)
        lay.setSpacing(12)

        # -- pads ----------------------------------------------------------------------------------
        pads = QGroupBox("GAME CONTROLLER")
        pl = QVBoxLayout(pads)
        pl.setSpacing(8)
        pl.addWidget(_caption("Bind a pad to this window to drive with it. A pad bound to another console "
                              "is shown as in use and cannot be bound here."))
        self.hint = Notice(theme.WARN)
        self.hint.label.setWordWrap(True)
        pl.addWidget(self.hint)
        self.pad_list = QListWidget()
        self.pad_list.setFixedHeight(96)
        self.pad_list.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.pad_list.currentRowChanged.connect(self._on_pad_row)
        pl.addWidget(self.pad_list)
        row = QHBoxLayout()
        self.bind_btn = QPushButton("Bind to this window")
        self.unbind_btn = QPushButton("Unbind")
        for b in (self.bind_btn, self.unbind_btn):
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            row.addWidget(b)
        row.addStretch(1)
        self.bind_btn.clicked.connect(self._bind)
        self.unbind_btn.clicked.connect(self._unbind)
        pl.addLayout(row)
        self.bind_msg = _caption("")
        pl.addWidget(self.bind_msg)
        self.pad_view = PadView(layout, self._labels)
        pl.addWidget(self.pad_view)
        look = QHBoxLayout()
        self.layout_pick = QComboBox()
        self.labels_pick = QComboBox()
        for box, options, current in ((self.layout_pick, LAYOUTS, self.pad_view.layout_name),
                                       (self.labels_pick, LABEL_SETS, self._labels)):
            box.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            for k, text in options.items():
                box.addItem(text, k)
            box.setCurrentIndex(box.findData(current))
            box.currentIndexChanged.connect(self._on_look_changed)
            look.addWidget(box, 1)
        pl.addLayout(look)
        self.axes_label = QLabel()
        self.axes_label.setFont(theme.mono_font(11))
        self.axes_label.setStyleSheet(f"color:{theme.MUTED};")
        self.axes_label.setWordWrap(True)
        pl.addWidget(self.axes_label)
        pl.addStretch(1)
        lay.addWidget(pads, 5)

        # -- mapping -------------------------------------------------------------------------------
        mp = QGroupBox("PAD MAPPING")
        form = QFormLayout(mp)
        form.setVerticalSpacing(8)
        form.setLabelAlignment(Qt.AlignmentFlag.AlignRight)
        self.combos: dict[str, QComboBox] = {}
        self._combo_kind: dict[str, str] = {}
        bl_, al_ = button_labels(self._labels), axis_labels(self._labels)

        def combo(field: str, options: list[str], labels: dict[str, str]) -> QComboBox:
            self._combo_kind[field] = "axis" if options is AXES else "button"
            c = QComboBox()
            c.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            for o in options:
                c.addItem(labels.get(o, o), o)
            c.currentIndexChanged.connect(self._on_combo_changed)
            self.combos[field] = c
            return c

        self.layout_combo = QComboBox()
        self.layout_combo.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.layout_combo.addItems(["Two sticks", "Single stick (left)"])
        self.layout_combo.currentIndexChanged.connect(self._on_layout_changed)
        form.addRow("Driving", self.layout_combo)
        lin = QHBoxLayout()
        lin.addWidget(combo("linear", AXES, al_), 1)
        self.lin_inv = QCheckBox("invert")
        self.lin_inv.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.lin_inv.toggled.connect(self._on_linear_invert)
        lin.addWidget(self.lin_inv)
        form.addRow("Forward", lin)
        ang = QHBoxLayout()
        ang.addWidget(combo("angular", AXES, al_), 1)
        self.ang_inv = QCheckBox("invert")
        self.ang_inv.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.ang_inv.toggled.connect(self._on_angular_invert)
        ang.addWidget(self.ang_inv)
        form.addRow("Turn", ang)
        self.strafe_inv: QCheckBox | None = None
        if self.roles.strafe:
            side = QHBoxLayout()
            side.addWidget(combo("strafe", AXES, al_), 1)
            self.strafe_inv = QCheckBox("invert")
            self.strafe_inv.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            self.strafe_inv.toggled.connect(self._on_strafe_invert)
            side.addWidget(self.strafe_inv)
            form.addRow("Sideways", side)
        aim = "Pan" if self.roles.aim in ("pan", None) else self.roles.aim.capitalize()
        ends = ("left", "right") if aim == "Pan" else ("up", "down")
        form.addRow(f"{aim} {ends[0]}", combo("pan_left", BUTTONS, bl_))
        form.addRow(f"{aim} {ends[1]}", combo("pan_right", BUTTONS, bl_))
        form.addRow("STOP", combo("stop", BUTTONS, bl_))
        take_combo = combo("take", BUTTONS, bl_)
        take_combo.setToolTip("One button: press it to take control, press it again to release control")
        form.addRow("Take / release control", take_combo)
        form.addRow("Home", combo("home", BUTTONS, bl_))
        dz = QHBoxLayout()
        self.deadzone = QSlider(Qt.Orientation.Horizontal)
        self.deadzone.setRange(0, 40)
        self.deadzone.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.dz_label = QLabel()
        self.dz_label.setMinimumWidth(40)
        self.deadzone.valueChanged.connect(self._deadzone)
        dz.addWidget(self.deadzone, 1)
        dz.addWidget(self.dz_label)
        form.addRow("Stick deadzone", dz)
        sp = QHBoxLayout()
        self.speed = QSlider(Qt.Orientation.Horizontal)
        self.speed.setRange(10, 100)
        self.speed.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.speed_label = QLabel()
        self.speed_label.setMinimumWidth(40)
        self.speed.valueChanged.connect(self._speed)
        sp.addWidget(self.speed, 1)
        sp.addWidget(self.speed_label)
        form.addRow("Max speed", sp)
        scaled = [f"{c.name} {c.key_fraction:.0%}" for c in controller.description.motion_channels
                  if c.key_fraction < 1.0]
        if scaled:
            # The description limits what a key asks for (key_scale, docs/interfaces.md §3).
            speed_text = ("Max speed scales the motion channels for the pad and the keys. A key asks for at most "
                          f"its share of the range ({', '.join(scaled)}); Shift gives all of that share. "
                          "The sticks drive directly; letting go stops.")
        else:
            speed_text = ("Max speed scales the motion channels for the pad and the keys "
                          "(Shift with a key gives full speed). The sticks drive directly; letting go stops.")
        form.addRow("", _caption(speed_text))
        reset = QPushButton("Restore defaults")
        reset.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        reset.clicked.connect(self._defaults)
        form.addRow("", reset)
        lay.addWidget(mp, 5)

        # -- robot connection and keyboard ---------------------------------------------------------
        right = QVBoxLayout()
        right.setSpacing(8)
        kb = self.keys_panel = QGroupBox("KEYBOARD")
        kl = QVBoxLayout(kb)
        table = self.keys_table = QTableWidget(len(self.keys), 2)
        table.horizontalHeader().hide()
        table.verticalHeader().hide()
        table.setShowGrid(False)
        table.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        table.setSelectionMode(QAbstractItemView.SelectionMode.NoSelection)
        table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        table.verticalHeader().setDefaultSectionSize(ROW_H)
        table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        table.horizontalHeader().setStretchLastSection(True)
        for r, (k, what) in enumerate(self.keys):
            a = QTableWidgetItem(k)
            a.setFont(theme.mono_font(12))
            table.setItem(r, 0, a)
            table.setItem(r, 1, QTableWidgetItem(what))
        # As tall as its rows when there is room; in a short window it gives way and scrolls, so the
        # caption below it is never drawn over its last rows.
        table.setSizeAdjustPolicy(QAbstractItemView.SizeAdjustPolicy.AdjustToContents)
        table.setMaximumHeight(ROW_H * len(self.keys) + 6)
        table.setMinimumHeight(ROW_H * 3 + 6)
        table.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        table.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        kl.addWidget(table, 1)
        self.keys_caption = _caption("Motion keys drive only while held and while this window is active. Typing "
                                     "in a text field never drives the robot; Esc stops it even then.")
        kl.addWidget(self.keys_caption)
        kl.addStretch(0)

        self.connection = RobotConnectionBox(controller.robot_id, controller.id,
                                             f"{controller.label} ({role_name(controller.role)})",
                                             config_base=config_base)
        self.connection.setMinimumWidth(320)    # room for the keyboard map's actions below it
        # In a short window the key table gives way (it scrolls), not the connection box (_AtItsHeight).
        right.addWidget(_AtItsHeight(self.connection))
        right.addWidget(_CanShrink(kb), 1)
        lay.addLayout(right, 5)

        self._load(mapping, max_speed)

    # -- mapping -----------------------------------------------------------------------------------
    def _load(self, m: PadMapping, max_speed: float) -> None:
        self._loading = True
        for field, c in self.combos.items():
            i = c.findData(getattr(m, field))
            if i >= 0:
                c.setCurrentIndex(i)
        self.layout_combo.setCurrentIndex(1 if m.single_stick else 0)
        self.lin_inv.setChecked(m.linear_invert)
        self.ang_inv.setChecked(m.angular_invert)
        if self.strafe_inv is not None:
            self.strafe_inv.setChecked(m.strafe_invert)
        self.deadzone.setValue(round(m.deadzone * 100))
        self.speed.setValue(round(max_speed * 100))
        self._deadzone(self.deadzone.value())
        self._speed(self.speed.value())
        self._loading = False
        self._sync_enabled()
        self._highlight()

    # Slots for the child widgets' signals: bound methods, not lambdas over self (a lambda makes a reference cycle that frees the
    # tab at an arbitrary moment, robo-control#124).
    def _on_pad_row(self, _row: int = 0) -> None:
        self._update_buttons()

    def _on_look_changed(self, _i: int = 0) -> None:
        self._look()

    def _on_combo_changed(self, _i: int = 0) -> None:
        sender = self.sender()
        for field, c in self.combos.items():
            if c is sender:
                self._set(field, c.currentData())

    def _on_layout_changed(self, i: int) -> None:
        self._set("single_stick", i == 1)

    def _on_linear_invert(self, v: bool) -> None:
        self._set("linear_invert", v)

    def _on_angular_invert(self, v: bool) -> None:
        self._set("angular_invert", v)

    def _on_strafe_invert(self, v: bool) -> None:
        self._set("strafe_invert", v)

    def _set(self, field: str, value) -> None:
        if getattr(self, "_loading", False):
            return
        setattr(self.mapping, field, value)
        self._sync_enabled()
        self._highlight()
        self.mapping_changed.emit()

    def _sync_enabled(self) -> None:
        single = self.mapping.single_stick
        for f in ("linear", "angular", "strafe"):
            if f in self.combos:
                self.combos[f].setEnabled(not single)
        for box in (self.lin_inv, self.ang_inv, self.strafe_inv):
            if box is not None:
                box.setEnabled(not single)

    def _highlight(self) -> None:
        m = self.mapping
        v = self.pad_view
        v.highlight = {m.stop: theme.BAD, m.take: theme.INFO}
        v.role_names = {m.stop: "STOP", m.take: "take / release control"}
        v.highlight.update({m.pan_left: theme.COMMANDED, m.pan_right: theme.COMMANDED, m.home: theme.HOME})
        aim = self.roles.aim or "pan"
        v.role_names.update({m.pan_left: aim, m.pan_right: aim, m.home: "home"})
        v.update()

    def _look(self) -> None:
        layout, labels = self.layout_pick.currentData(), self.labels_pick.currentData()
        self.pad_view.set_look(layout, labels)
        if labels != self._labels:
            self._labels = labels
            self._relabel()
        self.look_changed.emit(layout, labels)

    def _relabel(self) -> None:
        names = {"button": button_labels(self._labels), "axis": axis_labels(self._labels)}
        for field, c in self.combos.items():
            table = names[self._combo_kind[field]]
            for i in range(c.count()):
                c.setItemText(i, table.get(c.itemData(i), c.itemData(i)))

    def _deadzone(self, v: int) -> None:
        self.dz_label.setText(f"{v / 100:.2f}")
        self._set("deadzone", v / 100)

    def _speed(self, v: int) -> None:
        self.speed_label.setText(f"{v}%")
        if not getattr(self, "_loading", False):
            self.max_speed_changed.emit(v / 100)

    def _defaults(self) -> None:
        d = PadMapping.defaults(self.roles.vertical_aim)
        for f in d.__dataclass_fields__:
            setattr(self.mapping, f, getattr(d, f))
        self._load(self.mapping, 0.6)
        self.mapping_changed.emit()
        self.max_speed_changed.emit(0.6)

    # -- pads --------------------------------------------------------------------------------------
    def set_usb_devices(self, devices: list[UsbDevice]) -> None:
        self._usb_devices = list(devices)
        self._update_hint()

    def _update_hint(self) -> None:
        text = pad_hint(self._usb_devices, len(self.binding.pads()))
        if text:
            self.hint.show_text(text)
        else:
            self.hint.hide()

    def refresh_pads(self) -> None:
        if self._pad_refreshes % 6 == 0:
            self.usb.scan()
        self._pad_refreshes += 1
        pads = self.binding.pads()
        self._update_hint()
        keys = [p.key for p in pads]
        bound = self.binding.bound
        texts = []
        for p in pads:
            if bound and p.key == bound.key:
                status = "bound to this window"
            else:
                other = self.binding.in_use_elsewhere(p)
                status = f"in use by the {other} console" if other else "available"
            texts.append(f"{p.name}   —   {status}" + ("" if p.mapped else "   (unknown layout: Xbox order assumed)"))
        current = [self.pad_list.item(i).text() for i in range(self.pad_list.count())]
        empty = "No game controller can be read." if self.hint.isVisibleTo(self) else EMPTY_TEXT
        if keys != self._pad_keys or (texts or [empty]) != current:
            row = self.pad_list.currentRow()
            self.pad_list.clear()
            for p, t in zip(pads, texts):
                item = QListWidgetItem(t)
                if bound and p.key == bound.key:
                    item.setForeground(theme.qc(theme.OK))
                self.pad_list.addItem(item)
            if not pads:
                item = QListWidgetItem(empty)
                item.setFlags(Qt.ItemFlag.NoItemFlags)
                self.pad_list.addItem(item)
            self._pad_keys = keys
            if 0 <= row < len(pads):
                self.pad_list.setCurrentRow(row)
            elif bound and bound.key in keys:
                self.pad_list.setCurrentRow(keys.index(bound.key))
        self._update_buttons()

    def _selected(self):
        row = self.pad_list.currentRow()
        pads = self.binding.pads()
        return pads[row] if 0 <= row < len(pads) and row < len(self._pad_keys) else None

    def _update_buttons(self) -> None:
        sel = self._selected()
        bound = self.binding.bound
        self.bind_btn.setEnabled(sel is not None and not (bound and sel.key == bound.key))
        self.unbind_btn.setEnabled(bound is not None or self.binding.wanted_name is not None)

    def _bind(self) -> None:
        sel = self._selected()
        if sel is None:
            return
        err = self.binding.bind(sel)
        self.bind_msg.setText(err or f"{sel.name} is bound to this window.")
        self.refresh_pads()

    def _unbind(self) -> None:
        self.binding.unbind()
        self.bind_msg.setText("No pad bound: this window is driven by the keyboard only.")
        self.refresh_pads()

    def show_snapshot(self, snap) -> None:
        if not self.isVisible():
            return
        self.pad_view.show_snapshot(snap)
        if snap is None:
            self.axes_label.setText("")
            return
        self.axes_label.setText("   ".join(f"{k} {v:+.2f}" for k, v in snap.axes.items()))
