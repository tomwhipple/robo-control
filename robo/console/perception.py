"""The Perception pane: the robot's cameras (one large, one inset or stacked) with the range overlaid."""
from __future__ import annotations

from PyQt6.QtCore import QRect, Qt, pyqtSignal
from PyQt6.QtWidgets import (QButtonGroup, QCheckBox, QComboBox, QHBoxLayout, QLabel, QPushButton, QVBoxLayout,
                             QWidget)

from robo.console import theme
from robo.console.camera import CameraView
from robo.console.camera_why import why_no_cameras, why_no_picture

LAYOUTS = ("inset", "stacked", "single")


class CameraStage(QWidget):
    """Places the main and secondary views by layout mode."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.main: CameraView | None = None
        self.second: CameraView | None = None
        self.mode = "inset"
        self.placeholder = QLabel("No cameras announced by the robot", self)
        self.placeholder.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.placeholder.setStyleSheet(f"color:{theme.MUTED}; background:#0b0c0f; border-radius:6px;")

    def set_views(self, main: CameraView | None, second: CameraView | None) -> None:
        for v in self.findChildren(CameraView):
            if v not in (main, second):
                v.hide()
        self.main, self.second = main, second
        self._place()

    def set_mode(self, mode: str) -> None:
        self.mode = mode
        self._place()

    def resizeEvent(self, _ev) -> None:
        self._place()

    def _place(self) -> None:
        r = self.rect()
        self.placeholder.setGeometry(r)
        self.placeholder.setVisible(self.main is None)
        if self.main is None:
            return
        self.main.compact = False
        self.main.align_top = self.mode == "inset" and self.second is not None
        self.main.show()
        second = self.second
        if second is None or self.mode == "single":
            self.main.setGeometry(r)
            if second:
                second.hide()
            return
        second.show()
        if self.mode == "stacked":
            gap = 8
            h = (r.height() - gap) // 2
            self.main.setGeometry(QRect(r.x(), r.y(), r.width(), h))
            second.setGeometry(QRect(r.x(), r.y() + h + gap, r.width(), r.height() - h - gap))
            second.compact = False
            second.align_top = False
        else:
            self.main.setGeometry(r)
            w = max(160, int(r.width() * 0.34))
            h = int(w * 3 / 4)
            second.setGeometry(QRect(r.right() - w - 10, r.bottom() - h - 10, w, h))
            second.compact = True
            second.raise_()


class PerceptionPane(QWidget):
    layout_changed = pyqtSignal(str)

    def __init__(self, parent: QWidget | None = None, layout_mode: str = "inset") -> None:
        super().__init__(parent)
        self.views: dict[str, CameraView] = {}
        self.urls: dict[str, str] = {}
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)
        head = QHBoxLayout()
        title = QLabel("PERCEPTION")
        title.setObjectName("caption")
        head.addWidget(title)
        head.addStretch(1)
        # What the robot believes it sees, over its video (camera_overlay.py); one switch for every place it is shown
        self.overlay_state = None
        self.overlay_box = QCheckBox("Rover's view")
        self.overlay_box.setChecked(True)
        self.overlay_box.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.overlay_box.setToolTip("draw over the video where the robot thinks the floor ends, what it treats as obstacles, "
                                    "the distances it estimates and the line it will stop at")
        self.overlay_box.toggled.connect(self._overlay_toggled)
        self.overlay_box.hide()           # there once the robot has said what it sees
        head.addWidget(self.overlay_box)
        # The range sensor's zones over the same video (tof.py); the box is there once a frame has been heard
        self.tof_state = None
        self.tof_box = QCheckBox("Range zones")
        self.tof_box.setChecked(True)
        self.tof_box.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.tof_box.setToolTip("draw the time-of-flight sensor's zones over the video and on the map: each where it falls in "
                                "the picture, coloured and labelled by its range; grey where the sensor has no range")
        self.tof_box.toggled.connect(self._tof_toggled)
        self.tof_box.hide()
        head.addWidget(self.tof_box)
        head.addWidget(QLabel("Main"))
        self.main_combo = QComboBox()
        self.main_combo.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.main_combo.setMinimumWidth(110)
        self.main_combo.currentTextChanged.connect(self._on_main_changed)
        head.addWidget(self.main_combo)
        self.group = QButtonGroup(self)
        self.group.setExclusive(True)
        for mode in LAYOUTS:
            b = QPushButton(mode.capitalize())
            b.setCheckable(True)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            b.setProperty("mode", mode)
            b.setChecked(mode == layout_mode)
            self.group.addButton(b)
            head.addWidget(b)
        self.group.buttonClicked.connect(self._on_mode)
        lay.addLayout(head)
        self.stage = CameraStage()
        self.stage.mode = layout_mode if layout_mode in LAYOUTS else "inset"
        lay.addWidget(self.stage, 1)

    def _on_mode(self, button: QPushButton) -> None:
        mode = button.property("mode")
        self.stage.set_mode(mode)
        self.layout_changed.emit(mode)

    def set_overlay_state(self, state) -> None:
        """Share `state` (camera_overlay.OverlayState) with every view here; the box follows it and sets it."""
        self.overlay_state = state
        self.overlay_box.blockSignals(True)
        self.overlay_box.setChecked(state.enabled)
        self.overlay_box.blockSignals(False)
        self.overlay_box.setVisible(state.present())
        state.on_change(self._overlay_changed)
        state.on_present(self._overlay_present)
        for view in self.views.values():
            view.overlay_state = state

    def _overlay_present(self) -> None:
        self.overlay_box.setVisible(self.overlay_state.present())
        for view in self.views.values():
            view.update()

    def set_tof_state(self, state) -> None:
        """Share `state` (tof.TofState) with every view here; the box follows it and sets it."""
        self.tof_state = state
        self.tof_box.blockSignals(True)
        self.tof_box.setChecked(state.enabled)
        self.tof_box.blockSignals(False)
        self.tof_box.setVisible(state.present())
        state.on_change(self._tof_changed)
        state.on_frames(self._tof_frames)
        for view in self.views.values():
            view.tof_state = state

    def _tof_toggled(self, on: bool) -> None:
        if self.tof_state is not None:
            self.tof_state.set_enabled(on)

    def _tof_changed(self, on: bool) -> None:
        self.tof_box.blockSignals(True)
        self.tof_box.setChecked(on)
        self.tof_box.blockSignals(False)
        for view in self.views.values():
            view.update()

    def _tof_frames(self) -> None:
        self.tof_box.setVisible(self.tof_state.present())
        for view in self.views.values():
            view.update()

    def _overlay_toggled(self, on: bool) -> None:
        if self.overlay_state is not None:
            self.overlay_state.set_enabled(on)

    def _overlay_changed(self, on: bool) -> None:
        self.overlay_box.blockSignals(True)
        self.overlay_box.setChecked(on)
        self.overlay_box.blockSignals(False)
        for view in self.views.values():
            view.update()

    def set_cameras(self, cameras: dict[str, str]) -> None:
        if cameras == self.urls:
            return
        self.urls = dict(cameras)
        for name, url in cameras.items():
            view = self.views.get(name)
            if view is None:
                view = self.views[name] = CameraView(name, self.stage)
                view.overlay_state = self.overlay_state
                view.tof_state = self.tof_state
            view.set_url(url)
        names = sorted(cameras, key=lambda n: (n != "mast", n))
        current = self.main_combo.currentText()
        self.main_combo.blockSignals(True)
        self.main_combo.clear()
        self.main_combo.addItems(names)
        if current in names:
            self.main_combo.setCurrentText(current)
        self.main_combo.blockSignals(False)
        self._arrange()

    def explain(self, *, heard: bool, simulated: bool, no_render: bool, host: str = "") -> None:
        """Say why a view shows no picture, or the pane no camera, when it can be known (robo/console/camera_why.py)."""
        for view in self.views.values():
            view.set_reason("" if view.image is not None else why_no_picture(
                view.status, heard=heard, simulated=simulated, no_render=no_render, host=host))
        if not self.urls:
            text = "No cameras announced by the robot"
            reason = why_no_cameras(heard=heard, simulated=simulated, no_render=no_render)
            self.stage.placeholder.setText(f"{text}\n{reason}")

    def _on_main_changed(self, _text: str = "") -> None:
        self._arrange()

    def _arrange(self) -> None:
        names = [self.main_combo.itemText(i) for i in range(self.main_combo.count())]
        main = self.main_combo.currentText() or (names[0] if names else "")
        others = [n for n in names if n != main]
        self.stage.set_views(self.views.get(main), self.views.get(others[0]) if others else None)

    def set_overlay(self, text: str, colour: str) -> None:
        if self.stage.main:
            self.stage.main.set_overlay(text, colour)
        for v in self.views.values():
            if v is not self.stage.main:
                v.set_overlay("", theme.TEXT)

    def tick(self) -> None:
        """Repaint stalled views so their frame age keeps counting; live ones repaint per frame."""
        for v in self.views.values():
            age = v.age_s()
            if v.isVisible() and (age is None or age > 0.2):
                v.update()

    def close_streams(self) -> None:
        for v in self.views.values():
            v.close_stream()
