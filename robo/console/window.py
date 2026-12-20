"""The console window: one robot, its safety bar, tabs, and the 20 Hz input/Intent loop on the GUI thread.

The Intent tick runs on a QTimer in the GUI thread on purpose: if the GUI freezes, no Intent goes out
and the firmware's own timeout stops the robot.
"""
from __future__ import annotations

import datetime as dt
import os
import time
from typing import Callable

from PyQt6.QtCore import QEvent, QObject, QSize, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QAction, QKeyEvent, QKeySequence
from PyQt6.QtWidgets import (QAbstractSpinBox, QApplication, QComboBox, QLabel, QLineEdit, QMainWindow,
                             QPlainTextEdit, QTabWidget, QTextEdit, QVBoxLayout, QWidget)

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import cli_relay, sensorstate
from robo.console import camera_overlay, camera_why, cameras, theme, tof
from robo.console.bridge import BusBridge
from robo.console.gamepad import DEFAULT_LABELS, PadBackend, PadMapping, PadReader, button_labels, open_backend
from robo.console.inputs import ChannelRoles, InputMixer, KeyboardState
from robo.console.new_connection import FAILED, OPEN, NewConnectionDialog, Opening
from robo.console.pad_binding import PadBinding
from robo.console.safety_bar import SafetyBar
from robo.console.settings import Settings
from robo.console.tabs.cli import CliTab, input_state
from robo.console.tabs.events import FIRMWARE_RESTART, EventsTab
from robo.console.tabs.map import MapTab
from robo.console.tabs.setup import SetupTab
from robo.console.tabs.state import StateTab
from robo.console.tick_stats import TickLog, TickStats
from robo.console.usb_scan import UsbScanner
from robo.console.widgets import Notice
from robo.controller import INTENT_HZ, Controller, RobotDescription, role_name
from robo.endpoints import reachable_url

NO_DATA_S = 1.0
NO_LOGGER_S = 3.0
CONTROL_STALE_S = 1.5
UI_REFRESH_MS = 100
PAD_TOGGLE_DEBOUNCE_S = 0.3   # a second press of the pad's take / release button within this is ignored (robo-control#171)
RESTART_NOTICE_S = 60  # how long a FIRMWARE_RESTART notice stays up unless dismissed

K = Qt.Key
MOTION_KEYS = {K.Key_W: "forward", K.Key_Up: "forward", K.Key_S: "back", K.Key_Down: "back",
               K.Key_A: "left", K.Key_Left: "left", K.Key_D: "right", K.Key_Right: "right"}
# Sideways, for a robot that has it (a `vy` channel): below A and D.
STRAFE_KEYS = {K.Key_Z: "strafe_left", K.Key_C: "strafe_right"}
TEXT_WIDGETS = (QLineEdit, QTextEdit, QPlainTextEdit, QAbstractSpinBox)


def is_text_entry(w: QWidget | None) -> bool:
    if isinstance(w, TEXT_WIDGETS):
        return not getattr(w, "isReadOnly", lambda: False)()
    return isinstance(w, QComboBox) and w.isEditable()


def default_new_connection(win: "ConsoleWindow") -> NewConnectionDialog:
    return NewConnectionDialog(win, stop=win.stop, robot_name=win.d.name)


def _since(ns: int) -> str:
    return dt.datetime.fromtimestamp(ns / 1e9).strftime("%H:%M:%S") if ns else ""


class ConsoleWindow(QMainWindow):
    # The smallest the window may be made. The safety bar's usual content fits at this width
    # (tests/test_safety_bar.py); a tab that needs more raises the window's minimum (_fit_minimum).
    MIN_WIDTH, MIN_HEIGHT = 1220, 760
    crash_reported = pyqtSignal(dict)
    # (hostname, endpoints, simulated, attached) from the robot's Info, on change
    attachment_changed = pyqtSignal(object)

    def __init__(self, description: RobotDescription, bus: busmod.Bus, *, label: str = "console",
                 pad_backend: PadBackend | None = None, settings: Settings | None = None,
                 controller: Controller | None = None, usb_scanner: UsbScanner | None = None,
                 new_connection: Callable[["ConsoleWindow"], NewConnectionDialog] | None = None) -> None:
        super().__init__()
        self.d = description
        self.bus = bus
        self.settings = settings or Settings(description.id)
        self.controller = controller or Controller(bus, description, role=pb.ROLE_HUMAN, label=label)
        self.mapping = PadMapping.from_dict(self.settings.get("mapping", {}),
                                            vertical_aim=ChannelRoles.of(description).vertical_aim)
        self.mixer = InputMixer(self.controller, float(self.settings.get("max_speed", 0.6)))
        self.motion_keys = {**MOTION_KEYS, **(STRAFE_KEYS if self.mixer.roles.strafe else {})}
        self.keyboard = KeyboardState()
        self.binding = PadBinding(pad_backend if pad_backend is not None else open_backend(), self.settings,
                                  description.id)
        self.pad_reader = PadReader(self.mapping, strafe=bool(self.mixer.roles.strafe))
        self.pad_snapshot = None
        self.pad_engaged = False
        self._pad_was_bound: str | None = None
        self._state: pb.State | None = None
        self._state_rx: float | None = None
        self._info: pb.Info | None = None
        self._info_rx: float | None = None
        # The simulator this window is on was started without rendering (the launcher and the lab service say so in the
        # environment of the window they open): the camera panes say that is why they are empty (camera_why.py).
        self.sim_no_render = camera_why.no_render_from_env(os.environ)
        self._started_t = time.monotonic()
        self._attachment: tuple | None = None
        self._new_connection = new_connection or default_new_connection
        self.new_connection_dialog: NewConnectionDialog | None = None
        self.lab_cameras_window: QWidget | None = None
        self.openings: list[Opening] = []
        self._session: pb.SessionState | None = None
        self._session_rx: float | None = None
        self._last_control: tuple | None = None
        self._last_stop: tuple[str, str, float] | None = None
        self._last_tick = time.monotonic()
        self._pad_toggle_at: float | None = None     # when the pad's take / release button last acted
        self._pad_tip = ""
        self._closed = False
        self.ticks = 0
        self.tick_stats = TickStats(1.0 / INTENT_HZ)
        self.tick_note = ""        # free text for the tick log's last column
        log_path = os.environ.get("ROBO_TICK_LOG")
        self.tick_log = TickLog(open(log_path, "a")) if log_path else None
        self._refreshes = 0

        self.setWindowTitle(f"{description.name} — robo-control")
        self.resize(1440, 900)
        self.setMinimumSize(self.MIN_WIDTH, self.MIN_HEIGHT)
        central = QWidget()
        lay = QVBoxLayout(central)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(8)
        self.bar = SafetyBar(description.name, description.id, description.kind, arm=self.controller.has_arm)
        lay.addWidget(self.bar)
        self.stop_notice = Notice(theme.BAD, "TAKE CONTROL  (T)")
        self.preempt_notice = Notice(theme.WARN, "TAKE CONTROL  (T)")
        self.bench_notice = Notice(theme.WARN, dismissable=True)    # the robot benched itself while armed
        self.bench_notice.dismissed.connect(self.controller.clear_self_benched)
        self.pad_notice = Notice(theme.WARN, dismissable=True)
        self.crash_notice = Notice(theme.BAD, dismissable=True)
        self.open_notice = Notice(theme.INFO)          # a window being opened from a closed New Connection dialog
        self.open_failed_notice = Notice(theme.WARN, dismissable=True)
        # The robot's own controller restarted (an adapter's FIRMWARE_RESTART event, with its cause): the wheels
        # stopped and the pan went to centre whatever was commanded. Shown for RESTART_NOTICE_S, or until dismissed.
        self.restart_notice = Notice(theme.BAD, dismissable=True)
        self._restart_timer = QTimer(self)
        self._restart_timer.setSingleShot(True)
        self._restart_timer.timeout.connect(self.restart_notice.hide)
        for n in (self.stop_notice, self.preempt_notice, self.bench_notice, self.pad_notice, self.crash_notice,
                  self.open_notice, self.open_failed_notice, self.restart_notice):
            lay.addWidget(n)
        self.stop_notice.action.connect(self.take_control)
        self.preempt_notice.action.connect(self.take_control)

        self.tabs = QTabWidget()
        self.tabs.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.tabs.tabBar().setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.state_tab = StateTab(description, self.settings.get("camera_layout", "inset"))
        self.state_tab.perception.layout_changed.connect(self._remember_camera_layout)
        self.tabs.addTab(self.state_tab, "Current state")
        # The Map tab is there from the start for a robot with a mapper; for one without it joins the others once the
        # robot publishes a pose or a map.
        self.map_tab = MapTab(description, camera_inset=self.settings.get("map_camera_inset"),
                              orientation=self.settings.get("map_orientation"),
                              view_wedge=self.settings.get("map_view_wedge"),
                              frontiers_shown=self.settings.get("map_frontiers"), home_shown=self.settings.get("map_home"),
                              objects_mode=self.settings.get("map_objects"))
        self.map_tab.objects_mode_changed.connect(self._remember_map_objects)
        self.map_tab.home_shown_changed.connect(self._remember_map_home)
        self.map_tab.frontiers_shown_changed.connect(self._remember_map_frontiers)
        self.map_tab.view_wedge_changed.connect(self._remember_map_view_wedge)
        self.map_tab.orientation_changed.connect(self._remember_map_orientation)
        self.map_tab.first_data.connect(self._on_map_first_data)
        self.map_tab.camera_inset_changed.connect(self._remember_map_camera_inset)
        self.map_tab.images.connect = list(self.bus.connect)
        # A robot that has a mapper has its Map tab from the start; the tab says what it waits for (docs/interfaces.md §3).
        self.show_map_tab(description.has_mapper)
        # The Command line tab joins the others once the robot's Info offers a `cli` topic (the biped's adapter).
        self.cli_tab = CliTab(bus, description.id, self.controller.id)
        self.history_tab = self._history_tab()
        self.tabs.addTab(self.history_tab, "History")
        self.events_tab = EventsTab()
        self.events_tab.note_requested.connect(self.add_note)
        self.tabs.addTab(self.events_tab, "Events")
        self.setup_tab = SetupTab(self.binding, self.mapping, self.mixer.max_speed, self.controller,
                                  layout=self.settings.get("pad_layout", "xbox"),
                                  labels=self.settings.get("pad_labels", "xbox"), usb_scanner=usb_scanner,
                                  config_base=self.settings.path.parent)
        self.setup_tab.connection.new_connection_requested.connect(self.open_new_connection)
        self.setup_tab.look_changed.connect(self._set_pad_look)
        self.setup_tab.mapping_changed.connect(self._remember_mapping)
        self.setup_tab.max_speed_changed.connect(self._set_max_speed)
        self.tabs.addTab(self.setup_tab, "Setup")
        lay.addWidget(self.tabs, 1)
        self.setCentralWidget(central)
        self._fit_minimum()
        self._build_menu()
        self.tabs.currentChanged.connect(self._on_tab_changed)
        self._on_tab_changed()

        self.bar.stop_clicked.connect(self._on_stop_button)
        self.bar.home_clicked.connect(self.home)
        self.bar.arm_clicked.connect(self.toggle_arm)
        self.bar.take_clicked.connect(self.take_control)
        self.bar.release_clicked.connect(self.release_control)
        self.crash_reported.connect(self._on_crash)

        self.bridge = BusBridge(bus, description.id, self)
        self.bridge.state.connect(self._on_state)
        self.bridge.info.connect(self._on_info)
        self.bridge.event.connect(self.events_tab.add_event)
        self.bridge.event.connect(self._on_event)
        self.bridge.control.connect(self._on_control)
        self.bridge.stop.connect(self._on_stop)
        self.bridge.session.connect(self._on_session)
        self.bridge.note.connect(self.events_tab.add_note)
        self.bridge.pose.connect(self.map_tab.show_pose)
        self.bridge.map_tiles.connect(self.map_tab.show_tiles)
        self.bridge.map_stations.connect(self.map_tab.show_stations)
        self.bridge.map_keyframe.connect(self.map_tab.show_keyframe)
        self.bridge.map_objects.connect(self.map_tab.show_objects)
        self.bridge.lab_pose.connect(self.map_tab.show_lab_pose)
        self.map_tab.full_requested.connect(self.bridge.fetch_map)
        self.bridge.map_trail.connect(self.map_tab.show_trail)
        self.map_tab.trail_requested.connect(self.bridge.fetch_trail)
        self.map_tab.saved_map_requested.connect(self.bridge.fetch_saved_map)     # the join preview's grids (rover-bot#164)
        self.bridge.saved_map_tiles.connect(self.map_tab.show_saved_tiles)
        self.bridge.saved_map_fetching.connect(self.map_tab.saved_map_fetching)
        self.bridge.map_status.connect(self.map_tab.show_status)
        self.bridge.map_status.connect(self._tof_follows_mapper)
        # What the robot believes it sees, over its video wherever it is shown; one switch, remembered
        self.rover_view = camera_overlay.OverlayState(bool(self.settings.get("camera_overlay", True)))
        self.rover_view.on_change(lambda on: self.settings.set("camera_overlay", on))
        self.state_tab.perception.set_overlay_state(self.rover_view)
        self.map_tab.set_overlay_state(self.rover_view)
        self.bridge.map_camera_view.connect(self.rover_view.add)
        # The range sensor's zones (tof.py): over the same video, in the Current state tab's line, on the map; one switch
        self.tof_state = tof.TofState(description.geometry, bool(self.settings.get("tof_overlay", True)))
        self.tof_state.camera_model = self.map_tab.model.camera_model
        self.tof_state.on_change(lambda on: self.settings.set("tof_overlay", on))
        self.state_tab.perception.set_tof_state(self.tof_state)
        self.map_tab.set_tof_state(self.tof_state)
        self.bridge.rec_events.connect(self.tof_state.add_events)
        self.map_tab.command_requested.connect(self.bridge.send_map_command)
        self.bridge.director_state.connect(self.map_tab.show_director)
        self.bridge.map_candidates.connect(self.map_tab.show_candidates)
        self.bridge.map_choice.connect(self.map_tab.show_choice)
        self.map_tab.instruction_requested.connect(self.bridge.send_instruction)
        self.map_tab.question_requested.connect(self.bridge.ask_director)
        self.bridge.director_answer.connect(self.map_tab.show_answer)
        self.map_tab.director.sender = self.controller.label     # who the director logs an instruction against
        self.map_tab.edit_requested.connect(self.bridge.send_object_edit)
        self.bridge.object_edit_ack.connect(self.map_tab.show_edit_ack)
        self.bridge.object_edit_log.connect(self.map_tab.show_edit_log)
        self.map_tab.edits.sender = f"console {self.controller.label}"      # who the labeller logs an edit against

        app = QApplication.instance()
        app.installEventFilter(self)
        app.focusChanged.connect(self._on_focus_changed)
        app.applicationStateChanged.connect(self._on_app_state)

        self.tick_timer = QTimer(self)
        self.tick_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.tick_timer.timeout.connect(self.tick)
        self.tick_timer.start(1000 // INTENT_HZ)
        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self.refresh)
        self.ui_timer.start(UI_REFRESH_MS)
        self.refresh()
        self.setup_tab.refresh_pads()

    def show_map_tab(self, show: bool) -> None:
        """The Map tab sits after Current state while there is a map to show."""
        shown = self.tabs.indexOf(self.map_tab) >= 0
        if show and not shown:
            self.tabs.insertTab(1, self.map_tab, "Map")
        elif not show and shown:
            self.tabs.removeTab(self.tabs.indexOf(self.map_tab))

    def show_cli_tab(self, show: bool) -> None:
        """The Command line tab sits after Current state (and Map) while the robot offers a command line."""
        shown = self.tabs.indexOf(self.cli_tab) >= 0
        if show and not shown:
            self.cli_tab.start()
            self.tabs.insertTab(self.tabs.indexOf(self.history_tab), self.cli_tab, "Command line")
        elif not show and shown:
            self.tabs.removeTab(self.tabs.indexOf(self.cli_tab))

    def _tof_follows_mapper(self, msg: pb.MapStatus) -> None:
        """The range sensor is shown (State tab line, videos, map) only while the mapper does not say it is not there and
        working (robo-control#205); a mapper that says nothing leaves it to the data."""
        self.tof_state.set_mapper_ok(sensorstate.usable(msg, pb.SENSOR_TOF))

    def _history_tab(self) -> QWidget:
        try:
            from robo.console.tabs.history import HistoryTab
            return HistoryTab(self.d, self.bus, config_base=self.settings.path.parent)
        except Exception as err:  # the History tab is optional; the console must still drive
            lab = QLabel(f"History is not available in this build.\n\n{type(err).__name__}: {err}")
            lab.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lab.setStyleSheet(f"color:{theme.MUTED};")
            lab.setWordWrap(True)
            return lab

    # -- slots for the child widgets' signals: bound methods, not lambdas over self (a lambda makes a reference cycle, robo-control#124) --
    def _remember_camera_layout(self, m: str) -> None:
        self.settings.set("camera_layout", m)

    def _remember_map_objects(self, v: str) -> None:
        self.settings.set("map_objects", str(v))

    def _remember_map_home(self, v: bool) -> None:
        self.settings.set("map_home", bool(v))

    def _remember_map_frontiers(self, v: bool) -> None:
        self.settings.set("map_frontiers", bool(v))

    def _remember_map_view_wedge(self, v) -> None:
        self.settings.set("map_view_wedge", v)

    def _remember_map_orientation(self, v: str) -> None:
        self.settings.set("map_orientation", v)

    def _remember_map_camera_inset(self, v) -> None:
        self.settings.set("map_camera_inset", v)

    def _remember_mapping(self) -> None:
        self.settings.set("mapping", self.mapping.to_dict())

    def _on_map_first_data(self) -> None:
        self.show_map_tab(True)

    def _on_stop_button(self) -> None:
        self.stop("STOP button")

    def _on_opening_changed(self) -> None:
        o = self.sender()
        if isinstance(o, Opening):
            self._show_opening(o)

    # -- commands ----------------------------------------------------------------------------------
    def stop(self, reason: str) -> None:
        self.controller.stop(reason)

    def take_control(self) -> None:
        self.controller.take()

    def pad_toggle_control(self, now: float) -> bool:
        """The pad's take / release button, on its press edge: take control while this window does not hold it,
        release it (motion zeroed, as R and the bar's button do) while it does. While a stop is latched the window
        still holds control but cannot drive: the press takes again (clears the stop, as T does), never releases.
        A second press within PAD_TOGGLE_DEBOUNCE_S of the one that acted is ignored, so a bounce cannot take and
        release. Whether it acted."""
        if self._pad_toggle_at is not None and now - self._pad_toggle_at < PAD_TOGGLE_DEBOUNCE_S:
            return False
        self._pad_toggle_at = now
        if self.controller.holds_control and not self.controller.stopped:
            self.release_control()
        else:
            self.take_control()
        return True

    def home(self) -> None:
        self.controller.home()

    def toggle_arm(self) -> None:
        """The ARM / DISARM button: ARM while the robot is not armed (nor asked to be), else DISARM."""
        st = self.controller.arm_status()
        if st is not None:
            self.controller.set_arm(not (st.robot_armed or st.pending))
            self.refresh()

    def release_control(self) -> None:
        self.controller.release()

    def _pad_tooltip(self) -> str:
        """What the Gamepad cell says on hover: the button that takes and releases control, in the chosen label set."""
        button = button_labels(self.settings.get("pad_labels", DEFAULT_LABELS)).get(self.pad_reader.mapping.take,
                                                                                     self.pad_reader.mapping.take)
        return f"{button}: press to take control, press again to release it"

    # -- new connection ----------------------------------------------------------------------------
    def _build_menu(self) -> None:
        menu = self.menuBar().addMenu("&File")
        self.new_connection_action = QAction("New Connection…", self)
        self.new_connection_action.setShortcut(QKeySequence(QKeySequence.StandardKey.New))
        self.new_connection_action.triggered.connect(self.open_new_connection)
        menu.addAction(self.new_connection_action)
        self.lab_cameras_action = QAction("Lab Cameras", self)
        self.lab_cameras_action.setShortcut(QKeySequence("Ctrl+L"))     # Qt's Ctrl is ⌘ on macOS
        self.lab_cameras_action.triggered.connect(self.open_lab_cameras)
        menu.addAction(self.lab_cameras_action)
        menu.addSeparator()
        self.close_action = QAction("Close Window", self)
        self.close_action.setShortcut(QKeySequence(QKeySequence.StandardKey.Close))
        self.close_action.triggered.connect(self.close)
        menu.addAction(self.close_action)
        self._build_edit_menu()

    def _build_edit_menu(self) -> None:
        """Edit: the Map tab's edits of the labelled objects (combine, separate, undo), the same actions as its right-click menu."""
        edit = self.menuBar().addMenu("&Edit")
        for act in self.map_tab.edit_actions:
            edit.addAction(act)

    def open_new_connection(self) -> None:
        """Show the New Connection dialog (one per window). It is modeless and sends nothing to this
        window's robot: the 20 Hz tick, STOP, and control stay as they were."""
        if self._closed:
            return
        dlg = self.new_connection_dialog
        if dlg is None:
            dlg = self.new_connection_dialog = self._new_connection(self)
            dlg.handoff.connect(self._track_opening)
            dlg.finished.connect(self._on_new_connection_closed)
        dlg.show()
        dlg.raise_()
        dlg.activateWindow()

    def open_lab_cameras(self) -> None:
        """Show the lab cameras (cameras.json, read again at each opening) in a window of this process,
        one per console window. It only views: nothing reaches the robot, and the tick goes on."""
        if self._closed:
            return
        win = self.lab_cameras_window
        if win is None:
            win = self.lab_cameras_window = cameras.build_window(cameras.load_cameras(), parent=self)
            win.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
            win.destroyed.connect(self._on_lab_cameras_closed)
            win.resize(1280, 760)
        win.show()
        win.raise_()
        win.activateWindow()

    def _on_lab_cameras_closed(self) -> None:
        self.lab_cameras_window = None

    def _on_new_connection_closed(self, _result: int) -> None:
        dlg, self.new_connection_dialog = self.new_connection_dialog, None
        if dlg is not None:
            dlg.deleteLater()

    def _track_opening(self, opening: Opening) -> None:
        """A window still opening when its dialog closed: progress and failure show in a strip here."""
        opening.setParent(self)
        self.openings.append(opening)
        opening.changed.connect(self._on_opening_changed)
        self._show_opening(opening)

    def _show_opening(self, o: Opening) -> None:
        if o.state == FAILED:
            self.open_notice.hide()
            self.open_failed_notice.show_text(o.text)
        elif o.state == OPEN:
            self.open_notice.show_text(o.text)
            QTimer.singleShot(4000, self.open_notice.hide)
        else:
            self.open_notice.show_text(o.text)
        if o.state in (FAILED, OPEN) and o in self.openings:
            self.openings.remove(o)

    def add_note(self, text: str) -> None:
        self.bus.publish(busmod.session_key("note"), pb.Note(author=self.controller.label, text=text))

    def _set_pad_look(self, layout: str, labels: str) -> None:
        self.settings.set("pad_layout", layout)
        self.settings.set("pad_labels", labels)

    @property
    def input_inhibited(self) -> bool:
        """The Setup tab is for testing the controller and keys: nothing reaches the robot from them."""
        return self.tabs.currentWidget() is self.setup_tab

    def _on_tab_changed(self, _index: int = 0) -> None:
        self.controller.set_input_inhibited(self.input_inhibited)

    def _set_max_speed(self, v: float) -> None:
        self.mixer.max_speed = v
        self.settings.set("max_speed", v)

    # -- the 20 Hz loop ----------------------------------------------------------------------------
    def keyboard_active(self) -> bool:
        return (self.isActiveWindow() and not self.isMinimized()
                and not is_text_entry(QApplication.focusWidget()))

    def _fit_minimum(self) -> None:
        """Never smaller than its widest and tallest tab needs: an explicit minimum below that lets the
        window be squeezed until a tab's controls are drawn over each other."""
        need = self.minimumSizeHint()
        # The safety bar's cells at their smallest, whole (its flags already given way to a "+n"): a robot
        # with an ARM control needs a little more than MIN_WIDTH for them.
        m = self.centralWidget().layout().contentsMargins()
        bar = self.bar.needed_width() + m.left() + m.right()
        size = QSize(max(self.MIN_WIDTH, need.width(), bar), max(self.MIN_HEIGHT, need.height()))
        if size != self.minimumSize():     # only on a change: setMinimumSize can itself post a layout request
            self.setMinimumSize(size)

    def event(self, ev: QEvent) -> bool:
        """What the tabs need changes after construction (fonts and style applied, a tab shown, a box
        gaining lines), so the minimum follows every layout request, not just the first."""
        handled = super().event(ev)
        if ev.type() == QEvent.Type.LayoutRequest and hasattr(self, "tabs"):
            self._fit_minimum()
        return handled

    def window_state(self) -> str:
        """How visible the window is, as far as the operating system's timer throttling cares."""
        if QApplication.applicationState() == Qt.ApplicationState.ApplicationHidden or not self.isVisible():
            return "hidden"
        if self.isMinimized():
            return "minimised"
        return "active" if self.isActiveWindow() else "background"

    def tick(self) -> None:
        now = time.monotonic()
        dt_s, self._last_tick = now - self._last_tick, now
        interval = self.tick_stats.note(now)
        if self.tick_log is not None:
            self.tick_log.note(now, interval, self.window_state(), self.controller.holds_control,
                               self.binding.bound is not None, self.tick_note)
        snap = self.binding.poll()
        self.pad_snapshot = snap
        if self.binding.bound is not None:
            self._pad_was_bound = self.binding.bound.name
            self.pad_notice.hide()
        elif self.binding.unplugged and self._pad_was_bound:
            self.pad_notice.show_text(f"Game controller “{self._pad_was_bound}” unplugged — "
                                      "motion zeroed. Plug it back in to resume.")
            self._pad_was_bound = None
        cmd = self.pad_reader.command(snap) if snap is not None else None
        if snap is None:
            self.pad_reader.reset()
        if self.input_inhibited:
            cmd = None   # still read (edges keep tracking) and drawn, never acted on
        self.pad_engaged = bool(cmd and cmd.engaged)
        if cmd and cmd.stop:
            self.stop("game controller STOP")
        if cmd and cmd.take:
            self.pad_toggle_control(now)
        if cmd and cmd.home:
            self.home()
        self.mixer.apply(self.keyboard, self.keyboard_active(), cmd, dt_s)
        self.controller.tick(now)
        self.ticks += 1
        self.setup_tab.show_snapshot(snap)

    # -- keyboard ----------------------------------------------------------------------------------
    def eventFilter(self, obj: QObject, ev: QEvent) -> bool:
        t = ev.type()
        if t in (QEvent.Type.KeyPress, QEvent.Type.KeyRelease) and isinstance(obj, QWidget) \
                and obj.window() is self:
            return self._key(ev, t == QEvent.Type.KeyPress)
        if t == QEvent.Type.KeyRelease and isinstance(obj, QWidget) and ev.key() in self.motion_keys:
            # An open drop-down, menu or dialog is a window of its own and gets the keys: a driving key let go there is let go.
            self.keyboard.release(self.motion_keys[ev.key()])
            return False
        if obj is self and t in (QEvent.Type.WindowDeactivate, QEvent.Type.Hide):
            self.keyboard.clear()
        return False

    def _key(self, ev: QKeyEvent, down: bool) -> bool:
        key = ev.key()
        mods = ev.modifiers()
        self.keyboard.shift = bool(mods & Qt.KeyboardModifier.ShiftModifier)
        typing = is_text_entry(QApplication.focusWidget())
        if key == K.Key_Escape:
            if down and not ev.isAutoRepeat():
                self.stop("Esc key")
            return True
        if typing:
            if not down and key in self.motion_keys:
                self.keyboard.release(self.motion_keys[key])
            return False
        if key == K.Key_Space:                             # before the modifiers: Stop also with the Alt of a nudge still down
            if down and not ev.isAutoRepeat():
                self.stop("Space key")
            return True
        if mods & (Qt.KeyboardModifier.ControlModifier | Qt.KeyboardModifier.MetaModifier
                   | Qt.KeyboardModifier.AltModifier):
            if not down and key in self.motion_keys:       # a driving key let go while Alt is down is let go all the same
                self.keyboard.release(self.motion_keys[key])
            return False
        if key in self.motion_keys:
            if not ev.isAutoRepeat():
                (self.keyboard.press if down else self.keyboard.release)(self.motion_keys[key])
            return True
        if key in (K.Key_Q, K.Key_E):
            if down:
                self.mixer.nudge_aim(1 if key == K.Key_Q else -1)
            return True
        if key in (K.Key_T, K.Key_R, K.Key_H) and self.input_inhibited:
            return True
        if key == K.Key_T:
            if down and not ev.isAutoRepeat():
                self.take_control()
            return True
        if key == K.Key_R:
            if down and not ev.isAutoRepeat():
                self.release_control()
            return True
        if key == K.Key_H:
            if down and not ev.isAutoRepeat():
                self.home()
            return True
        return False

    def _on_focus_changed(self, _old: QWidget | None, new: QWidget | None) -> None:
        if is_text_entry(new):
            self.keyboard.clear()

    def _on_app_state(self, state: Qt.ApplicationState) -> None:
        if state != Qt.ApplicationState.ApplicationActive:
            self.keyboard.clear()

    def changeEvent(self, ev: QEvent) -> None:
        if ev.type() in (QEvent.Type.ActivationChange, QEvent.Type.WindowStateChange):
            if not self.isActiveWindow() or self.isMinimized():
                self.keyboard.clear()
        super().changeEvent(ev)

    # -- bus ---------------------------------------------------------------------------------------
    def _on_state(self, st: pb.State) -> None:
        self._state, self._state_rx = st, time.monotonic()
        self.state_tab.show_state(st)
        self.map_tab.show_state(st)

    def _on_info(self, info: pb.Info) -> None:
        # Another robot under the same id (its adapter on another machine, or a simulator in place of the real one): which
        # sensors are there is evidence about the robot that gave it, so it is forgotten (docs/console.md)
        before = self._info
        if before is not None and (before.hostname, before.simulated) != (info.hostname, info.simulated):
            self.forget_sensors()
        self._info, self._info_rx = info, time.monotonic()
        self.bar.set_simulated(info.simulated)
        self.map_tab.set_simulated(info.simulated)
        # (a simulator on the lab server announces its streams on its own loopback: they are on the host this window reached)
        self.state_tab.perception.set_cameras({n: reachable_url(u, self.bus.connect) for n, u in info.cameras.items()})
        pane = self.state_tab.perception
        self.map_tab.set_cameras({n: v for n, v in pane.views.items() if n in pane.urls})
        self.state_tab.show_info(info)
        self.show_cli_tab(cli_relay.cli_path(info) is not None)
        self.cli_tab.set_info(info)

    def forget_sensors(self) -> None:
        """Nothing is shown about a sensor until the robot's data says it is there (robo/console/seen.py); this forgets
        what has been seen, so each sensor is shown again by its own first data."""
        self.state_tab.forget()
        self.map_tab.forget_sensors()
        self.tof_state.reset()
        self.rover_view.reset()

    def _on_session(self, s: pb.SessionState) -> None:
        self._session, self._session_rx = s, time.monotonic()

    def _who(self, cs: pb.ControlState) -> str:
        if cs.holder_id == self.controller.id:
            return "this console"
        return f"{cs.holder_label or cs.holder_id} ({role_name(cs.holder_role)})"

    def _on_control(self, cs: pb.ControlState) -> None:
        key = (cs.holder_id, cs.stopped)
        prev = self._last_control
        self._last_control = key
        if prev == key:
            return
        if prev is None:
            prev = ("", False)
        if prev[0] != cs.holder_id:
            if cs.holder_id:
                self.events_tab.add_control(cs, f"{self._who(cs)} holds control")
            else:
                self.events_tab.add_control(cs, "control is free")
        if prev[1] != cs.stopped:
            self.events_tab.add_control(cs, "stop latched: intents are dropped until control is taken"
                                        if cs.stopped else "stop cleared", 2 if cs.stopped else 1)
        self.refresh()

    def _on_stop(self, stop: pb.Stop) -> None:
        now = time.monotonic()
        last = self._last_stop
        if last and last[0] == stop.sender_id and last[1] == stop.reason and now - last[2] < 0.5:
            return
        self._last_stop = (stop.sender_id, stop.reason, now)
        self.events_tab.add_stop(stop, stop.sender_id == self.controller.id)

    def _on_event(self, ev: pb.Event) -> None:
        if ev.code == FIRMWARE_RESTART:
            self.restart_notice.show_text(f"The robot's controller restarted. {ev.text}")
            self._restart_timer.start(RESTART_NOTICE_S * 1000)

    def _on_crash(self, record: dict) -> None:
        where = record.get("function", "?")
        self.crash_notice.show_text(
            f"Internal error recorded: {record.get('type', 'Exception')} in {where}. Control was stopped and "
            f"released. Record: {record.get('path', '')}")
        hdr = pb.Header(source_time_ns=busmod.now_ns())
        self.events_tab.add(hdr, 3, "console", "CRASH", f"{record.get('type')}: {record.get('message', '')}")

    # -- the 10 Hz display refresh -----------------------------------------------------------------
    def refresh(self) -> None:
        now = time.monotonic()
        c = self.controller
        st_age = None if self._state_rx is None else now - self._state_rx
        fresh = st_age is not None and st_age < NO_DATA_S
        st = self._state
        self.bar.set_mode(st.mode if (st and fresh) else None)
        if not fresh:
            self.state_tab.schematic.show_state(None)
        self.bar.set_link(st_age)
        self.state_tab.show_tick(self.tick_stats.summary(now), 1000.0 / INTENT_HZ)
        self.state_tab.show_tof(self.tof_state.store.status(), self.tof_state.present(), self.tof_state.basis())
        lo, hi = float(self.d.power.get("min_v", 0)), float(self.d.power.get("max_v", 0))
        self.bar.set_pack(st.pack_v if st and fresh else None, lo, hi, self.d.power.get("nominal_v"))
        self.bar.set_flags(list(st.flags) if st and fresh else [])

        cs = c.control_state
        cs_age = c.control_age_s(now)
        holding = c.holds_control
        # The Map tab's mapper buttons: exploring is done by the robot as an agent, which takes control only when it
        # is free, so they depend on the robot being there and on who holds control.
        known = cs is not None and cs_age is not None and cs_age <= CONTROL_STALE_S
        self.map_tab.set_control_context(fresh, cs if known else None, holding)
        if self.cli_tab.client is not None:
            self.cli_tab.set_input(*input_state(self._info, cs if known else None, holding, c.id, c.role))
        if cs is None or cs_age is None or cs_age > CONTROL_STALE_S:
            self.bar.set_control("Unknown", "no control state from the robot", theme.MUTED, False)
        elif not cs.holder_id:
            self.bar.set_control("Free", "nobody holds control", theme.MUTED, False)
        elif cs.holder_id == c.id:
            self.bar.set_control("You", f"{role_name(c.role)} · since {_since(cs.held_since_ns)}", theme.OK,
                                 holding)
        else:
            colour = theme.WARN
            self.bar.set_control(cs.holder_label or cs.holder_id,
                                 f"{role_name(cs.holder_role)} · since {_since(cs.held_since_ns)}", colour, False)
        if not holding:
            why = "Take control to home the robot (H)"
        elif cs is not None and cs.stopped:
            why = "A stop is latched: take control again to clear it, then HOME"
        else:
            why = "Take the robot to its home state (H): motion stops and positions return to home"
        self.bar.set_home(c.can_home, why, bool(st and fresh and st.at_home))
        self._refresh_arm(fresh, holding, cs)
        if cs is not None and cs.stopped:
            self.stop_notice.show_text("STOPPED — take control to resume")
        else:
            self.stop_notice.hide()
        if c.wants_control and cs is not None and cs.holder_id and cs.holder_id != c.id:
            self.preempt_notice.show_text(f"Control was taken by {self._who(cs)}. This window is not driving.")
        else:
            self.preempt_notice.hide()

        bound = self.binding.bound
        if bound is not None:
            live = self.pad_engaged
            tip = self._pad_tooltip()
            if tip != self._pad_tip:
                self._pad_tip = tip
                self.bar.pad_cell.setToolTip(tip)
            name = bound.name if len(bound.name) <= 26 else bound.name[:25] + "…"
            if self.input_inhibited:
                self.bar.set_pad(name, "testing — not driving", theme.INFO)
            else:
                self.bar.set_pad(name, "driving" if live else "idle", theme.OK if live else theme.TEXT)
        elif self.binding.unplugged:
            self.bar.set_pad("UNPLUGGED", self.binding.wanted_name or "", theme.BAD)
        else:
            self.bar.set_pad("none bound", "keyboard only · Setup tab", theme.MUTED)

        s_age = None if self._session_rx is None else now - self._session_rx
        if s_age is None or s_age > NO_LOGGER_S:
            self.bar.set_recording("NO LOGGER", theme.WARN, False)
        elif self._session.recording:
            self.bar.set_recording("● REC", theme.BAD, True)
        else:
            self.bar.set_recording("idle — not recording", theme.MUTED, False)
        self.state_tab.perception.tick()
        info = self._info
        self.state_tab.perception.explain(heard=fresh and info is not None, simulated=bool(info and info.simulated),
                                          no_render=self.sim_no_render, host=info.hostname if info else "")
        if self.tabs.currentWidget() is self.map_tab:
            self.map_tab.tick()
        rx = [t for t in (self._state_rx, self._info_rx) if t is not None]
        age = now - max(rx) if rx else None
        self.setup_tab.connection.show_attachment(self._info, age, now - self._started_t, self.bus.connect,
                                                  self.bus.scouting)
        i = self._info
        attachment = (i.hostname if i else "", tuple(i.endpoints) if i else (), bool(i and i.simulated), fresh)
        if attachment != self._attachment:
            self._attachment = attachment
            self.attachment_changed.emit(attachment)
        self._refreshes += 1
        if self.tabs.currentWidget() is self.setup_tab and self._refreshes % 5 == 0:
            self.setup_tab.refresh_pads()

    def _refresh_arm(self, fresh: bool, holding: bool, cs: pb.ControlState | None) -> None:
        """The ARM control shows the robot's word (State.flags ARMED, State.mode), never the setpoint."""
        c = self.controller
        arm = c.arm_status()
        if arm is None:
            return
        robot = arm.robot_armed if fresh else None
        if robot is None:
            state, colour, filled = "NO DATA", theme.BAD, False
        elif robot:
            state, colour, filled = "ARMED", theme.OK, True
        elif arm.pending:
            state, colour, filled = "ARMING…", theme.WARN, False
        else:
            state, colour, filled = "BENCHED", theme.MUTED, False
        arm_next = not (robot or arm.pending)
        reason = f"{arm.reason_code}: {arm.reason}" if arm.reason_code else ""
        if not holding:
            tip = "Take control to arm or disarm the robot"
        elif cs is not None and cs.stopped:
            tip = "A stop is latched (it benched the robot): take control again to clear it, then ARM"
        elif arm.waiting:
            tip = ("Waiting for the robot's State since taking control: until it comes, this window sends "
                   "no arm value and ARM / DISARM wait")
        elif arm.out_of_step and not arm_next:
            tip = ("The robot is armed, but not by this window's last word to its adapter: DISARM sends STOP, "
                   "which benches it")
        elif arm_next:
            tip = ("Arm the robot: it stands, then walks on the motion inputs. Only this button arms; "
                   "no key or pad button does")
        else:
            tip = "Disarm: the robot benches (its run ends; the link commands nothing)"
        mode = f"State: {arm.mode}" if fresh and arm.mode else ""
        tip = "\n".join(t for t in (tip, mode, f"Last bench reason: {reason}" if reason else "") if t)
        self.bar.set_arm(c.can_arm, arm_next, state, colour, filled, tip)
        if arm.self_benched and robot is not True:
            # The event's text says why (bipedd's BENCHED: "the robot is BENCH with ARM held: VERDICT: reason").
            self.bench_notice.show_text("The robot benched itself" + (f" — {arm.reason}" if arm.reason else "")
                                        + ". ARM again to re-arm.")
        else:
            self.bench_notice.hide()

    # -- shutdown ----------------------------------------------------------------------------------
    def shutdown(self) -> None:
        if self._closed:
            return
        self._closed = True
        self.tick_timer.stop()
        self.ui_timer.stop()
        if self.tick_log is not None:
            self.tick_log.close()
        try:
            self.controller.shutdown("console closed")
        finally:
            if self.new_connection_dialog is not None:
                self.new_connection_dialog.reject()
            if self.lab_cameras_window is not None:
                self.lab_cameras_window.close()
            shutdown_history = getattr(self.history_tab, "shutdown", None)
            if shutdown_history is not None:
                shutdown_history()
            self.bridge.close()
            self.cli_tab.close_client()
            self.binding.close()
            self.setup_tab.usb.close()
            self.state_tab.perception.close_streams()
            self.map_tab.close_images()
            app = QApplication.instance()
            if app is not None:
                app.removeEventFilter(self)

    def closeEvent(self, ev) -> None:
        self.shutdown()
        super().closeEvent(ev)
