"""The console window: one robot, its safety bar, tabs, and the 20 Hz input/Intent loop on the GUI thread.

The Intent tick runs on a QTimer in the GUI thread on purpose: if the GUI freezes, no Intent goes out
and the firmware's own timeout stops the robot.
"""
from __future__ import annotations

import datetime as dt
import threading
import time

from PyQt6.QtCore import QEvent, QObject, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QKeyEvent
from PyQt6.QtWidgets import (QAbstractSpinBox, QApplication, QComboBox, QLabel, QLineEdit, QMainWindow,
                             QPlainTextEdit, QTabWidget, QTextEdit, QVBoxLayout, QWidget)

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.console import theme
from robo.console import connection as conn
from robo.console.simulator import Simulator
from robo.console.bridge import BusBridge
from robo.console.gamepad import PadBackend, PadMapping, PadReader, open_backend
from robo.console.inputs import InputMixer, KeyboardState
from robo.console.pad_binding import PadBinding
from robo.console.safety_bar import SafetyBar
from robo.console.settings import Settings
from robo.console.tabs.events import EventsTab
from robo.console.tabs.setup import SetupTab
from robo.console.tabs.state import StateTab
from robo.console.usb_scan import UsbScanner
from robo.console.widgets import Notice
from robo.controller import INTENT_HZ, Controller, RobotDescription, role_name

NO_DATA_S = 1.0
NO_LOGGER_S = 3.0
CONTROL_STALE_S = 1.5
UI_REFRESH_MS = 100

K = Qt.Key
MOTION_KEYS = {K.Key_W: "forward", K.Key_Up: "forward", K.Key_S: "back", K.Key_Down: "back",
               K.Key_A: "left", K.Key_Left: "left", K.Key_D: "right", K.Key_Right: "right"}
TEXT_WIDGETS = (QLineEdit, QTextEdit, QPlainTextEdit, QAbstractSpinBox)


def is_text_entry(w: QWidget | None) -> bool:
    if isinstance(w, TEXT_WIDGETS):
        return not getattr(w, "isReadOnly", lambda: False)()
    return isinstance(w, QComboBox) and w.isEditable()


def _since(ns: int) -> str:
    return dt.datetime.fromtimestamp(ns / 1e9).strftime("%H:%M:%S") if ns else ""


class ConsoleWindow(QMainWindow):
    crash_reported = pyqtSignal(dict)
    reconnected = pyqtSignal(str)   # "" on success, else the error
    simulator_ready = pyqtSignal(str, str)   # (endpoint, "") once a simulator runs, else ("", the error)

    def __init__(self, description: RobotDescription, bus: busmod.Bus, *, label: str = "console",
                 pad_backend: PadBackend | None = None, settings: Settings | None = None,
                 controller: Controller | None = None, usb_scanner: UsbScanner | None = None,
                 startup: conn.StartupConnection | None = None, simulator: Simulator | None = None) -> None:
        super().__init__()
        self.d = description
        self.bus = bus
        self.settings = settings or Settings(description.id)
        self.controller = controller or Controller(bus, description, role=pb.ROLE_HUMAN, label=label)
        self.mapping = PadMapping.from_dict(self.settings.get("mapping", {}))
        self.mixer = InputMixer(self.controller, float(self.settings.get("max_speed", 0.6)))
        self.keyboard = KeyboardState()
        self.binding = PadBinding(pad_backend if pad_backend is not None else open_backend(), self.settings,
                                  description.id)
        self.pad_reader = PadReader(self.mapping)
        self.pad_snapshot = None
        self.pad_engaged = False
        self._pad_was_bound: str | None = None
        self._state: pb.State | None = None
        self._state_rx: float | None = None
        self._info: pb.Info | None = None
        self._info_rx: float | None = None
        self._reconnecting = False
        self._starting_sim = False
        self._leaving = ""
        self._switching_sim = False   # from the click until the simulator is attached or the start failed
        self._sim_thread: threading.Thread | None = None
        self.simulator = simulator
        self._attach_t = time.monotonic()
        self._session: pb.SessionState | None = None
        self._session_rx: float | None = None
        self._last_control: tuple | None = None
        self._last_stop: tuple[str, str, float] | None = None
        self._last_tick = time.monotonic()
        self._closed = False
        self.ticks = 0
        self._refreshes = 0

        self.setWindowTitle(f"{description.name} — robo-control")
        self.resize(1440, 900)
        self.setMinimumSize(1180, 760)
        central = QWidget()
        lay = QVBoxLayout(central)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(8)
        self.bar = SafetyBar(description.name, description.id, description.kind)
        lay.addWidget(self.bar)
        self.stop_notice = Notice(theme.BAD, "TAKE CONTROL  (T)")
        self.preempt_notice = Notice(theme.WARN, "TAKE CONTROL  (T)")
        self.pad_notice = Notice(theme.WARN, dismissable=True)
        self.crash_notice = Notice(theme.BAD, dismissable=True)
        self.switch_notice = Notice(theme.INFO)                 # on every tab while a simulator switch is pending
        self.switch_failed_notice = Notice(theme.WARN, dismissable=True)
        for n in (self.switch_notice, self.switch_failed_notice, self.stop_notice, self.preempt_notice,
                  self.pad_notice, self.crash_notice):
            lay.addWidget(n)
        self.stop_notice.action.connect(self.take_control)
        self.preempt_notice.action.connect(self.take_control)

        self.tabs = QTabWidget()
        self.tabs.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.tabs.tabBar().setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.state_tab = StateTab(description, self.settings.get("camera_layout", "inset"))
        self.state_tab.perception.layout_changed.connect(lambda m: self.settings.set("camera_layout", m))
        self.tabs.addTab(self.state_tab, "Current state")
        self.tabs.addTab(self._history_tab(), "History")
        self.events_tab = EventsTab()
        self.events_tab.note_requested.connect(self.add_note)
        self.tabs.addTab(self.events_tab, "Events")
        startup = startup or conn.describe_bus(bus)
        self.setup_tab = SetupTab(self.binding, self.mapping, self.mixer.max_speed, self.controller,
                                  layout=self.settings.get("pad_layout", "xbox"),
                                  labels=self.settings.get("pad_labels", "xbox"), usb_scanner=usb_scanner,
                                  host_text=startup.text, host_launcher_set=startup.source == conn.LAUNCHER,
                                  host_note=startup.note)
        self.setup_tab.connection.apply_requested.connect(self.apply_robot_host)
        self.reconnected.connect(self._on_reconnected)
        self.setup_tab.connection.simulator_requested.connect(self.connect_simulator)
        self.simulator_ready.connect(self._on_simulator_ready)
        self.setup_tab.look_changed.connect(self._set_pad_look)
        self.setup_tab.mapping_changed.connect(lambda: self.settings.set("mapping", self.mapping.to_dict()))
        self.setup_tab.max_speed_changed.connect(self._set_max_speed)
        self.tabs.addTab(self.setup_tab, "Setup")
        lay.addWidget(self.tabs, 1)
        self.setCentralWidget(central)
        self.tabs.currentChanged.connect(self._on_tab_changed)
        self._on_tab_changed()

        self.bar.stop_clicked.connect(lambda: self.stop("STOP button"))
        self.bar.home_clicked.connect(self.home)
        self.bar.take_clicked.connect(self.take_control)
        self.bar.release_clicked.connect(self.release_control)
        self.crash_reported.connect(self._on_crash)

        self.bridge = BusBridge(bus, description.id, self)
        self.bridge.state.connect(self._on_state)
        self.bridge.info.connect(self._on_info)
        self.bridge.event.connect(self.events_tab.add_event)
        self.bridge.control.connect(self._on_control)
        self.bridge.stop.connect(self._on_stop)
        self.bridge.session.connect(self._on_session)
        self.bridge.note.connect(self.events_tab.add_note)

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

    def _history_tab(self) -> QWidget:
        try:
            from robo.console.tabs.history import HistoryTab
            return HistoryTab(self.d, self.bus)
        except Exception as err:  # the History tab is optional; the console must still drive
            lab = QLabel(f"History is not available in this build.\n\n{type(err).__name__}: {err}")
            lab.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lab.setStyleSheet(f"color:{theme.MUTED};")
            lab.setWordWrap(True)
            return lab

    # -- commands ----------------------------------------------------------------------------------
    def stop(self, reason: str) -> None:
        self.controller.stop(reason)

    def take_control(self) -> None:
        self.controller.take()      # a no-op while suspended for a simulator switch

    def home(self) -> None:
        self.controller.home()

    def release_control(self) -> None:
        self.controller.release()

    def connect_simulator(self) -> None:
        """Attach to the simulated robot, starting it first if it is not running. The stack is the one
        `--sim` starts, in this console's bus namespace.

        At the click this console Stops and RELEASEs the robot it has, and refuses TAKE and HOME until the
        switch is over (a strip on every tab says so): starting takes seconds, and control of the old robot
        must not be taken while the operator expects the simulator. The start runs on a thread; the attach
        is then a robot host change (control is never carried across). The saved robot host is left alone.
        If the start fails the console stays released on the old robot and says so."""
        if self._reconnecting or self._starting_sim or self._closed or self.simulator is None:
            return
        self._starting_sim = self._switching_sim = True
        self._leaving = (self._info.hostname if self._info and self._info.hostname else self.d.id)
        self.controller.set_suspended(True)    # TAKE and HOME refuse until the switch is over
        self.switch_failed_notice.hide()
        self.switch_notice.show_text("Switching to the simulator… control is released and TAKE CONTROL / "
                                     "HOME are off until it is attached")
        if self.controller.wants_control or self.controller.holds_control:
            self.controller.shutdown("console switching to the simulator")
        self.setup_tab.connection.set_busy(True, starting_simulator=True)
        sim = self.simulator

        def work() -> None:
            try:
                endpoint, err = sim.start(), ""
            except Exception as e:
                endpoint, err = "", str(e) or type(e).__name__
            try:
                self.simulator_ready.emit(endpoint, err)
            except RuntimeError:  # the window is gone
                pass

        self._sim_thread = threading.Thread(target=work, name="simulator-start", daemon=True)
        self._sim_thread.start()

    def _on_simulator_ready(self, endpoint: str, err: str) -> None:
        self._starting_sim = False
        self.setup_tab.connection.set_busy(False)
        if self._closed:
            return
        if err or self.bus.connect == [endpoint]:
            self._end_switch()
            if err:
                self.setup_tab.connection.set_failed_simulator(err)
                self._say_still_on(f"Could not start the simulator ({err.splitlines()[0] if err else ''})")
            return
        self.apply_robot_host(endpoint, save=False)

    def _end_switch(self) -> None:
        self._switching_sim = False
        self.controller.set_suspended(False)
        self.switch_notice.hide()

    def _say_still_on(self, what: str) -> None:
        self.switch_failed_notice.show_text(
            f"{what} — still on {self._leaving}, control released; TAKE CONTROL to carry on with it")

    def apply_robot_host(self, text: str, *, save: bool = True) -> None:
        """Point the bus at another robot host ("" = find it on the local network), saved per robot.

        Control is never carried across: a console holding it sends Stop, then RELEASE, first. The
        session swap runs on a thread (zenoh.open blocks for about half a second); messages from the old
        session are dropped from here on.
        """
        if self._reconnecting or self._closed:
            return
        endpoint = busmod.robot_endpoint(text)
        if self.controller.wants_control or self.controller.holds_control:
            self.controller.shutdown("console switching robot host")
        if save:
            self.settings.set(conn.HOST_KEY, text or None)
        self._reconnecting = True
        self.setup_tab.connection.set_busy(True)
        self.bridge.expect_generation(self.bus.generation + 1)
        self.controller.forget_robot(self.bus.generation + 1)
        self._forget_robot()

        def work() -> None:
            try:
                self.bus.reconnect([endpoint] if endpoint else None)
                err = ""
            except Exception as e:  # an endpoint Zenoh rejects; the old session is kept
                err = f"{type(e).__name__}: {e}"
            try:
                self.reconnected.emit(err)
            except RuntimeError:  # the window is gone
                pass

        threading.Thread(target=work, name="bus-reconnect", daemon=True).start()

    def _on_reconnected(self, err: str) -> None:
        self._reconnecting = False
        was_switching = self._switching_sim
        self._end_switch()
        self._attach_t = time.monotonic()
        self.setup_tab.connection.set_busy(False)
        if err:
            self.bridge.expect_generation(self.bus.generation)
            self.controller.forget_robot(self.bus.generation)
            self.setup_tab.connection.set_failed(err)
            if was_switching:
                self._say_still_on("Could not attach to the simulator")
        self.refresh()

    def _forget_robot(self) -> None:
        self._state = self._state_rx = None
        self._info = self._info_rx = None
        self._last_control = None
        self.bar.set_simulated(False)
        self.state_tab.clear()
        self.state_tab.perception.clear_cameras()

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

    def tick(self) -> None:
        now = time.monotonic()
        dt_s, self._last_tick = now - self._last_tick, now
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
            self.take_control()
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
            if not down and key in MOTION_KEYS:
                self.keyboard.release(MOTION_KEYS[key])
            return False
        if mods & (Qt.KeyboardModifier.ControlModifier | Qt.KeyboardModifier.MetaModifier
                   | Qt.KeyboardModifier.AltModifier):
            return False
        if key == K.Key_Space:
            if down and not ev.isAutoRepeat():
                self.stop("Space key")
            return True
        if key in MOTION_KEYS:
            if not ev.isAutoRepeat():
                (self.keyboard.press if down else self.keyboard.release)(MOTION_KEYS[key])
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

    def _on_info(self, info: pb.Info) -> None:
        self._info, self._info_rx = info, time.monotonic()
        self.bar.set_simulated(info.simulated)
        self.state_tab.perception.set_cameras(dict(info.cameras))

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
        lo, hi = float(self.d.power.get("min_v", 0)), float(self.d.power.get("max_v", 0))
        self.bar.set_pack(st.pack_v if st and fresh else None, lo, hi, self.d.power.get("nominal_v"))
        self.bar.set_flags(list(st.flags) if st and fresh else [])

        cs = c.control_state
        cs_age = c.control_age_s(now)
        holding = c.holds_control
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
        rx = [t for t in (self._state_rx, self._info_rx) if t is not None]
        self.setup_tab.connection.show_attachment(self._info, now - max(rx) if rx else None,
                                                  now - self._attach_t, self.bus.connect, self.bus.scouting)
        self._refreshes += 1
        if self.tabs.currentWidget() is self.setup_tab and self._refreshes % 5 == 0:
            self.setup_tab.refresh_pads()

    # -- shutdown ----------------------------------------------------------------------------------
    def shutdown(self) -> None:
        if self._closed:
            return
        self._closed = True
        self.tick_timer.stop()
        self.ui_timer.stop()
        try:
            self.controller.shutdown("console closed")
        finally:
            if self.simulator is not None:
                self.simulator.stop()
                if self._sim_thread is not None:
                    self._sim_thread.join(3.0)
            self.bridge.close()
            self.binding.close()
            self.setup_tab.usb.close()
            self.state_tab.perception.close_streams()
            app = QApplication.instance()
            if app is not None:
                app.removeEventFilter(self)

    def closeEvent(self, ev) -> None:
        self.shutdown()
        super().closeEvent(ev)
