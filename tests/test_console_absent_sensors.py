"""The console shows nothing about a sensor that is not there (docs/console.md "A sensor that is not there",
robo-control#203).

A sensor in the robot's description is not proof that it is installed. Each test starts from a description that lists
the sensor and a robot that gives no real data for it, and checks that there is no row, no text, no switch and no
drawing; then that the first real data brings them, that "no reading" is shown from then on, and that another robot
answering under the same id starts over. The biped, whose sensors all report, looks as it did.
"""
import os

import pytest

import robo_v1_pb2 as pb
from robo.console import theme
from robo.console.camera import CameraView
from robo.console.camera_overlay import OverlayState
from robo.console.seen import SensorsSeen
from robo.console.settings import Settings
from robo.console.tabs.map import MapTab
from robo.console.tabs.state import ROWS_SHOWN, StateTab
from robo.console.usb_scan import UsbScanner
from robo.console.window import ConsoleWindow
from robo.testing.fake_biped import DEFAULT_DESCRIPTION as BIPED, FakeBiped
from robo.testing.fake_pad import FakePadBackend
from robo.testing.wire import Wire
from tests.test_schematic import description, state
from tests.test_tof import GEOM, events, frame

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(60)

ROVER = dict(GEOM, range_on="pan", range_sensor_x_m=0.02, slow_cm=80, creep_cm=20)   # lists both range sensors


def with_pack(st: pb.State, volts: float = 11.4) -> pb.State:
    st.sensors.add(name="pack", value=volts, valid=True)
    return st


def shown_rows(t: StateTab) -> list[str]:
    return [t.sensors.item(r, 0).text() for r in range(t.sensors.rowCount()) if not t.sensors.isRowHidden(r)]


def state_tab(qtbot, **geometry) -> tuple[StateTab, CameraView]:
    t = StateTab(description(**(geometry or ROVER)))
    qtbot.addWidget(t)
    t.resize(1200, 700)
    view = t.perception.views["mast"] = CameraView("mast", t.perception.stage)     # a camera with no stream behind it
    t.perception.main_combo.addItem("mast")
    t.perception._arrange()
    t.show()
    return t, view


# ---- the rule, without a window ------------------------------------------------------------------------------------
def test_a_sensor_is_seen_at_its_first_real_reading():
    seen = SensorsSeen({"range_max_cm": 400})
    assert seen.note(None) == set() and "range" not in seen
    for cm in (999.0, None, 0.0, 1500.0):          # the firmware's no echo (valid or not), zero, beyond the reach
        st = state(0, cm)
        st.sensors.add(name="pack", value=0.0, valid=False)
        assert seen.note(st) == set(), cm
    assert seen.note(with_pack(state(0, 999.0))) == {"pack"}, "a sensor with no value for nothing: its first valid reading"
    assert seen.note(with_pack(state(0, 150.0))) == {"range"} and "range" in seen and "pack" in seen
    assert seen.note(with_pack(state(0, None))) == set() and "range" in seen, "seen once, seen for good"
    seen.reset()
    assert "range" not in seen and "pack" not in seen


# ---- the Current state tab -----------------------------------------------------------------------------------------
def test_a_range_sensor_that_never_echoes_has_no_row_no_text_and_no_drawing(qtbot):
    t, view = state_tab(qtbot)
    assert shown_rows(t)[:1] == ["loop time"], "before any State: no sensor is known to be there"
    blank = t.schematic.grab().toImage()
    for cm in (999.0, None):
        t.show_state(with_pack(state(0, cm)))
        assert "range" not in shown_rows(t) and "pack" in shown_rows(t), cm
        assert view.overlay == "", "no RANGE text over the video"
        assert not t.schematic.range_there()
    assert t.sensors.height() == 30 + 26 * len(shown_rows(t)) + 4, "the table is as tall as the rows it shows"
    gone = t.schematic.grab().toImage()
    t.schematic.seen = None                        # the same State drawn as for a sensor that is there
    assert t.schematic.grab().toImage() != gone, "the beam, its rings and 'no echo' are what is left out"
    t.schematic.seen = t.seen
    assert blank.size() == gone.size()


def test_the_range_sensor_appears_with_its_first_echo_and_then_says_no_echo(qtbot):
    t, view = state_tab(qtbot)
    t.show_state(with_pack(state(0, 999.0)))
    without = t.schematic.grab().toImage()
    t.show_state(with_pack(state(0, 150.0)))
    row = t.sensor_rows["range"]
    assert "range" in shown_rows(t) and t.sensors.item(row, 1).text() == "150"
    assert view.overlay == "RANGE  150 cm" and t.schematic.range_there()
    assert t.schematic.grab().toImage() != without
    t.show_state(with_pack(state(0, None)))        # seen once: no echo is now something to show
    assert "range" in shown_rows(t) and t.sensors.item(row, 1).text() == "no reading"
    assert (view.overlay, view.overlay_colour) == ("RANGE  no echo", theme.MUTED)


def test_another_robot_starts_with_no_sensor_seen(qtbot):
    t, view = state_tab(qtbot)
    t.show_state(with_pack(state(20, 150.0)))
    assert "range" in shown_rows(t) and t.schematic.returns
    t.forget()
    assert shown_rows(t)[:1] == ["loop time"] and view.overlay == "" and not t.schematic.returns
    assert not t.schematic.range_there()
    t.show_state(with_pack(state(0, None)))
    assert "range" not in shown_rows(t) and "pack" in shown_rows(t) and view.overlay == ""
    assert t.sensors.item(t.sensor_rows["range"], 1).text() != "150", "the other robot's reading is not kept"
    t.show_state(with_pack(state(0, 90.0)))
    assert "range" in shown_rows(t) and view.overlay.startswith("RANGE  90 cm")


def test_a_schematic_on_its_own_draws_what_the_description_lists(qtbot):
    """The widget without the console's count of sensors (the documents' renders, a test of its geometry) is unchanged."""
    from robo.console.schematic.diff_drive import DiffDriveSchematic
    w = DiffDriveSchematic(description(**ROVER))
    qtbot.addWidget(w)
    assert w.seen is None and w.range_there()


# ---- the map -------------------------------------------------------------------------------------------------------
def test_the_map_shows_nothing_of_either_range_sensor_until_each_gives_data(qtbot):
    from robo.console import tof
    t = MapTab(description(**ROVER))
    qtbot.addWidget(t)
    t.resize(1180, 640)
    t.show()
    st = tof.TofState(t.d.geometry, True)
    t.set_tof_state(st)
    t.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(), state=pb.POSE_TRACKING))
    t.show_state(state(0, 999.0))

    def legend() -> list[str]:
        return [words for _, words in t.canvas.legend_rows()]

    assert t.canvas.cone is None and t.canvas.tof_fan is None and not t.tof_box.isVisible()
    assert not any("sonar" in w or "range sensor" in w for w in legend())
    t.show_state(state(0, 150.0))
    assert t.canvas.cone is not None and "sonar cone" in legend()
    st.add_events(events(frame()))
    assert t.canvas.tof_fan is not None and t.tof_box.isVisible() and any(w.startswith("range sensor") for w in legend())
    t.forget_sensors()                             # another robot answers
    st.reset()
    assert t.canvas.cone is None and t.canvas.tof_fan is None and not t.tof_box.isVisible()
    assert not any("sonar" in w or "range sensor" in w for w in legend())


# ---- the rover's view: no switch until the robot says what it sees ----------------------------------------------------
def test_the_rovers_view_switch_appears_with_the_first_camera_view(qtbot):
    t, _ = state_tab(qtbot)
    m = MapTab(description(**ROVER))
    qtbot.addWidget(m)
    m.show()
    told = []
    ov = OverlayState(True)
    ov.on_present(lambda: told.append(ov.present()))
    t.perception.set_overlay_state(ov)
    m.set_overlay_state(ov)
    assert not ov.present() and not t.perception.overlay_box.isVisible() and not m.overlay_box.isVisible()
    ov.add(pb.CameraView(camera="mast", frame_ns=1, frame_seq=1, image_width=648, image_height=486))
    ov.add(pb.CameraView(camera="mast", frame_ns=2, frame_seq=2, image_width=648, image_height=486))
    assert told == [True] and t.perception.overlay_box.isVisible() and m.overlay_box.isVisible()
    assert ov.applies_to("mast")
    ov.reset()
    assert told == [True, False] and not t.perception.overlay_box.isVisible() and not m.overlay_box.isVisible()
    assert not ov.applies_to("mast") and not ov.store.msgs


# ---- a whole console -----------------------------------------------------------------------------------------------
def open_console(qtbot, wire, tmp_path, robot: str) -> ConsoleWindow:
    win = ConsoleWindow(wire.description, wire.bus(), label="test console", pad_backend=FakePadBackend(),
                        settings=Settings(robot, tmp_path / "cfg"), usb_scanner=UsbScanner(enabled=False))
    win.show()
    qtbot.waitUntil(lambda: win._state is not None and win._info is not None, timeout=8000)
    return win


def close(win: ConsoleWindow) -> None:
    win.shutdown()
    win.close()
    win.deleteLater()


def test_a_rover_whose_range_sensors_are_gone_shows_neither(qtbot, monkeypatch, tmp_path):
    """The rover as it is now: its description lists the sonar and places the time-of-flight sensor, the sonar reports
    no echo and no frame comes. Then each starts to give data; then another robot answers under the same id."""
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    wire = Wire(monkeypatch, no_echo=True).start()
    wire.description.geometry.update(GEOM)
    win = open_console(qtbot, wire, tmp_path, "rover")
    try:
        t, m = win.state_tab, win.map_tab
        qtbot.waitUntil(lambda: "pack" in shown_rows(t), timeout=3000)
        win.refresh()
        assert "range" not in shown_rows(t) and not t.schematic.range_there()
        assert not t.tof_row.isVisible() and not t.perception.tof_box.isVisible() and not m.tof_box.isVisible()
        assert not t.perception.overlay_box.isVisible() and not m.overlay_box.isVisible()
        assert not win.tof_state.present() and m.canvas.cone is None
        assert all(v.overlay == "" for v in t.perception.views.values())

        wire.adapter.no_echo = False
        wire.adapter.set_range(120.0)
        qtbot.waitUntil(lambda: "range" in shown_rows(t), timeout=3000)
        win.tof_state.add_events(events(frame()))
        win.refresh()
        assert t.tof_row.isVisible() and t.perception.tof_box.isVisible() and t.schematic.range_there()
        assert t.schematic.tof_state is win.tof_state and t.schematic.tof_fan() is not None

        wire.adapter.no_echo = True                # the sonar goes quiet before the other robot answers
        qtbot.waitUntil(lambda: t.sensors.item(t.sensor_rows["range"], 1).text() == "no reading", timeout=3000)
        other = pb.Info()
        other.CopyFrom(win._info)
        other.hostname = "another-machine"
        win._on_info(other)
        win.refresh()
        assert "range" not in shown_rows(t) and not t.schematic.range_there() and not win.tof_state.present()
        assert t.schematic.tof_fan() is None
        assert not t.tof_row.isVisible() and not t.perception.tof_box.isVisible() and not m.tof_box.isVisible()
        same = pb.Info()
        same.CopyFrom(other)
        win.tof_state.add_events(events(frame(2_000_000_000)))
        win._on_info(same)                         # the same robot announcing itself again forgets nothing
        win.refresh()
        assert win.tof_state.present() and t.tof_row.isVisible()
    finally:
        close(win)
        wire.close()


def test_the_biped_shows_every_sensor_it_reports(qtbot, monkeypatch, tmp_path):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path / "cfg"))
    wire = Wire(monkeypatch, BIPED, adapter_cls=FakeBiped).start()
    win = open_console(qtbot, wire, tmp_path, "biped")
    try:
        t = win.state_tab
        names = [s.name for s in wire.description.sensors]
        reported = {s.name for s in win._state.sensors if s.valid}
        assert names and reported >= set(names), "the fake biped reports every sensor of its description"
        qtbot.waitUntil(lambda: set(names) <= set(shown_rows(t)), timeout=3000)
        assert shown_rows(t) == names + list(t.extra_rows), "every row, in the description's order, then the console's own"
        assert all(t.sensors.item(t.sensor_rows[n], 1).text() not in ("—", "no reading") for n in names)
        rows = t.sensors.rowCount()
        assert t.sensors.height() == 30 + 26 * min(rows, ROWS_SHOWN) + 4, "the table's height as with every row shown"
        win.refresh()
        assert not t.tof_row.isVisible() and not t.perception.tof_box.isVisible() and not win.map_tab.tof_box.isVisible()
        assert not t.perception.overlay_box.isVisible(), "no mapper says what the biped sees: no Rover's view switch"
    finally:
        close(win)
        wire.close()
