"""The mapper's own judgment of each sensor travels in MapStatus.sensors and is shown (robo-control#205).

The schema, `maprun status`, the Map tab's sensor lines and no-gyro mark, and the time-of-flight overlay that needs the
mapper's "present" as well as the data. A mapper that sends no list (an old rover) reads as unknown and changes nothing.
"""
import os
import time

import pytest

import robo_v1_pb2 as pb
from robo import sensorstate
from robo.console import theme, tof
from robo.console.tabs.map import MapTab
from robo.testing.slam_fake import FakeMapper
from robo.testing.wire import Wire
from tests.test_console_absent_sensors import ROVER
from tests.test_maprun import Tool, wait
from tests.test_schematic import description, state
from tests.test_tof import events, frame

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(90)

GYRO_ABSENT = pb.SensorStatus(kind=pb.SENSOR_GYRO, state=pb.SENSOR_ABSENT, reason="no report in 1.5 s")
TOF_PRESENT = pb.SensorStatus(kind=pb.SENSOR_TOF, state=pb.SENSOR_PRESENT)


def status(*sensors: pb.SensorStatus, running: bool = False, no_gyro: bool = False) -> pb.MapStatus:
    return pb.MapStatus(map_id="m", sensors=list(sensors), no_gyro_run=no_gyro,
                        explore_state=pb.EXPLORE_EXPLORING if running else pb.EXPLORE_IDLE)


def test_the_schema_is_additive_and_unknown_is_zero():
    numbers = [f.number for f in pb.MapStatus.DESCRIPTOR.fields]
    assert numbers == sorted(numbers) and numbers[:39] == list(range(1, 40))      # (40 and on: added later)
    ms = pb.MapStatus.DESCRIPTOR.fields_by_name
    assert (ms["sensors"].number, ms["no_gyro_run"].number) == (38, 39)
    for enum in ("SensorKind", "SensorState"):
        assert pb.DESCRIPTOR.enum_types_by_name[enum].values[0].number == 0
    back = pb.MapStatus.FromString(status(GYRO_ABSENT, TOF_PRESENT, running=True, no_gyro=True).SerializeToString())
    assert [(s.kind, s.state, s.reason) for s in back.sensors] == [(pb.SENSOR_GYRO, pb.SENSOR_ABSENT, "no report in 1.5 s"),
                                                                    (pb.SENSOR_TOF, pb.SENSOR_PRESENT, "")]
    assert back.no_gyro_run


def test_an_old_rovers_status_reads_as_unknown_and_says_nothing():
    old = pb.MapStatus.FromString(pb.MapStatus(map_id="m").SerializeToString())
    assert sensorstate.state_of(old, pb.SENSOR_GYRO) == pb.SENSOR_STATE_UNKNOWN
    assert sensorstate.usable(old, pb.SENSOR_TOF) and sensorstate.lines(old) == [] and not sensorstate.no_gyro_run(old)
    assert sensorstate.state_of(None, pb.SENSOR_TOF) == pb.SENSOR_STATE_UNKNOWN


def test_a_sensor_that_is_not_configured_shows_nothing():
    s = status(pb.SensorStatus(kind=pb.SENSOR_TOF, state=pb.SENSOR_NOT_CONFIGURED), GYRO_ABSENT)
    assert [t for t, _ in sensorstate.lines(s)] == ["gyro: ABSENT (no report in 1.5 s)"]
    assert not sensorstate.usable(s, pb.SENSOR_TOF)


# ---- maprun --------------------------------------------------------------------------------------------------------
@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


@pytest.fixture
def mapper(wire):
    m = FakeMapper(wire.bus(), wire.description, speed=6.0).start()
    end = time.monotonic() + 30
    while m.controller.control_state is None and time.monotonic() < end:
        time.sleep(0.05)
    yield m
    m.close()


def test_maprun_status_prints_a_line_per_configured_sensor(wire, mapper):
    mapper.sensors = [GYRO_ABSENT, TOF_PRESENT, pb.SensorStatus(kind=pb.SENSOR_CAMERA, state=pb.SENSOR_NOT_CONFIGURED)]
    time.sleep(2.5)                                       # (the fake publishes on a change, and at least every 2 s)
    code, out = Tool(wire, "status").finish()
    lines = [ln.split("] ", 1)[1] for ln in out.splitlines() if "] sensor " in ln]
    assert code == 0 and lines == ["sensor gyro: ABSENT (no report in 1.5 s)", "sensor time-of-flight: present"], out


def test_maprun_status_of_an_old_rover_prints_no_sensor_line(wire, mapper):
    code, out = Tool(wire, "status").finish()
    assert code == 0 and "sensor " not in out


def test_maprun_marks_a_no_gyro_run(wire, mapper):
    mapper.sensors, mapper.no_gyro_run = [GYRO_ABSENT], True
    assert Tool(wire, "explore", "--time-limit", "300").finish()[0] == 0
    wait(lambda: mapper.state == pb.EXPLORE_EXPLORING, what="exploring")
    time.sleep(1.5)
    code, out = Tool(wire, "status").finish()
    assert code == 0 and "NO-GYRO RUN" in out and "sensor gyro: ABSENT" in out and f"sensor {sensorstate.NO_GYRO_TEXT}" in out, out
    assert Tool(wire, "stop").finish(60)[0] == 0


# ---- the console ---------------------------------------------------------------------------------------------------
def _tab(qtbot) -> tuple[MapTab, tof.TofState]:
    t = MapTab(description(**ROVER))
    qtbot.addWidget(t)
    t.resize(1180, 640)
    t.show()
    st = tof.TofState(t.d.geometry, True)
    t.set_tof_state(st)
    t.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(), state=pb.POSE_TRACKING))
    t.show_state(state(0, 999.0))
    return t, st


def test_the_map_tab_shows_a_missing_gyro_in_the_warning_style_before_a_run(qtbot):
    t, _ = _tab(qtbot)
    assert not t.sensor_note.isVisible()
    t.show_status(status(GYRO_ABSENT, pb.SensorStatus(kind=pb.SENSOR_TOF, state=pb.SENSOR_NOT_CONFIGURED)))
    assert t.sensor_note.isVisible() and "gyro: ABSENT (no report in 1.5 s)" in t.sensor_note.text()
    assert theme.WARN in t.sensor_note.text() and "time-of-flight" not in t.sensor_note.text() and "NO-GYRO" not in t.sensor_note.text()


def test_the_map_tab_marks_a_no_gyro_run_for_as_long_as_it_runs(qtbot):
    t, _ = _tab(qtbot)
    t.show_status(status(GYRO_ABSENT, running=True, no_gyro=True))
    assert "NO-GYRO RUN" in t.sensor_note.text()
    t.show_status(status(GYRO_ABSENT, running=True, no_gyro=True))
    assert "NO-GYRO RUN" in t.sensor_note.text()
    t.show_status(status(GYRO_ABSENT, running=False))
    assert "NO-GYRO RUN" not in t.sensor_note.text() and "ABSENT" in t.sensor_note.text()


def test_the_range_overlay_needs_the_mappers_present_as_well_as_the_data(qtbot):
    t, st = _tab(qtbot)
    st.add_events(events(frame()))
    assert t.canvas.tof_fan is not None and t.tof_box.isVisible()        # an old rover: the data's rule alone
    t.show_status(status(TOF_PRESENT))
    assert t.canvas.tof_fan is not None and t.tof_box.isVisible()
    t.show_status(status(pb.SensorStatus(kind=pb.SENSOR_TOF, state=pb.SENSOR_FAILED, reason="no frame for 3.0 s")))
    assert t.canvas.tof_fan is None and not t.tof_box.isVisible() and "time-of-flight: FAILED" in t.sensor_note.text()
    t.show_status(status(TOF_PRESENT))                                    # it ranges again
    assert t.canvas.tof_fan is not None and t.tof_box.isVisible()
    t.show_status(pb.MapStatus(map_id="m"))                               # a mapper that says nothing: back to the data alone
    assert t.canvas.tof_fan is not None and not t.sensor_note.isVisible()


def test_a_present_word_without_data_draws_nothing(qtbot):
    t, _ = _tab(qtbot)
    t.show_status(status(TOF_PRESENT))
    assert t.canvas.tof_fan is None and not t.tof_box.isVisible()          # #204's rule still holds


# ---- the State tab and the camera overlay (robo-control#205 Next 2) ----------------------------------------------------
def _follow(state: tof.TofState, msg: pb.MapStatus) -> None:
    """What the window does with each MapStatus (ConsoleWindow._tof_follows_mapper), without a window."""
    from robo.console.window import ConsoleWindow
    ConsoleWindow._tof_follows_mapper(type("W", (), {"tof_state": state})(), msg)


def test_the_state_tab_and_the_video_follow_the_mappers_word_on_the_range_sensor(qtbot):
    from robo.console.tabs.state import StateTab
    from tests.test_tof import GEOM, Clock, _view
    clock = Clock()
    state = tof.TofState(GEOM, True, clock)
    tab = StateTab(description(**GEOM))
    qtbot.addWidget(tab)
    tab.show()
    tab.perception.set_tof_state(state)
    state.add_events(events(*[frame(k * 100_000_000, zones={(3, 3): 560}) for k in range(5)]))
    plain = _view(qtbot, tof.TofState(GEOM, True, clock)).grab().toImage()

    def look() -> tuple[bool, bool, bool]:
        tab.show_tof(state.store.status(), state.present())
        return tab.tof_row.isVisible(), tab.perception.tof_box.isVisible(), _view(qtbot, state).grab().toImage() != plain

    assert look() == (True, True, True)                         # no word from a mapper: the data's rule alone
    _follow(state, pb.MapStatus(map_id="m"))
    assert look() == (True, True, True)
    _follow(state, status(TOF_PRESENT))
    assert look() == (True, True, True)
    for st in (pb.SENSOR_FAILED, pb.SENSOR_ABSENT, pb.SENSOR_NOT_CONFIGURED):
        _follow(state, status(pb.SensorStatus(kind=pb.SENSOR_TOF, state=st)))
        assert look() == (False, False, False), st              # the line, the switch and the drawing all go
        assert state.fan(0.0, 0.0, 0.0, 0.0) is None
    _follow(state, status(GYRO_ABSENT))                         # a word about the gyro only: the sensor is not judged
    assert look() == (True, True, True)
    _follow(state, status(pb.SensorStatus(kind=pb.SENSOR_TOF, state=pb.SENSOR_FAILED)))
    state.reset()                                               # another robot answers: back to its data
    assert state.mapper_ok and not state.present()
    state.add_events(events(frame(9_000_000_000)))
    assert state.present()


def test_the_mappers_word_does_not_conjure_a_sensor_without_data():
    state = tof.TofState({}, True)
    _follow(state, status(TOF_PRESENT))
    assert not state.present()
