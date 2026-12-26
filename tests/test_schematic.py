"""The differential-drive schematic's picture of range returns in the robot's frame."""
from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo.console.schematic.diff_drive import RETURN_KEEP_S, DiffDriveSchematic
from robo.controller import RobotDescription

ROVER = Path(__file__).resolve().parents[1] / "robo" / "testing" / "fake_rover.json"


def description(**geometry) -> RobotDescription:
    d = json.loads(ROVER.read_text())
    d["geometry"].update(geometry)
    return RobotDescription.from_dict(d)


def state(pan: float, cm: float | None, left: float = 0.0, right: float = 0.0, flags=()) -> pb.State:
    st = pb.State(mode="MOVING" if flags else "IDLE", flags=flags)
    st.actuators.add(name="left_wheel", applied=left)
    st.actuators.add(name="right_wheel", applied=right)
    st.actuators.add(name="pan", commanded=pan, applied=pan, active=True)
    st.sensors.add(name="range", value=cm or 0.0, valid=cm is not None)
    return st


def info(**limits) -> pb.Info:
    """Info.limits is a string map: the adapter copies the firmware's hello line into it verbatim."""
    return pb.Info(limits={k: str(v) for k, v in limits.items()})


@pytest.fixture
def sch(qtbot):
    d = description(range_on="pan", range_sensor_x_m=0.02, pan_zero_deg=0, mast_x_m=0.08)
    w = DiffDriveSchematic(d)
    qtbot.addWidget(w)
    w.now = 100.0
    w.clock = lambda: w.now
    return w


def test_a_return_is_placed_in_the_robot_frame(sch):
    sch.show_state(state(0, 100))
    sch.show_state(state(30, 50))            # 30 degrees to the left
    pts = {round(math.degrees(math.atan2(y, x - 0.08))): (x, y) for x, y, _ in sch.returns_xy()}
    assert pts[0] == pytest.approx((0.08 + 1.02, 0.0))
    assert pts[30] == pytest.approx((0.08 + 0.52 * math.cos(math.radians(30)), 0.52 * math.sin(math.radians(30))))


def test_one_return_per_pan_angle_and_no_echo_clears_it(sch):
    sch.show_state(state(10, 80))
    sch.show_state(state(10.3, 60))          # the same whole degree: the newer reading replaces the older
    assert list(sch.returns.values()) == [(60.0, 100.0)]
    sch.show_state(state(10, None))
    assert sch.returns == {}


def test_returns_go_when_the_robot_moves_or_they_are_old(sch):
    sch.show_state(state(0, 100))
    sch.show_state(state(20, 100))
    sch.show_state(state(40, 100, left=60, right=60))
    assert sch.returns == {}, "after a wheel turns the old returns are in the wrong place"
    sch.show_state(state(0, 100))
    sch.now += RETURN_KEEP_S + 1
    sch.show_state(state(5, 100))
    assert list(sch.returns) == [5]
    assert [round(age) for _, _, age in sch.returns_xy()] == [0]


def test_a_fixed_range_sensor_keeps_no_returns(qtbot):
    w = DiffDriveSchematic(description())
    qtbot.addWidget(w)
    w.show_state(state(90, 100))
    assert w.returns == {} and w.returns_xy() == []


@pytest.mark.parametrize("geometry", [{}, {"range_on": "pan", "range_sensor_x_m": 0.02}])
def test_it_paints(qtbot, geometry):
    w = DiffDriveSchematic(description(**geometry))
    qtbot.addWidget(w)
    w.resize(640, 480)
    for pan, cm in ((60, 30), (90, 30), (120, 250), (150, None)):
        w.show_state(state(pan, cm))
        assert not w.grab().isNull()
    w.show_state(None)
    assert not w.grab().isNull()


def test_the_slow_zone_label_says_what_the_firmware_does(sch):
    """The dashed arc is the edge of the firmware's slow zone, where it caps forward speed; never a
    refusal. Nothing says where it is until an Info (else the description) does."""
    assert sch.slow_zone_label() == ""
    sch.show_info(info(slow_cm=80, creep_cm=10))
    text = sch.slow_zone_label()
    assert text == "forward slows inside 80 cm, creeps inside 10 cm"
    sch.show_state(state(0, 40, flags=["SLOWED"]))  # the label does not change while the cap acts
    assert sch.slow_zone_label() == text
    sch.show_info(info(slow_cm=80))                 # no creep_cm: it says what it knows
    assert sch.slow_zone_label() == "forward slows inside 80 cm"
    sch.show_info(info(slow_cm="not a number"))     # an unreadable limit draws nothing
    assert sch.slow_zone_label() == ""
    sch.show_info(info(slow_cm=0, creep_cm=0))       # nor a zero: never "inside 0 cm"
    assert sch.slow_zone_label() == "" and sch.slow_cm is None and sch.creep_cm is None
    sch.show_info(info(slow_cm=-5))
    assert sch.slow_zone_label() == ""
    sch.show_info(info(slow_cm=80, creep_cm=0))      # a creep at 0 is no creep: it says the rest
    assert sch.slow_zone_label() == "forward slows inside 80 cm"
    sch.show_info(None)
    assert sch.slow_zone_label() == ""


def test_the_slow_zone_comes_from_the_description_until_the_info_says(qtbot):
    w = DiffDriveSchematic(description(slow_cm="70", creep_cm=15))
    qtbot.addWidget(w)
    assert w.slow_zone_label() == "forward slows inside 70 cm, creeps inside 15 cm"
    w.show_info(info(slow_cm=80, creep_cm=10))      # the firmware's word wins over the description's
    assert w.slow_zone_label() == "forward slows inside 80 cm, creeps inside 10 cm"
    w = DiffDriveSchematic(description())            # and with neither, no zone at all
    qtbot.addWidget(w)
    assert w.slow_zone_label() == "" and w.slow_cm is None and w.creep_cm is None
    w = DiffDriveSchematic(description(standoff_cm=80))  # a stand-off is not a zone: never read
    qtbot.addWidget(w)
    assert w.slow_zone_label() == "" and w.slow_cm is None and w.creep_cm is None


def test_the_slow_zone_legend_is_drawn_and_the_arc_has_no_text(sch, monkeypatch):
    from PyQt6.QtGui import QPainter
    texts = []
    orig = QPainter.drawText
    monkeypatch.setattr(QPainter, "drawText", lambda self, *a: (texts.append(a[-1]), orig(self, *a))[1])
    sch.resize(800, 600)
    sch.show_state(state(0, 40))
    sch.grab()
    assert not any("forward" in t for t in texts), texts      # no slow zone known: no legend
    sch.show_info(info(slow_cm=80, creep_cm=10))
    texts.clear()
    sch.grab()
    assert texts.count(sch.slow_zone_label()) == 1       # once, in the legend row, not at the arc


def test_a_capped_reading_says_SLOWED(sch, monkeypatch):
    """SLOWED is the firmware capping forward speed by range: the reading is tagged, in amber not red."""
    from PyQt6.QtGui import QPainter
    texts = []
    orig = QPainter.drawText
    monkeypatch.setattr(QPainter, "drawText", lambda self, *a: (texts.append(a[-1]), orig(self, *a))[1])
    sch.show_info(info(slow_cm=80, creep_cm=10))
    sch.resize(800, 600)
    sch.show_state(state(0, 40))
    sch.grab()
    assert texts.count("40 cm") == 1 and not any("SLOWED" in t or "BLOCKED" in t for t in texts), texts
    sch.show_state(state(0, 40, flags=["SLOWED"]))
    texts.clear()
    sch.grab()
    assert texts.count("40 cm  SLOWED") == 1, texts


# ---- the time-of-flight sensor on the pan head (robo/console/tof.py) -------------------------------------------------
from PyQt6.QtGui import QColor                                                      # noqa: E402

from robo.console import tof                                                        # noqa: E402
from tests.test_tof import GEOM, ZONE, Clock, frame, open_floor                     # noqa: E402


def wall_ahead() -> tof.TofFrame:
    zones = open_floor()
    zones.update({(3, 3): 1000, (3, 4): 1000})      # something standing 1 m straight ahead, floor to both sides
    return frame(zones=zones)


@pytest.fixture
def tsch(qtbot):
    """The rover as it is: the sonar in the description has never given an echo, the head carries the sensor."""
    d = description(**GEOM)
    w = DiffDriveSchematic(d)
    qtbot.addWidget(w)
    w.resize(640, 480)
    w.seen = frozenset()
    w.tof_clock = Clock()
    w.set_tof_state(tof.TofState(d.geometry, True, w.tof_clock))
    w.show_state(state(0, None))
    return w


def colour_at(w, point) -> str:
    return QColor(w.grab().toImage().pixel(round(point.x()), round(point.y()))).name()


def test_the_fan_is_in_the_robots_frame_and_turns_with_the_pan(tsch):
    assert tsch.tof_fan() is None and tsch.tof_ends() == [] and tsch.tof_legend() is None      # no frame yet
    tsch.tof_state.store.add(wall_ahead())
    fan = tsch.tof_fan()
    assert (fan.x, fan.y) == pytest.approx((0.08 + 0.0232, 0.0208)) and fan.yaw == 0.0
    assert [r.kind for r in fan.rays][2:6] == [tof.FLOOR, tof.STANDING, tof.STANDING, tof.FLOOR]
    assert tsch.tof_legend() == (tof.range_colour(1000 * math.cos(0.5 * ZONE)), "range sensor, nearest 1.00 m")
    tsch.show_state(state(90, None))                                # the head turned left
    fan = tsch.tof_fan()
    assert (fan.x, fan.y) == pytest.approx((0.08 - 0.0208, 0.0232)) and fan.yaw == pytest.approx(math.pi / 2)


def test_a_ray_ends_at_its_range_on_the_rings_and_left_is_left(tsch):
    tsch.tof_state.store.add(wall_ahead())
    origin, px_per_cm, length, fan = tsch.tof_layout()
    assert px_per_cm == pytest.approx(length / 400)                 # floor is seen past 2 m: the view is the sensor's reach
    ends = tsch.tof_ends()
    assert len(ends) == 8 and ends[0][0].x() < origin.x() < ends[7][0].x()      # column 0 is drawn on the left
    end, ray = ends[3]
    assert ray.kind == tof.STANDING
    assert math.hypot(end.x() - origin.x(), end.y() - origin.y()) == pytest.approx(100 * ray.dist_m * px_per_cm)
    assert end.y() < origin.y()                                     # ahead is up
    assert colour_at(tsch, end) == QColor(tof.range_colour(ray.dist_m * 1000)).name()

    near = open_floor()
    near.update({(r, c): 300 for r in range(8) for c in range(8)})  # everything 0.3 m away: the view zooms in
    tsch.tof_state.store.add(frame(boot_ns=2_000_000_000, zones=near))
    assert tsch.tof_layout()[1] == pytest.approx(length / 50)


def test_the_fan_goes_with_the_switch_a_stale_frame_and_the_mappers_word_the_board_stays(tsch):
    never = tsch.grab().toImage()
    tsch.tof_state.store.add(wall_ahead())
    drawn = tsch.grab().toImage()
    assert drawn != never

    tsch.tof_state.set_enabled(False)
    off = tsch.grab().toImage()
    assert tsch.tof_fan() is None and off != drawn
    assert off != never, "the sensor's board is drawn once the sensor is there, whatever the switch says"
    tsch.tof_state.set_enabled(True)
    assert tsch.grab().toImage() == drawn

    tsch.tof_clock.t += 2 * tof.STALE_S
    stale = tsch.grab().toImage()
    assert tsch.tof_fan() is None and stale not in (drawn, off, never)          # no fan, and the board is no longer lit

    tsch.tof_state.set_mapper_ok(False)                             # the mapper says the sensor is not there
    assert tsch.grab().toImage() == never


def test_with_the_sonar_drawn_the_fan_reads_on_the_sonars_rings(tsch):
    tsch.seen = None                                                # the sonar is there
    tsch.show_state(state(0, 100))
    tsch.tof_state.store.add(wall_ahead())
    tsch.grab()
    scale = tsch._range_px_per_cm
    assert scale is not None
    origin, px_per_cm, _length, _fan = tsch.tof_layout(scale)
    assert px_per_cm == scale
    end, ray = tsch.tof_ends(scale)[3]
    assert math.hypot(end.x() - origin.x(), end.y() - origin.y()) == pytest.approx(100 * ray.dist_m * scale)
