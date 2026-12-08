"""The biped's schematic: joints grouped as the body from the description, attitude, power, arming; it paints
with any part of the State missing, and never without a painter."""
from __future__ import annotations

import json

import pytest
from PyQt6.QtGui import QImage

import robo_v1_pb2 as pb
from robo.console import schematic
from robo.console.schematic.biped import BipedSchematic, body_groups, tilt_deg
from robo.console.tabs.state import StateTab
from robo.controller import RobotDescription
from robo.testing.fake_biped import DEFAULT_DESCRIPTION as BIPED


@pytest.fixture
def d() -> RobotDescription:
    return RobotDescription.load(BIPED)


def state(d: RobotDescription, *, sensors: dict | None = None, faults=(), flags=("ARMED",), mode="STAND",
          joints: dict | None = None) -> pb.State:
    st = pb.State(mode=mode, flags=list(flags))
    for a in d.actuators:
        st.actuators.add(name=a.name, measured=(joints or {}).get(a.name, 0.0), has_measured=True,
                         active=a.name not in faults)
    for name, v in (sensors if sensors is not None else
                    {"up_x": 0.0, "up_y": 0.0, "up_z": 1.0, "pack": 11.4, "rail": 11.2, "vbat": 11.3,
                     "batt_level": 0.0}).items():
        st.sensors.add(name=name, value=v, valid=True)
    return st


def render(w: BipedSchematic, size=(900, 420)) -> QImage:
    w.resize(*size)
    img = QImage(w.size(), QImage.Format.Format_ARGB32)
    w.render(img)
    return img


def test_the_biped_kind_gets_its_schematic(qtbot, d):
    w = schematic.create(d)
    qtbot.addWidget(w)
    assert isinstance(w, BipedSchematic) and w.measured_only


def test_the_joints_are_grouped_as_the_body(d):
    g = body_groups(d.actuators)
    names = {k: [a.name for a in v] for k, v in g.items()}
    assert names[("", "head")] == ["neck_yaw"]
    assert names[("R", "arm")] == ["R_shoulder", "R_elbow"]
    assert names[("L", "arm")] == ["L_shoulder", "L_elbow"]
    assert names[("R", "leg")] == ["R_hip_yaw", "R_hip_roll", "R_hip_pitch", "R_knee", "R_ankle", "R_ankle_roll"]
    assert names[("L", "leg")] == ["L_hip_yaw", "L_hip_roll", "L_hip_pitch", "L_knee", "L_ankle", "L_ankle_roll"]
    assert sum(len(v) for v in g.values()) == 17


def test_a_joint_the_grouping_does_not_know_still_shows(d):
    raw = json.loads(BIPED.read_text())
    raw["actuators"].append({"name": "R_toe", "unit": "rad", "min": -1, "max": 1})
    g = body_groups(RobotDescription.from_dict(raw).actuators)
    assert g[("R", "leg")][-1].name == "R_toe"


def test_faults_attitude_and_arming_come_from_the_state(qtbot, d):
    w = BipedSchematic(d)
    qtbot.addWidget(w)
    assert w.armed() is None and w.attitude() is None
    w.show_state(state(d, faults=("L_knee",), sensors={"up_x": 0.5, "up_y": 0.0, "up_z": 0.866}))
    assert w.faults() == ["L_knee"] and w.armed() is True
    assert tilt_deg(w.attitude()) == pytest.approx(30.0, abs=0.1)
    w.show_state(state(d, flags=("CAL_OK",), mode="BENCH"))
    assert w.armed() is False


@pytest.mark.parametrize("case", ["no-state", "full", "no-sensors", "fault-and-fall", "only-up", "tiny"])
def test_it_paints_whatever_is_missing(qtbot, d, case):
    w = BipedSchematic(d)
    qtbot.addWidget(w)
    if case == "full":
        w.show_state(state(d, joints={"R_knee": -1.2, "L_hip_pitch": 1.5, "neck_yaw": 0.4}))
    elif case == "no-sensors":
        w.show_state(state(d, sensors={}))
    elif case == "fault-and-fall":
        w.show_state(state(d, faults=("R_elbow", "L_ankle"), mode="FALLEN", flags=("DISARMED_FALL",),
                           sensors={"up_x": 0.9, "up_y": -0.3, "up_z": 0.3, "batt_level": 3.0, "pack": 9.0}))
    elif case == "only-up":
        w.show_state(state(d, sensors={"up_x": 0.0, "up_y": 0.0}))     # no up_z: no attitude
        assert w.attitude() is None
    img = render(w, (420, 300) if case == "tiny" else (900, 420))
    assert not img.isNull()


def test_it_does_not_paint_without_a_painter(qtbot, d):
    """A paint event with nothing to paint on (a window being closed) is ignored, not an error."""
    w = BipedSchematic(d)
    qtbot.addWidget(w)
    w.show_state(state(d))
    w.paintEvent(None)          # not from Qt: QPainter(self) is not active outside a paint event


def test_the_state_table_shows_measured_angles_and_faults(qtbot, d):
    tab = StateTab(d)
    qtbot.addWidget(tab)
    tab.show_state(state(d, faults=("L_knee",), joints={"R_knee": -1.25}))
    row = tab.act_rows["R_knee"]
    assert tab.actuators.item(row, 3).text() == "-1.25"
    assert tab.actuators.isColumnHidden(1) and tab.actuators.isColumnHidden(2), "no commanded or applied angle"
    from robo.console import theme
    assert tab.actuators.item(tab.act_rows["L_knee"], 0).foreground().color() == theme.qc(theme.BAD)
