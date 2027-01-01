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


# ---- the figure: the robot posed by its joint angles ----------------------------------------------------------------
import math                                                                         # noqa: E402

from PyQt6.QtGui import QColor                                                      # noqa: E402

from robo.console import theme                                                      # noqa: E402
from robo.console.schematic.biped import Build, skeleton                            # noqa: E402

B = Build()
DEG = math.radians


def near(p, q, tol=1e-6) -> bool:
    return all(abs(a - b) <= tol for a, b in zip(p, q))


def test_all_zeros_is_the_robot_standing_straight_with_its_arms_down():
    s = skeleton({})
    for side, y in (("R", -1), ("L", 1)):
        assert near(s[f"{side}_hip_yaw"], (0, y * 0.042, 0))
        assert near(s[f"{side}_knee"], (0, y * 0.042, -0.20511))
        assert near(s[f"{side}_ankle"], (0, y * 0.042, -0.31511))
        assert s[f"{side}_sole0"][2] == pytest.approx(-0.39147)                 # the torso's origin stands 0.39147 up
        assert near(s[f"{side}_shoulder"], (0, y * 0.10335, 0.14076))
        assert near(s[f"{side}_hand"], (0, y * 0.10335, 0.14076 - 0.320))
    assert s["L_sole0"][0] == pytest.approx(0.075) and s["L_sole2"][0] == pytest.approx(-0.055)    # toe ahead, heel behind
    assert s["L_sole0"][1] > s["L_sole1"][1] and s["R_sole0"][1] < s["R_sole1"][1]                 # outboard is outward
    assert near(s["neck_yaw"], (0, 0, 0.1683)) and s["head4"][2] == pytest.approx(0.2283)
    assert s["nose"][0] > B.head_fwd_m and s["nose"][1] == pytest.approx(0)


def test_each_joints_sign_is_the_bipeds_own():
    """The biped's simulator model's axes, which its bus angles are in (its firmware undoes the servo calibration)."""
    assert skeleton({"R_hip_pitch": DEG(-30)})["R_knee"][0] > 0.05              # negative hip pitch: the thigh forward
    assert skeleton({"R_knee": DEG(-60)})["R_ankle"][0] < -0.09                 # negative knee: flexed, the shin back
    assert skeleton({"R_hip_roll": DEG(20)})["R_ankle"][1] > -0.042             # positive hip roll: toward its left
    assert skeleton({"L_hip_roll": DEG(20)})["L_ankle"][1] > 0.042 + 0.05       # ... which is outward for the left leg
    toes = skeleton({"L_hip_yaw": DEG(30)})
    assert toes["L_sole0"][1] > toes["L_sole3"][1] + 0.03                       # positive hip yaw: the toes turn left
    assert skeleton({"L_ankle": DEG(20)})["L_sole0"][2] < skeleton({})["L_sole0"][2]    # positive ankle: toe down
    roll = skeleton({"L_ankle_roll": DEG(20)})
    assert roll["L_sole0"][2] > roll["L_sole1"][2]                              # positive ankle roll: its left edge up
    assert skeleton({"L_shoulder": DEG(-90)})["L_hand"][0] == pytest.approx(0.320)       # negative shoulder: forward
    assert skeleton({"L_shoulder": DEG(180)})["L_hand"][2] == pytest.approx(0.14076 + 0.320)     # 180: straight up
    fold = skeleton({"R_elbow": DEG(-90)})
    assert fold["R_hand"][0] == pytest.approx(0.160) and fold["R_hand"][2] == pytest.approx(fold["R_elbow"][2])
    assert skeleton({"neck_yaw": DEG(90)})["nose"][1] > 0.04                    # positive neck yaw: the head turns left


def test_a_crouch_keeps_the_sole_level_under_the_hip():
    t = DEG(35)
    s = skeleton({f"{side}_{j}": a for side in "RL" for j, a in (("hip_pitch", -t), ("knee", -2 * t), ("ankle", -t))})
    assert s["L_knee"][0] == pytest.approx(0.110 * math.sin(t))                 # the knee goes forward
    assert s["L_ankle"][0] == pytest.approx(0.0, abs=1e-9)                      # the ankle stays under the hip
    assert s["L_sole0"][2] == pytest.approx(s["L_sole2"][2])                    # toe and heel at one height
    assert s["L_sole0"][2] == pytest.approx(-0.39147 + 2 * 0.110 * (1 - math.cos(t)))    # and the hips come down


def test_the_segment_lengths_are_the_descriptions(d):
    raw = json.loads(BIPED.read_text())
    raw.setdefault("geometry", {}).update({"thigh_m": 0.2, "shin_m": "not a number"})
    b = Build.of(RobotDescription.from_dict(raw).geometry)
    assert b.thigh_m == 0.2 and b.shin_m == B.shin_m and Build.of(None) == B
    assert skeleton({}, b)["L_knee"][2] == pytest.approx(-0.09511 - 0.2)


def posed(qtbot, d, size=(900, 420), **kw) -> BipedSchematic:
    w = BipedSchematic(d)
    qtbot.addWidget(w)
    w.resize(*size)
    w.show_state(state(d, **kw))
    return w


def colour_at(img: QImage, p) -> str:
    return QColor(img.pixel(round(p.x()), round(p.y()))).name()


def test_the_views_front_has_its_right_on_the_left_and_the_side_faces_right(qtbot, d):
    w = posed(qtbot, d, joints={"R_hip_pitch": DEG(-40), "R_knee": DEG(-50), "L_shoulder": DEG(-90)})
    v = w.view_points()
    front, side = v["front"], v["side"]
    assert front["R_hip_yaw"].x() < front["L_hip_yaw"].x()                      # the robot's right is on the viewer's left
    assert front["neck_yaw"].y() < front["R_hip_yaw"].y() < front["R_ankle"].y()            # up is up
    assert side["R_knee"].x() > side["R_hip_pitch"].x()                         # the thigh swung forward is to the right
    assert side["L_hand"].x() > side["L_shoulder"].x() + 50 and abs(side["L_hand"].y() - side["L_shoulder"].y()) < 2
    rect, origin, k = w.views()["side"]
    assert side["L_hand"].x() - side["L_shoulder"].x() == pytest.approx(0.320 * k)           # to scale
    w.show_state(state(d))                                                       # standing: the same scale and origin
    assert w.views()["side"][1:] == (origin, k)


def test_a_joints_dot_says_ok_at_a_limit_fault_or_not_measured(qtbot, d):
    knee = next(a for a in d.actuators if a.name == "R_knee")
    w = posed(qtbot, d, joints={"R_knee": knee.min + 0.01, "L_hip_pitch": DEG(-20)}, faults=("L_knee",))
    assert [w.joint_status(n) for n in ("R_knee", "L_knee", "L_hip_pitch")] == ["limit", "fault", "ok"]
    img, front = render(w), w.view_points()["front"]
    assert colour_at(img, front["R_knee"]) == QColor(theme.WARN).name()
    assert colour_at(img, front["L_knee"]) == QColor(theme.BAD).name()
    assert colour_at(img, front["L_hip_pitch"]) == QColor(theme.APPLIED).name()
    assert "SERVO FAULT" in w.joint_text("L_knee") and "at a limit" in w.joint_text("R_knee")
    assert w.joint_text("L_hip_pitch").startswith("left hip pitch: -20°") and "range -120° to +90°" in w.joint_text("L_hip_pitch")
    assert {name for _p, name in w._dots} == {a.name for a in d.actuators}       # every joint has a dot to point at


def test_without_measured_angles_the_figure_is_faint_and_says_so(qtbot, d):
    w = posed(qtbot, d)
    measured = render(w)
    st = state(d)
    for a in st.actuators:
        a.has_measured = False
    w.show_state(st)
    assert w.angles() == {} and w.joint_status("R_knee") == "unknown"
    blind = render(w)
    assert blind != measured
    assert colour_at(blind, w.view_points()["front"]["R_knee"]) == QColor(theme.PANEL).name()    # a hollow dot
    assert w.pose() == skeleton({})                                              # drawn at zero, and said not to be the pose


def test_a_robot_without_arms_and_head_is_drawn_without_them(qtbot):
    raw = json.loads(BIPED.read_text())
    raw["actuators"] = [a for a in raw["actuators"] if "hip" in a["name"] or "knee" in a["name"] or "ankle" in a["name"]]
    legs = RobotDescription.from_dict(raw)
    w = posed(qtbot, legs)
    assert not any(w.has_arm.values()) and not w.has_head and all(w.has_leg.values())
    full = posed(qtbot, RobotDescription.load(BIPED))
    assert render(w) != render(full)
    assert {name for _p, name in w._dots} == {a.name for a in legs.actuators}


def test_a_joint_the_figure_has_no_place_for_is_named_under_it(qtbot):
    raw = json.loads(BIPED.read_text())
    raw["actuators"].append({"name": "R_toe", "unit": "rad", "min": -1, "max": 1})
    d2 = RobotDescription.from_dict(raw)
    w = posed(qtbot, d2, joints={"R_toe": DEG(10)})
    assert [a.name for a in w.extras()] == ["R_toe"] and w.joint_text("R_toe").startswith("R toe: +10°")
    assert render(w) != render(posed(qtbot, RobotDescription.load(BIPED)))
