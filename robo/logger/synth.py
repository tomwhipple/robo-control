"""Synthetic sessions for tests and demos: a rover-like robot driven through a short run, optionally seen by a lab
camera's tag service (docs/lab-tags.md)."""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo.logger.recorder import Recorder

T0_NS = 1_795_000_000_000_000_000


class _NullBus:
    def subscribe(self, *a: Any, **k: Any) -> None: ...
    def publish(self, *a: Any, **k: Any) -> None: ...


def _hdr(t: int, seq: int) -> pb.Header:
    return pb.Header(source_time_ns=t, synced=True, seq=seq)


def write_demo_session(directory: str | Path, robot: str = "rover", seconds: float = 12.0, rate_hz: float = 20.0,
                       t0_ns: int = T0_NS, lab: bool = False, slam: bool = False) -> Path:
    """Write one finalised session directory (no bus needed) and return its path.

    `lab`: the tag service's messages too (`lab_messages`), the robot driving one lap of a circle in the lab frame.
    `slam`: the robot's own pose and map too (robo/testing/slam_fake.py: a small room, stations, keyframes, objects)."""
    rec = Recorder(_NullBus(), directory, idle_s=1e6, preroll_s=0.0)  # type: ignore[arg-type]
    rec.sessions_dir.mkdir(parents=True, exist_ok=True)
    key = lambda topic: robo_bus.robot_key(robot, topic)  # noqa: E731
    seq = 0

    def put_key(k: str, msg: Any, t: int, latency_ns: int = 2_000_000) -> None:
        nonlocal seq
        seq += 1
        msg.header.CopyFrom(_hdr(t, seq))
        rec._handle(k, msg, t + latency_ns)

    def put(topic: str, msg: Any, t: int, latency_ns: int = 2_000_000) -> None:
        put_key(key(topic) if not topic.startswith("!") else robo_bus.session_key(topic[1:]), msg, t, latency_ns)

    put("info", pb.Info(robot_id=robot, kind="diff_drive", firmware_version="0.3", description_commit="abc1234",
                        simulated=True, cameras={"front": "http://127.0.0.1:8081/stream"}), t0_ns)
    put("control/request", pb.ControlRequest(controller_id="console", role=pb.ROLE_HUMAN,
                                             action=pb.ControlRequest.ACTION_TAKE, label="console"), t0_ns + 10_000_000)
    put("control/state", pb.ControlState(holder_id="console", holder_role=pb.ROLE_HUMAN, holder_label="console"),
        t0_ns + 20_000_000)
    put("event", pb.Event(severity=pb.SEVERITY_INFO, code="CONTROL_TAKEN", text="console"), t0_ns + 21_000_000)
    put("!note", pb.Note(author="tw", text="demo run start"), t0_ns + 30_000_000)
    n = int(seconds * rate_hz)
    extra = lab_messages(robot, t0_ns + 100_000_000, seconds) if lab else []
    if slam:
        from robo.testing.slam_fake import FakeSlam
        extra = sorted(extra + FakeSlam(robot).messages(seconds, t0_ns + 100_000_000, full_period_s=seconds / 3,
                                                        snapshot_period_s=seconds / 3), key=lambda m: m[2])
    lab_msgs = iter(extra)
    pending = next(lab_msgs, None)
    for i in range(n):
        t = t0_ns + 100_000_000 + int(i * 1e9 / rate_hz)
        s = i / rate_hz
        lin = 0.6 * math.sin(s * 0.8) if s < seconds - 2 else 0.0
        ang = 0.4 * math.cos(s * 0.5) if s < seconds - 2 else 0.0
        left = (lin - ang) * 150
        right = (lin + ang) * 150
        rng_cm = 60 + 40 * math.sin(s * 0.7)
        # The firmware's range cap (its rover_core.h): inside SLOW_CM a net-forward command is scaled so
        # the larger wheel is at most a cap that falls from PWM_MAX at SLOW_CM to CREEP_PWM at CREEP_CM.
        # It is a SLOWED flag, not a fault, and makes no event.
        cap = (150.0 if rng_cm >= 80 else
               60.0 if rng_cm < 10 else 60.0 + 90.0 * (rng_cm - 10.0) / 70.0)
        scale = min(1.0, cap / max(abs(left), abs(right))) if left + right > 0 else 1.0
        slowed = scale < 1.0
        while pending is not None and pending[2] <= t:
            put_key(*pending, latency_ns=30_000_000)
            pending = next(lab_msgs, None)
        put("cmd/intent", pb.Intent(controller_id="console", channels={"linear": lin, "angular": ang, "pan": 0.0}), t)
        put("state", pb.State(
            mode="MOVING" if abs(lin) > 0.01 else "IDLE",
            actuators=[
                pb.Actuator(name="left_wheel", commanded=left, applied=left * 0.95 * scale, active=abs(left) > 1),
                pb.Actuator(name="right_wheel", commanded=right, applied=right * 0.95 * scale, active=abs(right) > 1),
                pb.Actuator(name="pan", commanded=0.0, applied=0.0, measured=math.sin(s), has_measured=True, active=False)],
            sensors=[pb.Sensor(name="range", value=rng_cm, valid=True),
                     pb.Sensor(name="pack", value=11800 - 20 * s, valid=True)],
            pack_v=11.8 - 0.02 * s, flags=["SLOWED"] if slowed else [],
            loop_time_ms=0.4 + 0.1 * math.sin(s * 3), deadline_misses=0, firmware_link_age_ms=20 + 5 * math.sin(s),
            last_intent_seq=i), t)
        if i % 40 == 0:
            put("info", pb.Info(robot_id=robot, kind="diff_drive", firmware_version="0.3", description_commit="abc1234",
                                simulated=True), t)
        if i == int(9 * rate_hz):
            put("cmd/stop", pb.Stop(sender_id="console", reason="demo stop"), t)
            put("event", pb.Event(severity=pb.SEVERITY_ERROR, code="STOP", text="stopped by console"), t + 1_000_000)
    while pending is not None:
        put_key(*pending, latency_ns=30_000_000)
        pending = next(lab_msgs, None)
    rec.stop = lambda: None  # type: ignore[method-assign]
    sess_dir = rec._sess["dir"] if rec._sess else None
    rec._close_session()
    assert sess_dir is not None
    return Path(sess_dir)


LAB_RATE_HZ = 5.0
LAB_CIRCLE = (0.0, 0.7, 0.5)                 # centre x, y and radius (m) of the synthetic robot's lap
LAB_CAMERA_AT = (0.0, -0.9, 1.3)              # the synthetic camera, behind tag 20
LAB_AMBIGUOUS = (7, 23, 41)                   # pose indices published `ambiguous`


def lab_messages(robot: str, t0_ns: int, seconds: float, camera: str = "emeet") -> list[tuple[str, Any, int]]:
    """(key, message, source time) of a tag service watching `robot` drive one lap of LAB_CIRCLE counter-clockwise at
    LAB_RATE_HZ: `calibrated: false` for the first third, the camera not located from 40 % to 55 % of the run (no
    poses then), and the poses LAB_AMBIGUOUS `ambiguous`. Every frame gives a LabTags; a located one a LabPose too."""
    cx, cy, r = LAB_CIRCLE
    out: list[tuple[str, Any, int]] = []
    n = int(seconds * LAB_RATE_HZ)
    pose = 0
    for i in range(n):
        s = i / LAB_RATE_HZ
        t = t0_ns + int(i * 1e9 / LAB_RATE_HZ) + 1_000_000
        a = 2 * math.pi * s / seconds - math.pi / 2  # starts at the bottom of the circle, heading +x
        x, y = cx + r * math.cos(a), cy + r * math.sin(a)
        calibrated = s >= seconds / 3
        located = not (0.4 * seconds <= s < 0.55 * seconds)
        tags = pb.LabTags(camera=camera, located=located, calibrated=calibrated, width=1280, height=720,
                          process_ms=18.0, skipped=1 if i % 10 == 9 else 0, timestamp_source="receipt",
                          tags=[pb.LabTag(id=30, role=f"robot:{robot}", cx_px=640 + 300 * x, cy_px=500 - 200 * y,
                                          size_px=32)])
        if located:
            tags.tags.insert(0, pb.LabTag(id=20, role="reference", cx_px=640, cy_px=560, size_px=48))
            tags.camera_x_m, tags.camera_y_m, tags.camera_z_m = LAB_CAMERA_AT
            tags.reference_rms_px = 0.4
        out.append((robo_bus.lab_tags_key(camera), tags, t))
        if not located:
            continue
        yaw = math.degrees(a + math.pi / 2)
        yaw = (yaw + 180) % 360 - 180
        h = math.radians(yaw) / 2
        out.append((robo_bus.lab_pose_key(robot), pb.LabPose(
            robot_id=robot, camera=camera, x_m=x, y_m=y, z_m=0.0, qw=math.cos(h), qz=math.sin(h), yaw_deg=yaw,
            tag_ids=[30], rms_px=0.6, ambiguous=pose in LAB_AMBIGUOUS, reference_ids=[20], reference_age_s=0.0,
            calibrated=calibrated, timestamp_source="receipt"), t))
        pose += 1
    return out
