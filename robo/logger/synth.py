"""Synthetic sessions for tests and demos: a rover-like robot driven through a short run."""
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
                       t0_ns: int = T0_NS) -> Path:
    """Write one finalised session directory (no bus needed) and return its path."""
    rec = Recorder(_NullBus(), directory, idle_s=1e6, preroll_s=0.0)  # type: ignore[arg-type]
    rec.sessions_dir.mkdir(parents=True, exist_ok=True)
    key = lambda topic: robo_bus.robot_key(robot, topic)  # noqa: E731
    seq = 0

    def put(topic: str, msg: Any, t: int, latency_ns: int = 2_000_000) -> None:
        nonlocal seq
        seq += 1
        msg.header.CopyFrom(_hdr(t, seq))
        rec._handle(key(topic) if not topic.startswith("!") else robo_bus.session_key(topic[1:]), msg, t + latency_ns)

    put("info", pb.Info(robot_id=robot, kind="diff_drive", firmware_version="0.3", description_commit="abc1234",
                        simulated=True, cameras={"front": "http://127.0.0.1:8081/stream"}), t0_ns)
    put("control/request", pb.ControlRequest(controller_id="console", role=pb.ROLE_HUMAN,
                                             action=pb.ControlRequest.ACTION_TAKE, label="console"), t0_ns + 10_000_000)
    put("control/state", pb.ControlState(holder_id="console", holder_role=pb.ROLE_HUMAN, holder_label="console"),
        t0_ns + 20_000_000)
    put("event", pb.Event(severity=pb.SEVERITY_INFO, code="CONTROL_TAKEN", text="console"), t0_ns + 21_000_000)
    put("!note", pb.Note(author="tw", text="demo run start"), t0_ns + 30_000_000)
    n = int(seconds * rate_hz)
    for i in range(n):
        t = t0_ns + 100_000_000 + int(i * 1e9 / rate_hz)
        s = i / rate_hz
        lin = 0.6 * math.sin(s * 0.8) if s < seconds - 2 else 0.0
        ang = 0.4 * math.cos(s * 0.5) if s < seconds - 2 else 0.0
        blocked = 6.0 < s < 7.0
        left = (lin - ang) * 150
        right = (lin + ang) * 150
        put("cmd/intent", pb.Intent(controller_id="console", channels={"linear": lin, "angular": ang, "pan": 90.0}), t)
        put("state", pb.State(
            mode="BLOCKED" if blocked else ("MOVING" if abs(lin) > 0.01 else "IDLE"),
            actuators=[
                pb.Actuator(name="left_wheel", commanded=left, applied=0 if blocked else left * 0.95, active=abs(left) > 1),
                pb.Actuator(name="right_wheel", commanded=right, applied=0 if blocked else right * 0.95, active=abs(right) > 1),
                pb.Actuator(name="pan", commanded=90.0, applied=90.0, measured=90.0 + math.sin(s), has_measured=True, active=False)],
            sensors=[pb.Sensor(name="range", value=60 + 40 * math.sin(s * 0.7), valid=True),
                     pb.Sensor(name="pack", value=11800 - 20 * s, valid=True)],
            pack_v=11.8 - 0.02 * s, flags=["BLOCKED"] if blocked else [],
            loop_time_ms=0.4 + 0.1 * math.sin(s * 3), deadline_misses=0, firmware_link_age_ms=20 + 5 * math.sin(s),
            last_intent_seq=i), t)
        if i % 40 == 0:
            put("info", pb.Info(robot_id=robot, kind="diff_drive", firmware_version="0.3", description_commit="abc1234",
                                simulated=True), t)
        if i == int(6 * rate_hz):
            put("event", pb.Event(severity=pb.SEVERITY_WARNING, code="BLOCKED", text="stand-off"), t)
        if i == int(9 * rate_hz):
            put("cmd/stop", pb.Stop(sender_id="console", reason="demo stop"), t)
            put("event", pb.Event(severity=pb.SEVERITY_ERROR, code="STOP", text="stopped by console"), t + 1_000_000)
    rec.stop = lambda: None  # type: ignore[method-assign]
    sess_dir = rec._sess["dir"] if rec._sess else None
    rec._close_session()
    assert sess_dir is not None
    return Path(sess_dir)
