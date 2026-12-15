"""The mapper's own judgment of each sensor, as MapStatus.sensors carries it (robo-control#205, rover-bot#240).

A mapper that sends no list (an old rover) reads as UNKNOWN for every sensor: nothing here then says anything, and the
console goes by the robot's data alone (#203). NOT_CONFIGURED shows nothing, as #203 decided.
"""
from __future__ import annotations

import robo_v1_pb2 as pb

KIND_TEXT = {pb.SENSOR_GYRO: "gyro", pb.SENSOR_TOF: "time-of-flight", pb.SENSOR_CAMERA: "camera"}
STATE_TEXT = {pb.SENSOR_PRESENT: "present", pb.SENSOR_ABSENT: "ABSENT", pb.SENSOR_FAILED: "FAILED"}
PROBLEMS = (pb.SENSOR_ABSENT, pb.SENSOR_FAILED)
NO_GYRO_TEXT = "NO-GYRO RUN: gyro heading hold, turn limit and tilt stop are off"


def state_of(status: pb.MapStatus | None, kind: int) -> int:
    """The mapper's word on one sensor: a SensorState, SENSOR_STATE_UNKNOWN when it said nothing."""
    if status is not None:
        for s in status.sensors:
            if s.kind == kind:
                return s.state
    return pb.SENSOR_STATE_UNKNOWN


def usable(status: pb.MapStatus | None, kind: int) -> bool:
    """False only when the mapper says the sensor is not there and working; unknown (no word) is not a reason to hide."""
    st = state_of(status, kind)
    return st in (pb.SENSOR_STATE_UNKNOWN, pb.SENSOR_PRESENT)


def no_gyro_run(status: pb.MapStatus | None) -> bool:
    return status is not None and status.no_gyro_run and status.explore_state == pb.EXPLORE_EXPLORING


def lines(status: pb.MapStatus | None) -> list[tuple[str, bool]]:
    """(words, is_a_problem) for each configured sensor, then the no-gyro run's line; nothing for a sensor that is not
    configured or that the mapper did not mention."""
    out: list[tuple[str, bool]] = []
    if status is None:
        return out
    for s in status.sensors:
        if s.state not in STATE_TEXT:
            continue
        text = f"{KIND_TEXT.get(s.kind, 'sensor')}: {STATE_TEXT[s.state]}"
        if s.reason:
            text += f" ({s.reason})"
        out.append((text, s.state in PROBLEMS))
    if no_gyro_run(status):
        out.append((NO_GYRO_TEXT, True))
    return out
