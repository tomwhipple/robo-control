"""What a robot believes it sees, on the bus (docs/interfaces.md section 14): the key, the message, its delivery, its size."""
import pytest

import robo_v1_pb2 as pb
from robo import bus

pytestmark = pytest.mark.timeout(30)


def test_key_type_and_delivery(monkeypatch):
    monkeypatch.setenv("ROBO_NS", "t42")
    assert bus.map_camera_view_key("rover") == "t42/robot/rover/map/camera_view" == bus.robot_key("rover", "map/camera_view")
    assert bus.topic_of(bus.map_camera_view_key("rover")) == ("rover", "map/camera_view")
    assert bus.message_type(bus.map_camera_view_key("rover")) is pb.CameraView
    assert "map/camera_view" in bus.DROP_ON_CONGESTION and "map/camera_view" not in bus.BEST_EFFORT


def test_message_is_additive_and_round_trips():
    assert pb.FlightRecord.DESCRIPTOR.fields_by_name["sender"].number == 3        # untouched
    names = {f.name: f.number for f in pb.CameraView.DESCRIPTOR.fields}
    assert names["frame_ns"] == 3 and names["band_state"] == 17 and names["stop"] == 27 and names["exposure_gain"] == 30
    assert [(v.name, v.number) for v in pb.CameraBandState.DESCRIPTOR.values] == [
        ("CAMERA_BAND_NOT_DECIDED", 0), ("CAMERA_BAND_UNKNOWN", 1), ("CAMERA_BAND_CLEAR", 2), ("CAMERA_BAND_FOOT", 3)]
    m = pb.CameraView(header=pb.Header(source_time_ns=1_765_000_000_123_456_789, synced=True, seq=3), camera="mast",
                      frame_ns=1_765_000_000_000_000_000, frame_clock=pb.TIME_BASE_UTC, frame_seq=41, image_width=648,
                      image_height=486, band_state=bytes([2, 3]), band_row=[300, -1], band_range_mm=[1500, -1])
    m.stop.rule = pb.CAMERA_STOP_NEAR
    m.stop.remembered.add(range_mm=420, visible=True, line=[1, 2, 3, 4])
    back = pb.CameraView.FromString(m.SerializeToString())
    assert back == m and list(back.band_row) == [300, -1] and back.stop.remembered[0].range_mm == 420
