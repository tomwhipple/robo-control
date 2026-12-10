"""A robot's flight records on the bus (docs/interfaces.md §13): the key, the message and its delivery. The adapter's
side (the UDP listener, who may send) and the export to the robot's own file format are tested where they are
implemented, in the biped's repo (pi/bipedd/tests); that the logger records the topic is tests/test_logger.py's."""
import pytest

import robo_v1_pb2 as pb
from robo import bus

pytestmark = pytest.mark.timeout(30)


def test_key_type_and_delivery(monkeypatch):
    monkeypatch.setenv("ROBO_NS", "t42")
    assert bus.flight_key("biped") == "t42/robot/biped/flight" == bus.robot_key("biped", "flight")
    assert bus.topic_of(bus.flight_key("biped")) == ("biped", "flight")
    assert bus.message_type(bus.flight_key("biped")) is pb.FlightRecord
    # Reliable, but never stalls the adapter that publishes it.
    assert "flight" in bus.DROP_ON_CONGESTION and "flight" not in bus.BEST_EFFORT


def test_message_is_additive_and_carries_every_byte():
    assert pb.CliOutput.DESCRIPTOR.fields_by_name["line_seq"].number == 5          # untouched
    fields = {f.name: (f.number, f.type) for f in pb.FlightRecord.DESCRIPTOR.fields}
    assert fields == {"header": (1, fields["header"][1]), "data": (2, 12), "sender": (3, 9)}   # 12 bytes, 9 string
    raw = bytes(range(256)) + b"\x00\xff" * 100
    m = pb.FlightRecord(header=pb.Header(source_time_ns=1_765_000_000_123_456_789, synced=True, seq=3), data=raw,
                        sender="192.168.2.77:50123")
    back = pb.FlightRecord.FromString(m.SerializeToString())
    assert back == m and back.data == raw and back.header.source_time_ns == 1_765_000_000_123_456_789
