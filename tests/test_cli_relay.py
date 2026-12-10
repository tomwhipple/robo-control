"""A robot's own text command line on the bus (docs/interfaces.md §12): the keys, the messages, the line rule and
the client. The adapter's side (who may send, the relay to the robot) is tested where it is implemented: the rule in
core/'s lease (core/tests/test_lease.cpp), the relay in the biped's repo (pi/bipedd/tests)."""
import threading
import time
import uuid

import pytest

import robo_v1_pb2 as pb
from robo import bus, cli_relay
from robo.testing.wire import free_port

pytestmark = pytest.mark.timeout(30)


def test_keys_types_and_delivery(monkeypatch):
    monkeypatch.setenv("ROBO_NS", "t42")
    assert bus.cli_in_key("biped") == "t42/robot/biped/cli/in" == bus.robot_key("biped", "cli/in")
    assert bus.cli_out_key("biped") == "t42/robot/biped/cli/out"
    assert bus.topic_of(bus.cli_in_key("biped")) == ("biped", "cli/in")
    assert bus.message_type(bus.cli_in_key("biped")) is pb.CliLine
    assert bus.message_type(bus.cli_out_key("biped")) is pb.CliOutput
    assert "cli/out" in bus.DROP_ON_CONGESTION and "cli/in" not in bus.DROP_ON_CONGESTION   # a typed line is never dropped
    assert not {"cli/in", "cli/out"} & bus.BEST_EFFORT


def test_messages_are_additive_and_round_trip():
    assert pb.ExploreChoice.DESCRIPTOR.fields_by_name["map_id"].number == 8          # untouched
    line = pb.CliLine(controller_id="human-1", line_seq=7, text="tether")
    out = pb.CliOutput(text="tether: commander yes", input=False, controller_id="human-1", line_seq=7)
    for m in (line, out):
        assert type(m).FromString(m.SerializeToString()) == m and "header" in type(m).DESCRIPTOR.fields_by_name


@pytest.mark.parametrize("text,max_len,bad", [
    ("stat", 192, None), ("cal set 3 0.25", None, None), ("x" * 192, 192, None), ("~ !", 5, None),
    ("", 192, "empty"), ("x" * 193, 192, "193 characters"), ("stat\n", None, "0x0a"), ("st\rat", None, "0x0d"),
    ("\x1b[A", None, "0x1b"), ("del\x7f", None, "0x7f"), ("café", None, "0xe9"), ("a\tb", None, "0x09"),
])
def test_line_problem(text, max_len, bad):
    got = cli_relay.line_problem(text, max_len)
    assert (got is None) if bad is None else (bad in got)


def test_max_line_from_info():
    assert cli_relay.max_line(None) is None
    assert cli_relay.max_line(pb.Info()) is None
    assert cli_relay.max_line(pb.Info(limits={"cli_max_line": "192"})) == 192
    assert cli_relay.max_line(pb.Info(limits={"cli_max_line": "many"})) is None


class _StandIn:
    """The adapter's half as tests need it here: answers a line from `human` with its echo and one reply, refuses
    anyone else with CLI_DENIED, and announces its line limit."""

    def __init__(self, b: bus.Bus, robot_id: str) -> None:
        self.b, self.robot_id, self.lines = b, robot_id, []
        b.subscribe(bus.cli_in_key(robot_id), self._line)

    def info(self) -> None:
        self.b.publish(bus.robot_key(self.robot_id, "info"), pb.Info(robot_id=self.robot_id, limits={"cli_max_line": "8"}))

    def _line(self, _key: str, m: pb.CliLine) -> None:
        self.lines.append(m)
        if m.controller_id != "human":
            self.b.publish(bus.robot_key(self.robot_id, "event"), pb.Event(
                severity=pb.SEVERITY_WARNING, code="CLI_DENIED", text=f"{m.controller_id}: does not hold control"))
            return
        for text, is_input in ((m.text, True), (f"? {m.text}", False)):
            self.b.publish(bus.cli_out_key(self.robot_id), pb.CliOutput(
                text=text, input=is_input, controller_id=m.controller_id, line_seq=m.line_seq))


@pytest.fixture
def pair(monkeypatch):
    port = free_port()
    monkeypatch.setenv("ROBO_NS", f"t_cli_{uuid.uuid4().hex[:8]}")
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
    adapter = bus.Bus()
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", "tcp/127.0.0.1:0")
    monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
    client = bus.Bus()
    yield adapter, client
    client.close()
    adapter.close()


def _linked(stand_in: _StandIn, cli: cli_relay.CliClient) -> None:
    """Send until the two sessions have linked (a put before that is lost); then start from a clean record."""
    deadline = time.monotonic() + 10
    while not stand_in.lines and time.monotonic() < deadline:
        cli.send("hello")
        time.sleep(0.1)
    assert stand_in.lines, "the sessions never linked"
    assert cli.wait_for(lambda: len(cli.outputs) >= 2, 5)
    time.sleep(0.2)
    stand_in.lines.clear()
    cli.outputs.clear()


def test_client_sends_lines_and_collects_the_transcript(pair):
    adapter, client = pair
    stand_in = _StandIn(adapter, "biped")
    seen = []
    cli = cli_relay.CliClient(client, "biped", "human", on_output=seen.append)
    _linked(stand_in, cli)
    s1 = cli.send("stat")
    s2 = cli.send("tether")
    assert s2 > s1 > 0
    assert cli.wait_for(lambda: len(cli.outputs) == 4, 5)
    assert [(o.text, o.input, o.line_seq) for o in cli.outputs] == [
        ("stat", True, s1), ("? stat", False, s1), ("tether", True, s2), ("? tether", False, s2)]
    assert [m.line_seq for m in stand_in.lines] == [s1, s2] and seen[-1].text == "? tether"
    assert all(m.header.seq >= 1 and m.header.source_time_ns > 0 for m in stand_in.lines)


def test_client_collects_refusals_and_applies_the_robots_limit(pair):
    adapter, client = pair
    stand_in = _StandIn(adapter, "biped")
    human = cli_relay.CliClient(client, "biped", "human")
    _linked(stand_in, human)
    denied = threading.Event()
    agent = cli_relay.CliClient(client, "biped", "agent", on_denied=lambda _t: denied.set())
    agent.send("run")
    assert denied.wait(5) and agent.denials == ["agent: does not hold control"]
    assert not human.outputs
    stand_in.info()
    assert human.wait_for(lambda: human.info is not None, 5)
    with pytest.raises(ValueError, match="more than the robot's 8"):
        human.send("123456789")
    with pytest.raises(ValueError, match="printable"):
        human.send("stat\n")
    human.send("12345678")
    assert human.wait_for(lambda: len(human.outputs) == 2, 5)


def test_listen_needs_no_description_and_terminal_needs_one(capsys, monkeypatch):
    monkeypatch.setenv("ROBO_ROBOT_PATH_NOSUCH", "/nonexistent")
    assert cli_relay.main(["--robot", "nosuch"]) == cli_relay.USAGE
    assert "--description" in capsys.readouterr().err
    assert cli_relay.main(["--connect", "not a host:port:x", "--listen"]) == cli_relay.USAGE
