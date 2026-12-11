"""The agent interface (docs/agent.md): the MCP protocol, and its safety rules on the wire against the
fake adapter. What the adapter receives is the evidence: takes, intents, stops, releases."""
import io
import json
import subprocess
import sys
import threading
import time

import pytest

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.agent import mcp
from robo.agent.client import Client, result_text
from robo.agent.interface import AgentInterface, Bus
from robo.controller import INTENT_HZ, Controller
from robo.testing.fake_adapter import DEFAULT_DESCRIPTION
from robo.testing import mjpeg_source
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(60)
PERIOD = 1.0 / INTENT_HZ


def wait(pred, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.01)
    return pred()


# -- the protocol -----------------------------------------------------------------------------------

def echo_server():
    started = threading.Event()

    def echo(args, call):
        return mcp.Result([mcp.text(args.get("say", ""))], structured={"said": args.get("say", "")})

    def slow(args, call):
        started.set()
        call.cancelled.wait(5)
        return mcp.Result([mcp.text("cancelled" if call.cancelled.is_set() else "finished")])

    def broken(args, call):
        raise mcp.ToolError("it broke")

    tools = [
        mcp.Tool("echo", "Echo", "says it back", {"type": "object", "properties": {
            "say": {"type": "string"}, "n": {"type": "integer", "minimum": 1, "maximum": 3}},
            "required": ["say"], "additionalProperties": False}, echo),
        mcp.Tool("slow", "Slow", "waits", {"type": "object", "properties": {}}, slow),
        mcp.Tool("broken", "Broken", "fails", {"type": "object", "properties": {}}, broken),
    ]
    return mcp.Server("test", "1", tools, instructions="be nice"), started


def converse(server, messages):
    lines = "".join((m if isinstance(m, str) else json.dumps(m)) + "\n" for m in messages)
    out = io.StringIO()
    server.serve(io.StringIO(lines), out)
    return [json.loads(line) for line in out.getvalue().splitlines()]


def req(rid, method, params=None):
    m = {"jsonrpc": "2.0", "id": rid, "method": method}
    if params is not None:
        m["params"] = params
    return m


def test_protocol_handshake_tools_and_errors():
    server, _ = echo_server()
    replies = converse(server, [
        req(1, "initialize", {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "t"}}),
        {"jsonrpc": "2.0", "method": "notifications/initialized"},
        req(2, "ping"),
        req(3, "tools/list"),
        req(4, "tools/call", {"name": "echo", "arguments": {"say": "hi"}}),
        req(5, "tools/call", {"name": "echo", "arguments": {"say": 3}}),
        req(6, "tools/call", {"name": "echo", "arguments": {"say": "x", "n": 9}}),
        req(7, "tools/call", {"name": "echo", "arguments": {"say": "x", "extra": 1}}),
        req(8, "tools/call", {"name": "nope", "arguments": {}}),
        req(9, "tools/call", {"name": "broken"}),
        req(10, "resources/list"),
        "{not json",
        [req(11, "ping"), req(12, "tools/call", {"name": "echo", "arguments": {"say": "batched"}})],
    ])
    by_id = {r.get("id"): r for r in replies if isinstance(r, dict)}
    init = by_id[1]["result"]
    assert init["protocolVersion"] == "2025-06-18"
    assert init["capabilities"] == {"tools": {"listChanged": False}}
    assert init["serverInfo"] == {"name": "test", "version": "1"} and init["instructions"] == "be nice"
    assert server.client_info == {"name": "t"}
    assert by_id[2]["result"] == {}
    tools = by_id[3]["result"]["tools"]
    assert [t["name"] for t in tools] == ["echo", "slow", "broken"]
    assert tools[0]["inputSchema"]["required"] == ["say"] and tools[0]["annotations"]["readOnlyHint"] is True
    assert by_id[4]["result"] == {"content": [{"type": "text", "text": "hi"}], "isError": False,
                                  "structuredContent": {"said": "hi"}}
    for rid, words in ((5, "'say' must be a string"), (6, "'n' must be at most 3"), (7, "unknown argument 'extra'"),
                       (9, "it broke")):
        assert by_id[rid]["result"]["isError"] is True and words in by_id[rid]["result"]["content"][0]["text"]
    assert by_id[8]["error"]["code"] == mcp.INVALID_PARAMS
    assert by_id[10]["error"]["code"] == mcp.METHOD_NOT_FOUND
    assert by_id[None]["error"]["code"] == mcp.PARSE_ERROR
    batch = next(r for r in replies if isinstance(r, list))
    assert [b["id"] for b in batch] == [11, 12] and batch[1]["result"]["content"][0]["text"] == "batched"
    assert len([r for r in replies if isinstance(r, dict) and "id" not in r]) == 0, "a notification was answered"


def test_protocol_version_negotiation_falls_back_to_the_newest():
    server, _ = echo_server()
    [r] = converse(server, [req(1, "initialize", {"protocolVersion": "1999-01-01", "capabilities": {}})])
    assert r["result"]["protocolVersion"] == mcp.PROTOCOL_VERSIONS[0]


def test_a_cancelled_call_ends_and_gets_no_response():
    server, started = echo_server()
    r, w = io.StringIO(), io.StringIO()
    server._out = w
    assert server.handle(req(1, "tools/call", {"name": "slow"})) is None
    assert started.wait(2)
    server.handle({"jsonrpc": "2.0", "method": "notifications/cancelled", "params": {"requestId": 1}})
    for t in server._threads:
        t.join(2)
    assert w.getvalue() == ""


# -- the tools on the wire --------------------------------------------------------------------------

@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


def agent_on(wire, **kw) -> AgentInterface:
    a = AgentInterface(Bus(mode="env"), label="test agent", descriptions=[DEFAULT_DESCRIPTION], **kw)
    wire.agents = getattr(wire, "agents", []) + [a]
    return a


@pytest.fixture
def agent(wire):
    a = agent_on(wire)
    a.link("rover")          # discovered: the robot's Info comes every 2 s
    assert wait(lambda: a.link("rover").controller.control_state is not None, 5)
    yield a
    a.close()


def call(agent, tool, args=None, cancelled=None):
    fn = {t.name: t.handler for t in agent.tools()}[tool]
    c = mcp.Call(request_id=1)
    if cancelled is not None:
        c.cancelled = cancelled
    try:
        return fn(args or {}, c)
    except mcp.ToolError as err:
        return mcp.Result([mcp.text(str(err))], is_error=True)


def body(result) -> str:
    return "\n".join(c["text"] for c in result.content if c["type"] == "text")


def from_agent(wire, agent, topic):
    rid = agent.link("rover").controller.id
    out = []
    for r in list(wire.adapter.received):
        if r.topic != topic:
            continue
        sender = getattr(r.msg, "controller_id", None) or getattr(r.msg, "sender_id", None)
        if sender == rid:
            out.append(r)
    return out


def human(wire, label="console") -> Controller:
    c = Controller(wire.bus(), wire.description, role=pb.ROLE_HUMAN, label=label)
    assert wait(lambda: c.control_state is not None and c.state is not None, 5)
    return c


def test_list_and_read_state(wire, agent):
    r = call(agent, "list_robots")
    assert not r.is_error
    [robot] = r.structured["robots"]
    assert robot["id"] == "rover" and robot["simulated"] and robot["drivable"]
    assert "SIMULATED" in body(r) and "NOT RECORDED" in body(r)
    s = call(agent, "read_state", {"robot": "rover"})
    assert s.structured["state"]["mode"] == "IDLE" and s.structured["state"]["sensors"]["range"] == 250
    assert s.structured["control"]["holder"] is None
    assert call(agent, "read_state", {"robot": "nope"}).is_error
    # Reading sends nothing that commands the robot.
    assert not from_agent(wire, agent, "control/request") and not from_agent(wire, agent, "cmd/intent")


def test_drive_takes_drives_for_the_time_given_then_zero_and_release(wire, agent):
    call(agent, "read_state", {"robot": "rover"})       # discovery first: the robot's Info comes every 2 s
    t0 = time.monotonic()
    r = call(agent, "drive", {"robot": "rover", "linear": 0.4, "angular": 0.1, "seconds": 1.0})
    took = time.monotonic() - t0
    assert not r.is_error and r.structured["outcome"] == "done", body(r)
    assert 1.0 <= took < 3.0
    reqs = [x.msg for x in from_agent(wire, agent, "control/request")]
    assert [(q.action, q.role) for q in reqs] == [(pb.ControlRequest.ACTION_TAKE, pb.ROLE_AGENT),
                                                 (pb.ControlRequest.ACTION_RELEASE, pb.ROLE_AGENT)]
    relayed = [x for x in wire.adapter.relayed if x.controller_id == agent.link("rover").controller.id]
    moving = [x for x in relayed if x.channels.get("linear")]
    assert relayed[0].channels["linear"] == 0, "the first Intent after a take is zero (re-arm rule)"
    assert relayed[-1].channels["linear"] == 0 and relayed[-1].channels["angular"] == 0
    assert all(abs(x.channels["linear"] - 0.4) < 1e-6 for x in moving)
    span = moving[-1].t - moving[0].t
    assert 0.75 < span < 1.25, span
    assert 12 <= len(moving) <= 21, len(moving)
    assert wait(lambda: wire.adapter.holder_id == "")


def test_drive_is_capped(wire, agent):
    r = call(agent, "drive", {"robot": "rover", "linear": 1.0, "angular": -1.0, "seconds": 0.3})
    assert "capped" in body(r)
    relayed = [x for x in wire.adapter.relayed if x.controller_id == agent.link("rover").controller.id]
    assert max(abs(x.channels["linear"]) for x in relayed) <= 0.5 + 1e-6
    assert max(abs(x.channels["angular"]) for x in relayed) <= 0.6 + 1e-6


def test_a_human_take_pre_empts_a_drive_within_one_command_period(wire, agent):
    results = {}
    th = threading.Thread(target=lambda: results.setdefault("r", call(agent, "drive", {
        "robot": "rover", "linear": 0.3, "seconds": 5.0})))
    th.start()
    aid = lambda: agent.link("rover").controller.id  # noqa: E731
    assert wait(lambda: wire.adapter.holder_id == aid() and len(wire.adapter.relayed) > 5, 10)
    h = human(wire)
    h.take()
    assert wait(lambda: wire.adapter.holder_id == h.id)
    t_grant = next(r.t for r in wire.adapter.received if r.topic == "control/request" and r.msg.controller_id == h.id)
    for _ in range(10):
        h.tick()
        time.sleep(PERIOD)
    th.join(5)
    r = results["r"]
    assert r.is_error and r.structured["outcome"] == "preempted" and "console (human)" in body(r)
    assert r.structured["ran_s"] < 5.0
    # On the wire: nothing of the agent's relayed after the grant; at most the one Intent already on its way
    # after it, none after one command period; no take, no release (it no longer holds control).
    assert not [x for x in wire.adapter.relayed if x.controller_id == aid() and x.t >= t_grant]
    late = [x.t - t_grant for x in from_agent(wire, agent, "cmd/intent") if x.t >= t_grant]
    assert len(late) <= 1 and all(d < PERIOD + 0.03 for d in late), late
    reqs = [x.msg.action for x in from_agent(wire, agent, "control/request")]
    assert reqs == [pb.ControlRequest.ACTION_TAKE]
    assert wire.adapter.holder_id == h.id
    # While the human holds control the agent does not even ask for it.
    r2 = call(agent, "drive", {"robot": "rover", "linear": 0.3, "seconds": 1.0})
    assert r2.is_error and "held by console (human)" in body(r2)
    assert [x.msg.action for x in from_agent(wire, agent, "control/request")] == [pb.ControlRequest.ACTION_TAKE]


def test_stop_from_anyone_ends_a_drive_and_the_agent_does_not_clear_it(wire, agent):
    results = {}
    th = threading.Thread(target=lambda: results.setdefault("r", call(agent, "drive", {
        "robot": "rover", "linear": 0.3, "seconds": 5.0})))
    th.start()
    aid = agent.link("rover").controller.id
    assert wait(lambda: wire.adapter.holder_id == aid and len(wire.adapter.relayed) > 5, 10)
    b = wire.bus()
    b.publish(busmod.robot_key("rover", "cmd/stop"), pb.Stop(sender_id="bystander", reason="hands off"))
    assert wait(lambda: wire.adapter.stopped)
    t_stop = next(r.t for r in wire.adapter.received if r.topic == "cmd/stop")
    th.join(5)
    r = results["r"]
    assert r.structured["outcome"] == "stopped" and "bystander" in body(r) and "hands off" in body(r), body(r)
    assert "Do not drive again" in body(r)
    assert not [x for x in wire.adapter.relayed if x.t >= t_stop]
    assert wire.adapter.stopped
    # The next drive is refused without a take: the agent never clears another's stop.
    r2 = call(agent, "drive", {"robot": "rover", "linear": 0.3, "seconds": 1.0})
    assert r2.is_error and "bystander" in body(r2).split("\n")[0], body(r2)
    assert [x.msg.action for x in from_agent(wire, agent, "control/request")] == [
        pb.ControlRequest.ACTION_TAKE, pb.ControlRequest.ACTION_RELEASE]
    assert wire.adapter.stopped
    # A person clears it by taking control (and releasing): then the agent may drive again.
    h = human(wire)
    h.take()
    assert wait(lambda: not wire.adapter.stopped and wire.adapter.holder_id == h.id)
    h.release()
    assert wait(lambda: wire.adapter.holder_id == "")
    assert wait(lambda: not agent.link("rover").controller.stopped and not agent.link("rover").controller.control_state.holder_id)
    r3 = call(agent, "drive", {"robot": "rover", "linear": 0.3, "seconds": 0.3})
    assert r3.structured["outcome"] == "done", body(r3)


def test_the_stop_tool_stops_any_robot_even_one_a_human_drives(wire, agent):
    h = human(wire)
    h.take()
    assert wait(lambda: wire.adapter.holder_id == h.id)
    r = call(agent, "stop", {"reason": "saw a cat"})
    assert not r.is_error and r.structured["stopped"] == {"rover": True}
    assert wait(lambda: len(from_agent(wire, agent, "cmd/stop")) == 3)
    # A robot that has not answered still gets the STOP on its key.
    unseen = []
    wire.adapter_bus.subscribe(busmod.robot_key("ghost", "cmd/stop"), lambda k, m: unseen.append(m))
    time.sleep(1.0)       # the new subscription reaches the agent's session (a real adapter's is long declared)
    g = call(agent, "stop", {"robot": "ghost"})
    assert g.is_error and "published on its key anyway" in body(g)
    assert wait(lambda: len(unseen) == 3)
    stops = [x.msg for x in from_agent(wire, agent, "cmd/stop")]
    assert len(stops) == 3 and all("saw a cat" in s.reason for s in stops)
    assert wire.adapter.stopped and wire.adapter.holder_id == h.id
    assert not from_agent(wire, agent, "control/request")
    # Its own stop does not block its next drive once control is free: the take clears it.
    h.release()
    assert wait(lambda: wire.adapter.holder_id == "")
    assert wait(lambda: not agent.link("rover").controller.control_state.holder_id)
    r2 = call(agent, "drive", {"robot": "rover", "linear": 0.2, "seconds": 0.3})
    assert r2.structured["outcome"] == "done", body(r2)


def test_a_real_robot_is_read_only_without_allow_real(monkeypatch):
    w = Wire(monkeypatch, simulated=False).start()
    a = agent_on(w)
    try:
        r = call(a, "list_robots")
        [robot] = r.structured["robots"]
        assert not robot["simulated"] and not robot["drivable"] and "REAL" in body(r)
        r = call(a, "drive", {"robot": "rover", "linear": 0.3, "seconds": 0.5})
        assert r.is_error and "--allow-real" in body(r)
        assert not from_agent(w, a, "control/request") and not from_agent(w, a, "cmd/intent")
        # Stop is allowed for anyone, real robot or not.
        assert call(a, "stop", {"robot": "rover"}).structured["stopped"] == {"rover": True}
    finally:
        a.close()
        w.close()


def test_a_real_robot_a_human_holds_is_never_commanded_even_with_allow_real(monkeypatch):
    w = Wire(monkeypatch, simulated=False).start()
    a = agent_on(w, allow_real=True)
    try:
        h = human(w)
        h.take()
        assert wait(lambda: w.adapter.holder_id == h.id)
        assert wait(lambda: a.link("rover").controller.control_state is not None
                    and a.link("rover").controller.control_state.holder_id == h.id)
        r = call(a, "drive", {"robot": "rover", "linear": 0.3, "seconds": 0.5})
        assert r.is_error and "human" in body(r)
        assert not from_agent(w, a, "control/request") and not from_agent(w, a, "cmd/intent")
        # With control free and --allow-real, it may drive the real robot.
        h.release()
        assert wait(lambda: not a.link("rover").controller.control_state.holder_id)
        r = call(a, "drive", {"robot": "rover", "linear": 0.3, "seconds": 0.3})
        assert r.structured["outcome"] == "done", body(r)
    finally:
        a.close()
        w.close()


def test_an_unfit_robot_ends_the_drive(wire, agent):
    results = {}
    th = threading.Thread(target=lambda: results.setdefault("r", call(agent, "drive", {
        "robot": "rover", "linear": 0.3, "seconds": 5.0})))
    th.start()
    assert wait(lambda: len(wire.adapter.relayed) > 5, 10)
    wire.adapter.set_pack(10.0)
    th.join(5)
    r = results["r"]
    assert r.structured["outcome"] == "unfit" and "pack is low" in body(r)
    assert wait(lambda: wire.adapter.holder_id == "")


def test_forward_near_something_is_capped_never_refused(wire, agent):
    """The firmware caps forward speed by range and never refuses: the drive runs its time (SLOWED is a
    flag, the wheels show the cap, no BLOCKED outcome or event); when to stop is the agent's own rule."""
    wire.adapter.set_range(20)
    results = {}
    th = threading.Thread(target=lambda: results.setdefault("r", call(agent, "drive", {
        "robot": "rover", "linear": 0.5, "seconds": 1.0})))
    th.start()
    assert wire.adapter.wait_until(lambda: "SLOWED" in wire.adapter.flags), "the cap never acted"
    cap = 60 + 90 * (20 - 10) / 70            # the firmware's taper at 20 cm (its rover_core.h): below the 75 asked
    assert all(abs(x - cap) < 1.0 for x in wire.adapter._target), wire.adapter._target
    th.join(5)
    r = results["r"]
    assert r.structured["outcome"] == "done" and r.structured["ran_s"] >= 0.9, body(r)
    assert not [e for e in wire.adapter.events if e.code == "BLOCKED"]
    texts = {t.name: t.description for t in agent.tools()}
    assert "never refuses motion" in texts["read_state"] and "BLOCKED" not in texts["read_state"]
    assert "Nothing stops the rover at an obstacle" in texts["drive"] and "BLOCKED" not in texts["drive"]


def test_a_reverse_is_never_capped(wire, agent):
    wire.adapter.set_range(5)
    r = call(agent, "drive", {"robot": "rover", "linear": -0.5, "seconds": 0.3})
    assert r.structured["outcome"] == "done", body(r)
    assert "SLOWED" not in wire.adapter.flags


def test_cancel_and_shutdown_end_a_drive_and_release(wire, agent):
    cancelled = threading.Event()
    results = {}
    th = threading.Thread(target=lambda: results.setdefault("r", call(agent, "drive", {
        "robot": "rover", "linear": 0.3, "seconds": 5.0}, cancelled=cancelled)))
    th.start()
    assert wait(lambda: len(wire.adapter.relayed) > 5, 10)
    cancelled.set()
    th.join(2)
    assert results["r"].structured["outcome"] == "cancelled"
    assert wait(lambda: wire.adapter.holder_id == "")

    th = threading.Thread(target=lambda: results.__setitem__("r", call(agent, "drive", {
        "robot": "rover", "linear": 0.3, "seconds": 5.0})))
    th.start()
    assert wait(lambda: wire.adapter.holder_id == agent.link("rover").controller.id, 10)
    t = time.monotonic()
    agent.close()
    th.join(2)
    assert time.monotonic() - t < 1.0
    assert results["r"].structured["outcome"] == "closing"
    assert wait(lambda: wire.adapter.holder_id == "")
    assert not wire.adapter.stopped, "closing while not holding control sends no Stop"


def test_tool_calls_are_notes_on_the_bus_and_recording_is_reported(wire, agent):
    notes = []
    b = wire.bus()
    b.subscribe(busmod.session_key("note"), lambda k, m: notes.append(m))
    # A new peer links up with the agent's through the adapter's gossip: until then notes do not reach it.
    for _ in range(30):
        call(agent, "list_robots")
        if wait(lambda: notes, 0.3):
            break
    assert notes, "the test's bus never linked up with the agent's"
    time.sleep(0.2)
    notes.clear()
    call(agent, "read_state", {"robot": "rover"})
    call(agent, "drive", {"robot": "rover", "linear": 0.2, "seconds": 0.2})
    assert wait(lambda: len(notes) >= 3, 5)
    assert all(n.author == "agent:test agent" for n in notes)
    texts = [n.text for n in notes]
    assert texts[0].startswith("read_state rover")
    assert any(t.startswith("drive rover: linear 0.2") for t in texts)
    assert any(t.startswith("drive rover -> DONE") for t in texts)

    run = threading.Event()

    def logger():
        while not run.is_set():
            b.publish(busmod.session_key("state"), pb.SessionState(recording=True, session_id="s1", path="/tmp/s1"))
            time.sleep(0.2)
    threading.Thread(target=logger, daemon=True).start()
    try:
        assert wait(lambda: agent.recording()["state"] == "recording", 5)
        assert "recording: session s1" in body(call(agent, "read_state", {"robot": "rover"}))
    finally:
        run.set()


def test_camera_frame_is_not_returned_unless_the_operator_approved(monkeypatch, tmp_path):
    """A picture stays with the agent server: its MCP client may be a hosted model (docs/privacy.md)."""
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("mast"), fps=10, size=(160, 120)).start()
    w = Wire(monkeypatch, cameras={"mast": src.url}).start()
    a = agent_on(w)
    monkeypatch.delenv("ROBO_AGENT_CLIENT_MODEL_IS_LOCAL", raising=False)
    approvals = tmp_path / "approved"
    monkeypatch.setenv("ROBO_IMAGE_EGRESS_APPROVED_FILE", str(approvals))
    try:
        r = call(a, "get_camera_frame", {"robot": "rover"})
        assert not r.is_error, body(r)
        assert not [c for c in r.content if c["type"] != "text"], "no picture bytes without the approval"
        assert "not approved camera pictures for MCP clients" in body(r) and "byte JPEG" in body(r)
        assert r.structured["picture_returned"] is False and r.structured["bytes"] > 0
        approvals.write_text("# the operator's line\nmcp-client-images\n")
        r = call(a, "get_camera_frame", {"robot": "rover"})
        assert [c for c in r.content if c["type"] == "image"] and r.structured["picture_returned"] is True
        approvals.write_text("host example.org\n")             # another line approves nothing for MCP
        assert not [c for c in call(a, "get_camera_frame", {"robot": "rover"}).content if c["type"] == "image"]
    finally:
        a.close()
        w.close()
        src.close()


def test_camera_frame(monkeypatch, tmp_path):
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("mast"), fps=10, size=(160, 120)).start()
    w = Wire(monkeypatch, cameras={"mast": src.url}).start()
    a = agent_on(w)
    approvals = tmp_path / "approved"
    approvals.write_text("mcp-client-images\n")
    monkeypatch.setenv("ROBO_IMAGE_EGRESS_APPROVED_FILE", str(approvals))
    try:
        r = call(a, "get_camera_frame", {"robot": "rover"})
        assert not r.is_error, body(r)
        img = next(c for c in r.content if c["type"] == "image")
        import base64
        data = base64.b64decode(img["data"])
        assert img["mimeType"] == "image/jpeg" and data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9"
        assert r.structured["camera"] == "mast"
        assert call(a, "get_camera_frame", {"robot": "rover", "camera": "nope"}).is_error
    finally:
        a.close()
        w.close()
        src.close()


def test_query_session_lists_and_reads_a_recorded_session(wire, agent, tmp_path):

    log = subprocess.Popen([sys.executable, "-m", "robo.logger", "--dir", str(tmp_path)], env=dict(
        __import__("os").environ, **wire.env()), stderr=subprocess.PIPE, text=True)
    try:
        assert wait(lambda: agent.connect() and agent.recording()["state"] != "absent", 10)
        r = call(agent, "drive", {"robot": "rover", "linear": 0.2, "seconds": 0.5})
        assert r.structured["outcome"] == "done"
        # The logger's SessionState comes once a second: the drive's activity shows as recording within it.
        assert wait(lambda: agent.recording()["state"] == "recording", 3), agent.recording()
        sid = agent.recording()["session_id"]
        for _ in range(16):   # the manifest is rewritten every 2 s
            q = call(agent, "query_session", {"session": "current", "limit": 200})
            if not q.is_error and "agent:test agent" in {n["author"] for n in q.structured["notes"]}:
                break
            time.sleep(0.5)
        assert not q.is_error, body(q)
        assert "agent:test agent" in {n["author"] for n in q.structured["notes"]}
        assert sid in [s["session_id"] for s in call(agent, "query_session").structured["sessions"]]
        assert q.structured["event_counts"].get("CONTROL_TAKEN") == 1
        assert call(agent, "query_session", {"session": "../etc"}).is_error
    finally:
        log.terminate()
        log.wait(10)


# -- the server as a process --------------------------------------------------------------------------

def test_the_server_process_over_stdio(wire):
    env = dict(__import__("os").environ, **wire.env())
    c = Client([sys.executable, "-m", "robo.agent", "--description", str(DEFAULT_DESCRIPTION)], env=env,
               stderr=subprocess.DEVNULL, name="pytest")
    try:
        assert c.server["serverInfo"]["name"] == "robo-control"
        assert {t["name"] for t in c.tools()} == {"list_robots", "read_state", "get_camera_frame", "drive", "stop",
                                                  "query_session"}
        r = c.call("list_robots")
        assert r["structuredContent"]["robots"][0]["id"] == "rover"
        # A drive is running when the client goes away: the server ends it and releases control.
        rid = c.start_call("drive", {"robot": "rover", "linear": 0.3, "seconds": 8})
        assert wait(lambda: wire.adapter.holder_id.startswith("agent-"), 5)
        assert wire.adapter.holder_label == "pytest (MCP)"
        # A stop answered while the drive runs ends the drive.
        s = c.call("stop", {"robot": "rover"}, timeout=10)
        assert s["structuredContent"]["stopped"] == {"rover": True}
        d = c.wait(rid, 10)
        assert d["structuredContent"]["outcome"] == "stopped" and "own stop" in result_text(d)
        rid = c.start_call("drive", {"robot": "rover", "linear": 0.3, "seconds": 8})
        assert wait(lambda: wire.adapter.holder_id.startswith("agent-") and not wire.adapter.stopped, 5)
    finally:
        assert c.close() == 0
    assert wait(lambda: wire.adapter.holder_id == "")


def test_a_model_behind_an_openai_compatible_endpoint_drives_through_the_chat_bridge(wire):
    """robo.agent.chat with a scripted stand-in for a local model server (Ollama's /v1/chat/completions)."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    from robo.agent import chat

    script = [
        [("list_robots", {})],
        [("drive", {"robot": "rover", "linear": 0.3, "seconds": 0.5})],
        "The rover drove forward for half a second.",
    ]
    seen = []

    class Model(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            seen.append(body)
            step = script[len(seen) - 1]
            if isinstance(step, str):
                msg = {"role": "assistant", "content": step}
            else:
                msg = {"role": "assistant", "content": "", "tool_calls": [
                    {"id": f"c{len(seen)}{i}", "type": "function",
                     "function": {"name": n, "arguments": json.dumps(a)}} for i, (n, a) in enumerate(step)]}
            data = json.dumps({"choices": [{"index": 0, "message": msg, "finish_reason": "stop"}]}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    srv = ThreadingHTTPServer(("127.0.0.1", 0), Model)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    env = dict(__import__("os").environ, **wire.env())
    c = Client([sys.executable, "-m", "robo.agent", "--description", str(DEFAULT_DESCRIPTION)], env=env,
               stderr=subprocess.DEVNULL, name="chat:test-model")
    try:
        answer = chat.run(c, "drive forward a little", base_url=f"http://127.0.0.1:{srv.server_port}/v1",
                          model="test-model", out=lambda s: None)
    finally:
        c.close()
        srv.shutdown()
    assert answer == "The rover drove forward for half a second."
    assert {t["function"]["name"] for t in seen[0]["tools"]} >= {"drive", "stop", "read_state"}
    assert seen[0]["model"] == "test-model" and seen[0]["messages"][0]["role"] == "system"
    tool_msgs = [m for m in seen[2]["messages"] if m["role"] == "tool"]
    assert [m["tool_call_id"] for m in tool_msgs] == ["c10", "c20"]
    assert tool_msgs[1]["content"].startswith("DONE"), tool_msgs[1]["content"]
    moving = [x for x in wire.adapter.relayed if x.channels.get("linear")]
    assert moving and all(abs(x.channels["linear"] - 0.3) < 1e-6 for x in moving)
    assert wait(lambda: wire.adapter.holder_id == "")
