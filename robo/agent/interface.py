"""The agent interface's tools, on the bus (docs/agent.md).

One bus session per process, in one namespace. Each robot seen on `<ns>/robot/*/info` gets a
`robo.controller.Controller` with the agent role, fed from this module's subscriptions, so the
controller-side rules (Intent at 20 Hz as the heartbeat, the re-arm rule, Stop then RELEASE) are the
console's. The adapter-side rules (a human pre-empts an agent; an agent cannot take from a human; STOP
from anyone latches) are the adapter's (core/). On top of both, the agent role here:

- drives only for a bounded time per call (`drive`), holding control only during the call;
- never sends a TAKE while anyone else holds control, and drives a robot whose `Info.simulated` is false
  only when the server was started with `--allow-real`;
- never clears a STOP it did not send: while another's STOP is latched, `drive` refuses (a person
  clears it by taking control in a console); a STOP that arrives while it takes control is re-latched;
- ends a drive at once on STOP, loss of control, a stale or unfit State, or cancellation, and does not
  take control again within that call;
- reports the recording state in every result, and logs every tool call on the bus as a `Note`.
"""
from __future__ import annotations

import json
import os
import re
import threading
import time
import urllib.request
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import egress
from robo.agent.mcp import Call, Result, Tool, ToolError, image, text
from robo.console.inputs import ChannelRoles      # Qt-free: which channel turns
from robo.controller import ARM_CHANNEL, ARMED_FLAG, INTENT_HZ, Controller, RobotDescription, role_name

HARD_MAX = 0.6            # no option raises a motion command above this (as robo.autonomy.runner)
MAX_DRIVE_S = 10.0        # the longest one drive call may run
STALE_S = 0.5             # State older than this: the drive ends
OK_MODES = frozenset({"IDLE", "MOVING"})
# A robot with an `arm` channel (docs/interfaces.md §3): armed and standing or walking. Not RELAX: the
# robot has gone limp, and a command would put its torque back on with nobody having looked.
ARMED_OK_MODES = frozenset({"LIVE", "STAND"})
INFO_STALE_S = 6.0        # a robot is listed until this long after its last Info (Info every 2 s)
DISCOVER_S = 2.5          # after connecting, wait this long for Info before saying no robot is there
CONTROL_WAIT_S = 1.2      # ControlState comes every 500 ms
TAKE_TIMEOUT_S = 2.0
LOGGER_STALE_S = 3.0      # no session/state for this long = no logger
CAMERA_TIMEOUT_S = 5.0
EVENTS_KEPT = 200
NOTE_MAX = 600


def _now_utc(ns: int) -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(ns / 1e9)) if ns else ""


@dataclass
class Bus:
    """How this process reaches the bus."""
    mode: str = "env"                 # "env": the ROBO_* environment; "endpoint"; "sim": the registry
    endpoint: str = ""
    namespace: str = ""
    robot: str = ""                   # sim: only simulators of this robot id
    sim_pid: int | None = None        # sim: only the simulator of this launcher pid
    config_dir: Path | None = None    # sim: the registry's settings directory (default: robo.registry's)


@dataclass
class StopSeen:
    t: float
    sender_id: str
    reason: str


@dataclass
class Link:
    """What this process knows of one robot, and its agent-role controller."""
    robot_id: str
    controller: Controller
    drivable: str                     # "" = has a description with motion channels; else why not
    events: deque = field(default_factory=lambda: deque(maxlen=EVENTS_KEPT))   # (t, Event)
    stops: deque = field(default_factory=lambda: deque(maxlen=50))             # StopSeen
    drive_lock: threading.Lock = field(default_factory=threading.Lock)

    def events_since(self, t: float) -> list[pb.Event]:
        return [e for te, e in list(self.events) if te >= t]


class AgentInterface:
    def __init__(self, where: Bus | None = None, *, allow_real: bool = False, label: str = "agent",
                 sessions_dir: str | Path | None = None, descriptions: list[str | Path] = (), speed_cap: float = 0.5, turn_cap: float = 0.6,
                 max_drive_s: float = MAX_DRIVE_S, clock: Callable[[], float] = time.monotonic,
                 log: Callable[[str], None] | None = None) -> None:
        self.where = where or Bus()
        self.allow_real = allow_real
        self.label = label
        self.sessions_dir = Path(sessions_dir).expanduser() if sessions_dir else None
        self.descriptions = [Path(p) for p in descriptions]
        self.speed_cap = min(abs(speed_cap), HARD_MAX)
        self.turn_cap = min(abs(turn_cap), HARD_MAX)
        self.max_drive_s = min(max_drive_s, MAX_DRIVE_S)
        self.clock = clock
        self._log = log or (lambda s: None)
        self._lock = threading.RLock()
        self._closing = threading.Event()
        self.bus: busmod.Bus | None = None
        self.sim = None                      # the registry.SimRecord connected to (sim mode)
        self.where_text = ""
        self._connected_at = 0.0
        self._seen: dict[str, dict[str, tuple[Any, float]]] = {}
        self._links: dict[str, Link] = {}
        self._session: tuple[pb.SessionState, float] | None = None
        self._note_key = ""

    # -- the bus -----------------------------------------------------------------------------------
    def connect(self) -> busmod.Bus:
        """The bus session, opened (or, in sim mode, re-opened onto the running simulator) as needed.
        Raises ToolError when there is nothing to connect to."""
        with self._lock:
            w = self.where
            if w.mode == "sim":
                sim = self._pick_sim()
                if self.bus is not None and self.sim is not None and (sim.pid, sim.endpoint) == (
                        self.sim.pid, self.sim.endpoint):
                    return self.bus
                self._disconnect()
                os.environ["ROBO_NS"] = sim.namespace          # robo.bus builds every key from it
                self.bus = busmod.Bus(connect=[sim.endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
                self.sim = sim
                self.where_text = (f"the simulated {sim.name} of launcher pid {sim.pid} at {sim.endpoint} "
                                   f"(namespace {sim.namespace})")
            elif self.bus is not None:
                return self.bus
            elif w.mode == "endpoint":
                os.environ["ROBO_NS"] = w.namespace
                self.bus = busmod.Bus(connect=[w.endpoint], scouting=False, listen=["tcp/127.0.0.1:0"])
                self.where_text = f"{w.endpoint} (namespace {w.namespace})"
            else:
                self.bus = busmod.Bus()
                self.where_text = (f"the bus environment (namespace {busmod.namespace()}, "
                                   + ("multicast scouting" if busmod.env_scouting() else
                                      "endpoints " + ",".join(busmod.env_connect())) + ")")
            self._connected_at = self.clock()
            self._note_key = busmod.session_key("note")
            b = self.bus
            ns = busmod.namespace()
            for topic in ("info", "state", "control/state", "event", "cmd/stop"):
                b.subscribe(f"{ns}/robot/*/{topic}", self._on_robot_message)
            b.subscribe(busmod.session_key("state"), self._on_session)
            self._log(f"connected to {self.where_text}")
            return b

    def _pick_sim(self):
        from robo import launch, registry

        w = self.where
        ns = launch.default_namespace()
        sims = [s for s in registry.running_sims(w.config_dir) if s.namespace == ns]
        if w.robot:
            sims = [s for s in sims if s.robot_id == w.robot]
        if w.sim_pid is not None:
            sims = [s for s in sims if s.pid == w.sim_pid]
        if len(sims) == 1:
            return sims[0]
        what = f"simulator of '{w.robot}'" if w.robot else "simulator"
        if not sims:
            raise ToolError(f"no running {what} in namespace {ns} to attach to. A person starts one with "
                            f"`make console ROBOT={w.robot or 'rover'}` in the robo-control checkout.")
        listing = "; ".join(f"pid {s.pid}: {s.name} at {s.endpoint}" for s in sims)
        raise ToolError(f"{len(sims)} simulators are running in namespace {ns} ({listing}); the agent interface "
                        "must be started with --sim-pid to choose one.")

    def _disconnect(self) -> None:
        for link in self._links.values():
            self._end_control(link.controller)
        if self.bus is not None:
            self.bus.close()
        self.bus, self.sim = None, None
        self._seen.clear()
        self._links.clear()
        self._session = None

    def close(self) -> None:
        """Shutting down: a drive in progress ends (zero, RELEASE); a robot this process holds gets Stop,
        then RELEASE (the controller rule for quit). A robot it does not hold gets nothing."""
        self._closing.set()
        for link in list(self._links.values()):     # a running drive ends within one period
            if link.drive_lock.acquire(timeout=2.0):
                link.drive_lock.release()
        with self._lock:
            self._disconnect()

    def _end_control(self, c: Controller) -> None:
        if c.holds_control:
            c.shutdown(f"{self.label}: agent interface closing")
        elif c.wants_control:
            c.release(notify=False)

    # -- bus input ---------------------------------------------------------------------------------
    def _on_robot_message(self, key: str, msg: Any) -> None:
        rid, topic = busmod.topic_of(key)
        if rid is None or isinstance(msg, bytes):
            return
        now = self.clock()
        with self._lock:
            self._seen.setdefault(rid, {})[topic] = (msg, now)
            link = self._links.get(rid)
        if link is None:
            return
        if topic == "event":
            link.events.append((now, msg))
        elif topic == "cmd/stop":
            link.stops.append(StopSeen(now, msg.sender_id, msg.reason))
        else:
            link.controller.handle(topic, msg)

    def _on_session(self, key: str, msg: Any) -> None:
        if isinstance(msg, pb.SessionState):
            self._session = (msg, self.clock())

    def _info(self, rid: str) -> pb.Info | None:
        got = self._seen.get(rid, {}).get("info")
        if got is None or self.clock() - got[1] > INFO_STALE_S:
            return None
        return got[0]

    def robot_ids(self) -> list[str]:
        with self._lock:
            return sorted(r for r in self._seen if self._info(r) is not None)

    def _discover(self, rid: str | None = None) -> None:
        """Wait (up to DISCOVER_S after connecting) for Info: from `rid`, or from anyone."""
        deadline = self._connected_at + DISCOVER_S
        while self.clock() < deadline:
            if (self._info(rid) is not None) if rid else self.robot_ids():
                return
            time.sleep(0.05)

    def link(self, rid: str) -> Link:
        """The robot's link, made at first use. Raises ToolError for a robot that is not on the bus."""
        self.connect()
        self._discover(rid)
        with self._lock:
            if rid in self._links:
                return self._links[rid]
            info = self._info(rid)
            if info is None:
                known = self.robot_ids()
                raise ToolError(f"no robot '{rid}' on {self.where_text}"
                                + (f"; robots there: {', '.join(known)}" if known else "; no robot answers there"))
            desc, why = self._description(rid, info)
            c = Controller(self.bus, desc, role=pb.ROLE_AGENT, label=self.label, subscribe=False,
                           clock=self.clock)
            link = Link(rid, c, why)
            for topic in ("info", "control/state", "state"):
                got = self._seen.get(rid, {}).get(topic)
                if got is not None:
                    c.handle(topic, got[0])
            self._links[rid] = link
            return link

    def _description(self, rid: str, info: pb.Info) -> tuple[RobotDescription, str]:
        from robo import launch

        candidates: list[Path] = list(self.descriptions)
        if self.sim is not None and self.sim.robot_id == rid and self.sim.description:
            candidates.append(Path(self.sim.description))
        try:
            known = json.loads((launch.CHECKOUT / "robots.json").read_text())
        except (OSError, ValueError):
            known = {}
        if rid in known or os.environ.get(f"ROBO_ROBOT_PATH_{rid.upper()}"):
            try:
                candidates.append(launch.robot_repo(rid) / "robo" / "robot.json")
            except SystemExit:
                pass
        for p in candidates:
            try:
                d = RobotDescription.load(p)
            except (OSError, ValueError, KeyError):
                continue
            if d.id == rid:
                return d, "" if d.motion_channels else "its description has no motion channels"
        bare = RobotDescription(id=rid, name=rid, kind=info.kind, channels=[], actuators=[], sensors=[], power={},
                                geometry={})
        return bare, "no robot description found for it (robots.json / ROBO_ROBOT_PATH_<ID>)"

    # -- reporting ---------------------------------------------------------------------------------
    def recording(self) -> dict[str, Any]:
        s = self._session
        if s is None or self.clock() - s[1] > LOGGER_STALE_S:
            return {"state": "absent", "text": "NOT RECORDED: no logger on the bus, so nothing of this run is "
                                               "recorded (tell the operator if that matters)"}
        msg = s[0]
        if msg.recording:
            return {"state": "recording", "session_id": msg.session_id, "path": msg.path,
                    "text": f"recording: session {msg.session_id}"}
        return {"state": "paused", "session_id": msg.session_id, "path": msg.path, "idle_s": round(msg.idle_s, 1),
                "text": f"recording paused (idle {msg.idle_s:.0f} s); it resumes on the next command "
                        f"(session {msg.session_id or 'none yet'})"}

    def note(self, text_: str) -> None:
        """A tool call, logged on the bus as a session Note (author `agent:<label>`)."""
        if self.bus is None:
            return
        try:
            self.bus.publish(self._note_key, pb.Note(author=f"agent:{self.label}", text=text_[:NOTE_MAX]))
        except Exception as err:
            self._log(f"note not published: {err!r}")

    def control_summary(self, link: Link) -> dict[str, Any]:
        cs = link.controller.control_state
        if cs is None:
            return {"holder": None, "text": "control: unknown (no ControlState yet)"}
        mine = cs.holder_id == link.controller.id
        holder = ("this agent" if mine else f"{cs.holder_label or cs.holder_id} ({role_name(cs.holder_role)})"
                  ) if cs.holder_id else "free"
        out = {"holder": cs.holder_label or cs.holder_id or None, "holder_role": role_name(cs.holder_role)
               if cs.holder_id else None, "held_by_this_agent": mine, "stopped": cs.stopped}
        out["text"] = f"control: {holder}" + ("; a STOP is latched" if cs.stopped else "")
        return out

    def state_summary(self, link: Link) -> dict[str, Any]:
        c = link.controller
        st = c.state
        age = c.link_age_s()
        if st is None:
            return {"mode": None, "text": "state: none received"}
        sensors = {s.name: (round(s.value, 2) if s.valid else None) for s in st.sensors}
        acts = {a.name: {"commanded": round(a.commanded, 2), "applied": round(a.applied, 2)} for a in st.actuators}
        out = {"mode": st.mode, "flags": list(st.flags), "at_home": st.at_home, "pack_v": round(st.pack_v, 2),
               "sensors": sensors, "actuators": acts, "age_s": round(age, 2) if age is not None else None}
        unit = {s.name: s.unit for s in c.description.sensors}
        sens = ", ".join(f"{k} {'no reading' if v is None else f'{v:g}'}{'' if v is None else ' ' + unit.get(k, '')}"
                         .rstrip() for k, v in sensors.items())
        act = ", ".join(f"{k} {v['applied']:g}" for k, v in acts.items())
        out["text"] = (f"state: {st.mode}" + (f" [{' '.join(st.flags)}]" if st.flags else "")
                       + f"; {sens}; applied: {act}; pack {st.pack_v:.2f} V"
                       + ("; at HOME" if st.at_home else "") + (f"; {age:.1f} s old" if age and age > 1 else ""))
        return out

    # -- tools -------------------------------------------------------------------------------------
    def tools(self) -> list[Tool]:
        robot = {"type": "string", "description": "robot id, as list_robots gives it (e.g. \"rover\")"}
        return [
            Tool("list_robots", "List robots",
                 "List the robots on the bus: id, kind, simulated or real, cameras, who holds control, whether "
                 "this agent may drive it, and whether the session is being recorded.",
                 {"type": "object", "properties": {}, "additionalProperties": False}, self.t_list_robots),
            Tool("read_state", "Read robot state",
                 "Read a robot's latest state: mode (IDLE, MOVING, LOW_PACK, NO_LINK) and flags (the rover: "
                 "`SLOWED` while its firmware caps forward speed by range; it never refuses motion, and "
                 "deciding when to stop is yours), sensors (the rover: "
                 "`range` = the distance in cm the range sensor on its camera pan head sees, no reading = no echo "
                 "within 4 m; `pack` = battery volts), actuators (commanded and applied), control holder, recent "
                 "events, recording state.",
                 {"type": "object", "properties": {"robot": robot}, "required": ["robot"],
                  "additionalProperties": False}, self.t_read_state),
            Tool("get_camera_frame", "Get a camera frame",
                 "Get the newest JPEG frame from one of a robot's cameras (list_robots names them; the rover: "
                 "`mast` on its pan head, looking where `pan` points; `overview` a fixed view). With a hosted "
                 "model, the frame leaves the local network.",
                 {"type": "object", "properties": {
                     "robot": robot,
                     "camera": {"type": "string", "description": "camera name (default: the robot's first)"}},
                  "required": ["robot"], "additionalProperties": False}, self.t_camera),
            Tool("drive", "Drive for a bounded time",
                 "Drive a robot for a bounded time, then stop. Takes control (only when nobody else holds it), "
                 "sends the command at 20 Hz for `seconds`, then zeroes motion and releases control. It ends "
                 "early if anyone sends STOP, a human takes control, or the state goes stale or unfit. Never "
                 "retry a drive that was stopped or pre-empted without being asked to. The rover: `linear` "
                 "forward (+) / back (-), `angular` turn "
                 f"left (+) / right (-), each -1..1 but capped at {self.speed_cap:g} and {self.turn_cap:g}; "
                 "`pan` points the camera head and range sensor, degrees, + = left. Nothing stops the rover at "
                 "an obstacle: its firmware only slows forward motion as the range closes (to a creep inside "
                 "10 cm), so keep drives short and read the range between them. The rover's simulated twin covers "
                 "about 0.05 m/s at linear 0.3, 0.1 at 0.4, 0.15 at 0.5, and turns about 20 deg/s at angular 0.3, "
                 "65 at 0.5, 90 at 0.6 (starting up included; the real rover differs): check progress with "
                 "read_state and camera frames between short drives. "
                 "Any robot: `channels` names its intent channels (the description's, which list_robots' kind "
                 "and read_state show), each in its own unit: a motion channel is capped at "
                 f"{self.speed_cap:g} of its range ({self.turn_cap:g} for the turn channel), a position channel "
                 "is clamped to its range. The biped: `vx` forward m/s (+ forward), `vy` sideways m/s (+ = left), "
                 "`wz` turn rad/s (+ = left), `crouch` stance height (1 = standing). The biped walks only "
                 "while a person has armed it in a console: a benched robot is refused, and the `arm` channel "
                 "is never this tool's (arming a walking robot is a person's deliberate act).",
                 {"type": "object", "properties": {
                     "robot": robot,
                     "linear": {"type": "number", "minimum": -1, "maximum": 1, "description": "forward speed, -1..1"},
                     "angular": {"type": "number", "minimum": -1, "maximum": 1, "description": "turn rate, + = left"},
                     "channels": {"type": "object", "additionalProperties": {"type": "number"},
                                  "description": "intent channel -> value, in the channel's unit (e.g. the "
                                                 "biped's {\"vx\": 0.2, \"wz\": 0.3}); never `arm`"},
                     "seconds": {"type": "number", "minimum": 0.05, "maximum": self.max_drive_s,
                                 "description": f"how long to drive, at most {self.max_drive_s:g} s"},
                     "pan": {"type": "number", "description": "camera pan setpoint in degrees (optional)"}},
                  "required": ["robot", "seconds"], "additionalProperties": False}, self.t_drive,
                 read_only=False, destructive=False),
            Tool("stop", "Stop",
                 "STOP one robot, or every robot on the bus if none is named. Allowed for anyone at any time and "
                 "for any robot, real or simulated; it never needs control. The robot stays stopped (motion "
                 "commands dropped) until a controller takes control again; this agent's next drive does that "
                 "for a stop it sent itself.",
                 {"type": "object", "properties": {
                     "robot": {"type": "string", "description": "robot id (default: every robot)"},
                     "reason": {"type": "string", "description": "why, for the session log"}},
                  "additionalProperties": False}, self.t_stop, read_only=False),
            Tool("query_session", "Query a session",
                 "The logger's recording state and the recorded sessions. With no `session`: whether the logger "
                 "is recording now and the most recent sessions. With `session` (an id from that list, or "
                 "\"current\"): its label, span, robots, notes (this agent's tool calls among them) and events.",
                 {"type": "object", "properties": {
                     "session": {"type": "string", "description": "session id, or \"current\""},
                     "limit": {"type": "integer", "minimum": 1, "maximum": 200,
                               "description": "how many notes/events/sessions to list (default 20)"}},
                  "additionalProperties": False}, self.t_query_session),
        ]

    def _result(self, lines: list[str], structured: dict[str, Any], *, error: bool = False,
                extra: list[dict[str, Any]] | None = None) -> Result:
        rec = self.recording()
        structured = dict(structured, recording=rec)
        body = "\n".join(lines + [rec["text"]])
        return Result((extra or []) + [text(body)], is_error=error, structured=structured)

    def t_list_robots(self, args: dict[str, Any], call: Call) -> Result:
        self.connect()
        self._discover()
        robots = []
        lines = [f"bus: {self.where_text}"]
        for rid in self.robot_ids():
            link = self.link(rid)
            info = link.controller.info or self._info(rid)
            ctl = self.control_summary(link)
            why = self._why_not_drivable(link, info)
            robots.append({"id": rid, "name": link.controller.description.name, "kind": info.kind,
                           "simulated": info.simulated, "host": info.hostname, "firmware": info.firmware_version,
                           "cameras": sorted(info.cameras), "control": {k: v for k, v in ctl.items() if k != "text"},
                           "drivable": not why, "not_drivable_because": why or None})
            lines.append(f"- {rid} ({link.controller.description.name}, {info.kind}, "
                         f"{'SIMULATED' if info.simulated else 'REAL'} on {info.hostname or '?'}); cameras: "
                         f"{', '.join(sorted(info.cameras)) or 'none'}; {ctl['text']}; "
                         + ("this agent may drive it" if not why else f"not drivable by this agent: {why}"))
        if not robots:
            lines.append("no robot answers on this bus")
        self.note(f"list_robots -> {', '.join(r['id'] for r in robots) or 'none'}")
        return self._result(lines, {"bus": self.where_text, "robots": robots})

    def _why_not_drivable(self, link: Link, info: pb.Info | None) -> str:
        if link.drivable:
            return link.drivable
        if info is not None and not info.simulated and not self.allow_real:
            return ("it is a REAL robot (Info.simulated is false) and this agent interface was started without "
                    "--allow-real")
        return ""

    def _recent_events(self, link: Link, since: float, limit: int = 10) -> list[dict[str, Any]]:
        now = self.clock()
        return [{"code": e.code, "text": e.text, "ago_s": round(now - t, 1)}
                for t, e in list(link.events)[-limit:] if t >= since]

    def t_read_state(self, args: dict[str, Any], call: Call) -> Result:
        link = self.link(args["robot"])
        deadline = self.clock() + 1.0
        while link.controller.state is None and self.clock() < deadline:
            time.sleep(0.05)
        st, ctl = self.state_summary(link), self.control_summary(link)
        events = self._recent_events(link, self.clock() - 60)
        lines = [f"{link.robot_id}: {st['text']}", ctl["text"]]
        if events:
            lines.append("events in the last 60 s: " + "; ".join(f"{e['code']} {e['text']}".strip() + f" ({e['ago_s']} s ago)"
                                                               for e in events))
        self.note(f"read_state {link.robot_id} -> {st.get('mode')}")
        return self._result(lines, {"robot": link.robot_id, "state": {k: v for k, v in st.items() if k != "text"},
                                    "control": {k: v for k, v in ctl.items() if k != "text"}, "events": events})

    def t_camera(self, args: dict[str, Any], call: Call) -> Result:
        link = self.link(args["robot"])
        info = link.controller.info or self._info(link.robot_id)
        cams = dict(info.cameras) if info else {}
        if not cams:
            raise ToolError(f"{link.robot_id} announces no camera")
        name = args.get("camera") or sorted(cams)[0]
        if name not in cams:
            raise ToolError(f"{link.robot_id} has no camera '{name}'; it has {', '.join(sorted(cams))}")
        jpeg, captured_ns = grab_frame(cams[name])
        age = f"; captured {(time.time_ns() - captured_ns) / 1e6:.0f} ms ago" if captured_ns else ""
        self.note(f"get_camera_frame {link.robot_id}/{name} -> {len(jpeg)} bytes")
        shown = egress.mcp_pictures_allowed()
        line = f"{link.robot_id} camera '{name}': {len(jpeg)} byte JPEG{age}"
        if not shown:       # the client may be a cloud model: the picture stays here unless the operator approved (docs/privacy.md)
            line += ("; the picture is not returned: the operator has not approved camera pictures for MCP clients "
                     "(camera images stay on the local network)")
        return self._result([line],
                            {"robot": link.robot_id, "camera": name, "bytes": len(jpeg),
                             "capture_ns": captured_ns or None, "picture_returned": shown},
                            extra=[image(jpeg, "image/jpeg")] if shown else None)

    # -- drive -------------------------------------------------------------------------------------
    def _own_stop_latched(self, link: Link) -> bool:
        """A STOP is latched and the newest Stop seen on the bus for this robot is this agent's."""
        stops = list(link.stops)
        return bool(stops) and stops[-1].sender_id == link.controller.id

    def _whose_stop(self, link: Link) -> str:
        """' from <sender> (<reason>)' for the latest Stop seen; else the adapter's latest STOP event says it."""
        stops = [s for s in list(link.stops) if s.sender_id != link.controller.id]
        if stops:
            return f" from {stops[-1].sender_id}" + (f" ({stops[-1].reason})" if stops[-1].reason else "")
        events = [e for _, e in list(link.events) if e.code == "STOP"]
        return f" ({events[-1].text})" if events else ""

    def _unfit(self, link: Link) -> str:
        c = link.controller
        st, age = c.state, c.link_age_s()
        if st is None or age is None or age > STALE_S:
            return f"no fresh State ({'none' if age is None else f'{age:.1f} s old'})"
        if st.mode == "NO_LINK":
            return "the adapter has no link to the firmware (NO_LINK)"
        if st.mode == "LOW_PACK" or "LOW_PACK" in st.flags:
            return f"the pack is low ({st.pack_v:.2f} V)"
        if c.has_arm:
            # A robot that arms (the biped): this agent drives it only while a person has armed it.
            if ARMED_FLAG not in st.flags or st.mode == "BENCH":
                return (f"it is not armed ({st.mode or 'no mode'}). Arming is a person's deliberate act, with the "
                        "console's ARM button; this agent never arms a robot")
            if st.mode not in ARMED_OK_MODES:
                return (f"it is {st.mode}: this agent drives an armed robot only while it is "
                        f"{' or '.join(sorted(ARMED_OK_MODES))}; a person brings it back")
            return ""
        if st.mode not in OK_MODES:
            return f"unexpected mode {st.mode or '(none)'}"
        return ""

    def _refuse(self, link: Link, why: str, args: dict[str, Any]) -> Result:
        self.note(f"drive {link.robot_id} {json.dumps(args, sort_keys=True)} -> REFUSED: {why}")
        return self._result([f"REFUSED: {why}"], {"robot": link.robot_id, "outcome": "refused", "reason": why},
                            error=True)

    def t_drive(self, args: dict[str, Any], call: Call) -> Result:
        link = self.link(args["robot"])
        c = link.controller
        info = c.info or self._info(link.robot_id)
        why = self._why_not_drivable(link, info)
        if why:
            return self._refuse(link, why, args)
        try:
            motion, holds, notes = self._drive_command(c.description, args)
        except ToolError as e:
            return self._refuse(link, str(e), args)
        seconds = min(float(args["seconds"]), self.max_drive_s)
        if not link.drive_lock.acquire(blocking=False):
            return self._refuse(link, f"a drive of {link.robot_id} is already running", args)
        try:
            return self._drive(link, args, motion, holds, seconds, notes, call)
        finally:
            link.drive_lock.release()

    def _drive_command(self, d: RobotDescription, args: dict[str, Any]) -> tuple[dict[str, float], dict[str, float],
                                                                                 list[str]]:
        """The drive's motion values and hold setpoints from `linear`/`angular`/`pan` and `channels`, by the
        description: a motion channel capped at speed_cap (turn_cap for the turn channel) of its range, a
        hold channel clamped to its range. The `arm` channel is refused: arming is a person's act."""
        asked: dict[str, float] = {}
        for name in ("linear", "angular", "pan"):
            if args.get(name) is not None:
                asked[name] = float(args[name])
        for name, v in (args.get("channels") or {}).items():
            asked[name] = float(v)
        if ARM_CHANNEL in asked:
            raise ToolError(f"the `{ARM_CHANNEL}` channel is not an agent's: arming a robot is a person's deliberate "
                            "act, with the console's ARM button; this agent drives an armed robot only")
        turn = ChannelRoles.of(d).turn
        motion = {ch.name: 0.0 for ch in d.motion_channels}
        holds: dict[str, float] = {}
        notes: list[str] = []
        for name, v in asked.items():
            ch = d.channel(name)
            if ch is None:
                if v == 0.0 and name in ("linear", "angular"):
                    continue
                names = ", ".join(c.name for c in d.channels if c.name != ARM_CHANNEL)
                raise ToolError(f"{d.id} has no `{name}` channel; its channels are {names}")
            if ch.hold:
                if ch.clamp(v) != v:
                    notes.append(f"{name} clamped to {ch.clamp(v):g}")
                holds[name] = ch.clamp(v)
                continue
            cap = self.turn_cap if name == turn else self.speed_cap
            lo, hi = ch.min * cap, ch.max * cap
            got = max(lo, min(hi, v))
            if got != v:
                notes.append(f"{name} capped to {got:g} ({cap:g} of its range)")
            motion[name] = got
        return motion, holds, notes

    def _drive(self, link: Link, args: dict[str, Any], motion: dict[str, float], holds: dict[str, float],
               seconds: float, notes: list[str], call: Call) -> Result:
        c = link.controller
        deadline = self.clock() + CONTROL_WAIT_S
        while c.control_state is None and self.clock() < deadline:
            time.sleep(0.05)
        cs = c.control_state
        if cs is None:
            return self._refuse(link, "no ControlState from the robot: is its adapter running?", args)
        if cs.holder_id and cs.holder_id != c.id:
            who = f"{cs.holder_label or cs.holder_id} ({role_name(cs.holder_role)})"
            return self._refuse(link, f"control is held by {who}; this agent does not take it"
                                + (" (a human always has priority)" if cs.holder_role == pb.ROLE_HUMAN else ""), args)
        if cs.stopped and not self._own_stop_latched(link):
            return self._refuse(link, f"a STOP{self._whose_stop(link)} is latched. This agent does not clear another's stop: a person "
                                      "clears it by taking control in a console (then releasing it).", args)
        unfit = self._unfit(link)
        if unfit:
            return self._refuse(link, f"the robot is not fit to drive: {unfit}", args)

        t_take = self.clock()
        c.take()
        while not c.holds_control and self.clock() - t_take < TAKE_TIMEOUT_S and not call.cancelled.is_set():
            time.sleep(0.01)
        if not c.holds_control:
            denied = [e for e in link.events_since(t_take) if e.code == "CONTROL_DENIED"]
            c.release(notify=False)
            return self._refuse(link, "control was not granted" + (f": {denied[0].text}" if denied else ""), args)
        foreign = [s for s in list(link.stops) if s.t >= t_take and s.sender_id != c.id]
        if foreign:
            # Someone sent STOP while the take was on its way, and the take cleared it: latch it again.
            c.stop(f"re-latching the STOP from {foreign[-1].sender_id} that arrived while {self.label} took control",
                   wait=True)
            c.release()
            return self._refuse(link, f"a STOP from {foreign[-1].sender_id} arrived while taking control; "
                                      "it is latched again and control released", args)

        shown = {k: v for k, v in motion.items() if v or k in ("linear", "angular")}
        desc = ", ".join(f"{k} {v:g}" for k, v in [*shown.items(), *holds.items()]) + f" for {seconds:g} s"
        self.note(f"drive {link.robot_id}: {desc}")
        t0 = self.clock()
        for name, v in holds.items():
            c.set_position(name, v)
        outcome, why = self._drive_loop(link, motion, t0, t0 + seconds, call)
        ran = self.clock() - t0
        # Motion zero, then give control up (unless it is already gone).
        for ch in c.description.motion_channels:
            c.set_motion(ch.name, 0.0)
        c.set_motion_engaged(False)
        if c.holds_control:
            if not c.stopped:
                c.tick()
            c.release()
        else:
            c.release(notify=False)
        time.sleep(0.1)    # let the final State and events arrive
        events = [{"code": e.code, "text": e.text} for e in link.events_since(t0)]
        st = self.state_summary(link)
        head = {"done": "DONE", "stopped": "STOPPED", "preempted": "PRE-EMPTED",
                "lost": "CONTROL LOST", "unfit": "ENDED", "cancelled": "CANCELLED", "closing": "ENDED"}[outcome]
        lines = [f"{head}: {why}; drove {ran:.2f} of {seconds:g} s ({desc}); motion zero, control released"
                 if outcome not in ("preempted", "lost") else
                 f"{head}: {why}; drove {ran:.2f} of {seconds:g} s ({desc}); this agent no longer holds control"]
        lines += notes
        lines.append(f"{link.robot_id}: {st['text']}")
        if events:
            lines.append("events: " + "; ".join(f"{e['code']} {e['text']}".strip() for e in events))
        if outcome == "preempted" or (outcome == "stopped" and not self._own_stop_latched(link)):
            lines.append("Do not drive again unless asked: a person or another controller intervened.")
        self.note(f"drive {link.robot_id} -> {head}: {why}; {ran:.2f} s")
        return self._result(lines, {"robot": link.robot_id, "outcome": outcome, "reason": why, "ran_s": round(ran, 3),
                                    "command": {"linear": motion.get("linear", 0.0), "angular": motion.get("angular", 0.0),
                                                "pan": holds.get("pan"), "channels": {**motion, **holds},
                                                "seconds": seconds},
                                    "state": {k: v for k, v in st.items() if k != "text"}, "events": events},
                            error=outcome in ("stopped", "preempted", "lost", "unfit", "cancelled", "closing"))

    def _drive_loop(self, link: Link, motion: dict[str, float], t0: float, t_end: float,
                    call: Call) -> tuple[str, str]:
        c = link.controller
        period = 1.0 / INTENT_HZ
        next_tick = self.clock()
        while True:
            if call.cancelled.is_set():
                return "cancelled", "the client cancelled the call"
            if self._closing.is_set():
                return "closing", "the agent interface is shutting down"
            if c.stopped:
                # The adapter's ControlState can overtake the Stop itself (another subscriber, another
                # thread): give the Stop a moment to arrive, to say whose it was.
                deadline = self.clock() + 0.25
                while self.clock() < deadline and not any(s.t >= t0 for s in list(link.stops)):
                    time.sleep(0.01)
                if self._own_stop_latched(link):
                    return "stopped", "this agent's own stop"
                return "stopped", f"a STOP{self._whose_stop(link)} was latched"
            if not c.holds_control:
                cs = c.control_state
                if cs is not None and cs.holder_id:
                    return "preempted", (f"control taken by {cs.holder_label or cs.holder_id} "
                                         f"({role_name(cs.holder_role)})")
                return "lost", "the lease was lost"
            unfit = self._unfit(link)
            if unfit:
                return "unfit", unfit
            if self.clock() >= t_end:
                return "done", "the time is up"
            for ch in c.description.motion_channels:
                c.set_motion(ch.name, motion.get(ch.name, 0.0))
            # The re-arm rule (robo/controller.py): after a take motion stays zero until the input has been
            # neutral once; a disarmed tick is that neutral input.
            c.set_motion_engaged(any(motion.values()) and c.armed)
            c.tick()
            next_tick += period
            delay = next_tick - self.clock()
            if delay < -period:
                next_tick = self.clock()
            elif delay > 0:
                call.cancelled.wait(delay)

    # -- stop --------------------------------------------------------------------------------------
    def t_stop(self, args: dict[str, Any], call: Call) -> Result:
        self.connect()
        rid = args.get("robot") or ""
        reason = args.get("reason") or f"{self.label}: stop"
        if rid:
            try:
                links = [self.link(rid)]
            except ToolError as err:
                # Stop never needs anything: publish it on the robot's key even though it has not answered.
                for i in range(3):
                    if i:
                        time.sleep(0.05)
                    self.bus.publish(busmod.robot_key(rid, "cmd/stop"),
                                     pb.Stop(sender_id=f"agent:{self.label}", reason=reason))
                self.note(f"stop {rid} ({reason}): not seen on the bus; STOP published anyway")
                return self._result([f"{err}. STOP was published on its key anyway; nothing confirmed it."],
                                    {"stopped": {rid: None}}, error=True)
        else:
            self._discover()
            links = [self.link(r) for r in self.robot_ids()]
            if not links:
                raise ToolError(f"no robot on {self.where_text} to stop")
        t0 = self.clock()
        # All three Stops go out before the call returns, so a repeat cannot land after a later take.
        for link in links:
            link.stops.append(StopSeen(t0, link.controller.id, reason))
        threads = [threading.Thread(target=link.controller.stop, args=(reason,), kwargs={"wait": True}, daemon=True)
                   for link in links]
        for t in threads:
            t.start()
        for t in threads:
            t.join(2.0)
        deadline = t0 + 1.5
        while self.clock() < deadline and not all(l.controller.stopped for l in links):
            time.sleep(0.02)
        lines = []
        for link in links:
            ok = link.controller.stopped
            lines.append(f"{link.robot_id}: " + ("STOP latched" if ok else "STOP sent; not yet confirmed by the robot"))
        self.note(f"stop {', '.join(l.robot_id for l in links)} ({reason})")
        return self._result(lines, {"stopped": {l.robot_id: l.controller.stopped for l in links}})

    # -- sessions ----------------------------------------------------------------------------------
    def _sessions_dir(self) -> Path:
        if self.sessions_dir is not None:
            return self.sessions_dir
        s = self._session
        if s is not None and s[0].path:
            p = Path(s[0].path)
            if p.parent.is_dir():
                return p.parent
        return Path(os.environ.get("ROBO_SESSIONS_DIR") or Path.home() / "robo-sessions").expanduser()

    def t_query_session(self, args: dict[str, Any], call: Call) -> Result:
        from robo.logger import reader

        self.connect()
        deadline = self._connected_at + 1.5       # session/state comes every second
        while self._session is None and self.clock() < deadline:
            time.sleep(0.05)
        limit = int(args.get("limit") or 20)
        sid = (args.get("session") or "").strip()
        base = self._sessions_dir()
        if not sid:
            sessions = reader.list_sessions(base)[:limit]
            rows = [{"session_id": s.session_id, "label": s.label, "start_utc": _now_utc(s.start_ns),
                     "duration_s": round(s.duration_s, 1), "robots": s.robots, "messages": s.messages,
                     "finalized": s.finalized} for s in sessions]
            lines = [f"sessions in {base}: {len(rows)} shown"]
            lines += [f"- {r['session_id']}: {r['label'] or '(no label)'}, {r['start_utc']}, {r['duration_s']} s, "
                      f"robots {', '.join(r['robots']) or 'none'}, {r['messages']} messages" for r in rows]
            self.note(f"query_session -> {len(rows)} sessions")
            return self._result(lines, {"sessions_dir": str(base), "sessions": rows})
        if sid == "current":
            rec = self.recording()
            if not rec.get("path"):
                raise ToolError("no current session: " + rec["text"])
            path = Path(rec["path"])
        else:
            if not re.fullmatch(r"[A-Za-z0-9_.+-]+", sid) or sid in (".", ".."):
                raise ToolError(f"not a session id: {sid!r}")
            path = base / sid
        if not (path / "manifest.json").exists():
            raise ToolError(f"no session {sid} in {path.parent}")
        m = reader.read_manifest(path)
        notes = m.get("notes", [])[-limit:]
        codes: dict[str, int] = {}
        events = []
        try:
            for r in reader.iter_messages(path):
                if isinstance(r.message, pb.Event):
                    codes[r.message.code] = codes.get(r.message.code, 0) + 1
                    events.append({"time_utc": _now_utc(r.publish_time), "robot": busmod.topic_of(r.key)[0],
                                   "code": r.message.code, "text": r.message.text})
        except Exception as err:
            events.append({"code": "READ_ERROR", "text": repr(err)})
        events = events[-limit:]
        robots = {k: {"kind": v.get("kind"), "simulated": v.get("simulated")} for k, v in m.get("robots", {}).items()}
        out = {"session_id": m.get("session_id", sid), "path": str(path), "label": m.get("label", ""),
               "start_utc": m.get("start_utc"), "end_utc": m.get("end_utc"), "finalized": m.get("finalized"),
               "robots": robots, "segments": len(m.get("segments", [])), "messages": m.get("messages"),
               "notes": notes, "event_counts": codes, "events": events, "videos": len(m.get("video", []))}
        lines = [f"session {out['session_id']}: {out['label'] or '(no label)'}; {out['start_utc']} to "
                 f"{out['end_utc'] or 'now'}; {'finalized' if out['finalized'] else 'open'}; robots "
                 f"{', '.join(robots) or 'none'}; {out['messages']} messages in {out['segments']} segments"]
        lines.append(f"notes (last {len(notes)}):")
        lines += [f"  {n.get('time_utc', '')} {n.get('author', '')}: {n.get('text', '')}" for n in notes]
        lines.append("event counts: " + (", ".join(f"{k} {v}" for k, v in sorted(codes.items())) or "none"))
        self.note(f"query_session {out['session_id']}")
        return self._result(lines, out)


def grab_frame(url: str, timeout: float = CAMERA_TIMEOUT_S) -> tuple[bytes, int]:
    """(JPEG, capture time in UTC ns or 0) of the next frame of an MJPEG-over-HTTP stream (or of a URL
    that serves one JPEG)."""
    from robo.logger.video import capture_ns, parse_parts

    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            ctype = resp.headers.get("Content-Type", "")
            if ctype.startswith("image/jpeg"):
                return resp.read(), capture_ns({k.lower(): v for k, v in resp.headers.items()}) or 0
            m = re.search(r'boundary="?([^";]+)"?', ctype)
            boundary = m.group(1) if m else None
            if boundary and boundary.startswith("--"):
                boundary = boundary[2:]
            for jpeg, headers, _rx in parse_parts(resp, boundary, threading.Event()):
                return jpeg, capture_ns(headers) or 0
    except (OSError, ValueError, ConnectionError) as err:
        raise ToolError(f"camera {url}: {err}") from err
    raise ToolError(f"camera {url}: no frame")
