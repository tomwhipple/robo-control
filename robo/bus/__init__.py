"""The bus: Zenoh session, key names and typed publish/subscribe (docs/interfaces.md §1)."""
from __future__ import annotations

import json
import os
import threading
import time
from typing import Callable, Iterator, Type, TypeVar

import zenoh
import robo_v1_pb2 as pb
from robo import clock
from robo.endpoints import (ROBO_DEFAULT_PORT, advertised_endpoints, local_ipv4_addresses,  # noqa: F401
                            robot_endpoint)

M = TypeVar("M")

MESSAGE_TYPES: dict[str, type] = {
    "info": pb.Info,
    "state": pb.State,
    "event": pb.Event,
    "control/state": pb.ControlState,
    "control/request": pb.ControlRequest,
    "cmd/intent": pb.Intent,
    "cmd/stop": pb.Stop,
    "cmd/home": pb.Home,
    "session/state": pb.SessionState,
    "session/note": pb.Note,
    "lab/simulators": pb.LabSimulators,
    "pose": pb.PoseEstimate,
    "map/tiles": pb.MapTiles,
    "map/stations": pb.MapStations,
    "map/keyframe": pb.Keyframe,
    "map/objects": pb.MapObjects,
    "map/trail": pb.MapTrail,
    "map/command": pb.MapCommand,
    "map/status": pb.MapStatus,
    "map/candidates": pb.ExploreCandidates,
    "map/choice": pb.ExploreChoice,
    "map/instruction": pb.DirectorInstruction,
    "map/director": pb.DirectorState,
    "cli/in": pb.CliLine,
    "cli/out": pb.CliOutput,
    "flight": pb.FlightRecord,
    "map/camera_view": pb.CameraView,
    "map/object_edit": pb.ObjectEdit,
    "map/object_edit_ack": pb.ObjectEditAck,
    "map/object_edits": pb.ObjectEditLog,
    "map/ask": pb.DirectorQuestion,
    "map/answer": pb.DirectorAnswer,
    # A run's record (docs/interfaces.md §15); rec/table/<name> is RecordRows (message_type).
    "rec/events": pb.RecordEvents,
    "rec/frames": pb.FrameIndex,
    "rec/run": pb.RunRecord,
    "rec/status": pb.RecordStatus,
    "rec/replay": pb.RecordRequest,
    "session/hole": pb.RecordHole,
}
REC_TABLE_PREFIX = "rec/table/"
# Published best effort (a lost message is replaced by the next) and dropped on congestion.
BEST_EFFORT = {"state", "cmd/intent", "pose"}
# Reliable, but dropped rather than blocking the publisher when the link is congested: a robot's map messages
# must never stall its control loop. Each repairs itself (a revision gap, a periodic full message, a query).
# A robot's text command line out (docs/interfaces.md §12) and its flight records (§13) are the same: neither may
# stall its adapter.
DROP_ON_CONGESTION = BEST_EFFORT | {"map/tiles", "map/stations", "map/keyframe", "map/objects", "map/trail", "map/status",
                                    "map/candidates", "map/director", "cli/out", "flight", "map/camera_view",
                                    "map/object_edits",
                                    # A run's record (§15): what is dropped stays in the robot's ring.
                                    "rec/events", "rec/frames", "rec/run", "rec/status"}


def drop_on_congestion(topic: str) -> bool:
    """True for a topic whose publisher never blocks: DROP_ON_CONGESTION, and every `rec/table/<name>` (§15)."""
    return topic in DROP_ON_CONGESTION or topic.startswith(REC_TABLE_PREFIX)


def namespace() -> str:
    return os.environ.get("ROBO_NS", "robo")


def robot_key(robot_id: str, topic: str) -> str:
    return f"{namespace()}/robot/{robot_id}/{topic}"


def session_key(topic: str) -> str:
    return f"{namespace()}/session/{topic}"


def lab_key(topic: str) -> str:
    return f"{namespace()}/lab/{topic}"


def topic_of(key: str) -> tuple[str | None, str]:
    """(robot id or None, topic) for a key in this namespace."""
    parts = key.split("/")
    if len(parts) >= 4 and parts[1] == "robot":
        return parts[2], "/".join(parts[3:])
    return None, "/".join(parts[1:])


def camera_video_key(robot_id: str, camera: str) -> str:
    return robot_key(robot_id, f"camera/{camera}/video")


def pose_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/pose`: the robot's own pose estimate (`PoseEstimate`, docs/interfaces.md §9)."""
    return robot_key(robot_id, "pose")


def map_tiles_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/tiles`: `MapTiles`; a query here answers with the whole map."""
    return robot_key(robot_id, "map/tiles")


def map_stations_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/stations`: `MapStations`, the station graph."""
    return robot_key(robot_id, "map/stations")


def map_keyframe_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/keyframe`: `Keyframe`, one per keyframe taken."""
    return robot_key(robot_id, "map/keyframe")


def map_objects_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/objects`: `MapObjects`, the labelled objects."""
    return robot_key(robot_id, "map/objects")


def map_trail_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/trail`: `MapTrail`, the path the robot drove, thinned; a query here answers with the whole trail."""
    return robot_key(robot_id, "map/trail")


def map_command_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/command`: `MapCommand`, from a console to the robot's mapper (docs/interfaces.md §10)."""
    return robot_key(robot_id, "map/command")


def map_status_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/status`: `MapStatus`, what the robot's mapper is doing."""
    return robot_key(robot_id, "map/status")


def map_candidates_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/candidates`: `ExploreCandidates`, the mapper's offer before a choice (docs/interfaces.md §11)."""
    return robot_key(robot_id, "map/candidates")


def map_choice_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/choice`: `ExploreChoice`, the explore director's answer (docs/interfaces.md §11)."""
    return robot_key(robot_id, "map/choice")


def map_object_edit_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/object_edit`: `ObjectEdit`, an operator's combine, separate or undo for the labeller."""
    return robot_key(robot_id, "map/object_edit")


def map_object_edit_ack_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/object_edit_ack`: `ObjectEditAck`, the labeller's answer to one `ObjectEdit`."""
    return robot_key(robot_id, "map/object_edit_ack")


def map_object_edits_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/object_edits`: `ObjectEditLog`, the map's edits in order."""
    return robot_key(robot_id, "map/object_edits")


def map_instruction_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/instruction`: `DirectorInstruction`, an operator's goal or hint for the explore director (§11)."""
    return robot_key(robot_id, "map/instruction")


def map_director_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/director`: `DirectorState`, what the explore director holds for the robot (§11)."""
    return robot_key(robot_id, "map/director")


def map_ask_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/ask`: a query carrying a `DirectorQuestion`; the director replies with a `DirectorAnswer` (§11)."""
    return robot_key(robot_id, "map/ask")


def map_answer_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/answer`: `DirectorAnswer`, each answer the director gave, for the record (§11)."""
    return robot_key(robot_id, "map/answer")


def cli_in_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/cli/in`: `CliLine`, a line for the robot's own command line (docs/interfaces.md §12)."""
    return robot_key(robot_id, "cli/in")


def cli_out_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/cli/out`: `CliOutput`, the robot's command line's text and the lines relayed to it."""
    return robot_key(robot_id, "cli/out")


def map_camera_view_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/map/camera_view`: `CameraView`, what the robot believes it sees in one camera frame (§14)."""
    return robot_key(robot_id, "map/camera_view")


def flight_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/flight`: `FlightRecord`, one raw flight-recorder datagram as the adapter received it (§13)."""
    return robot_key(robot_id, "flight")


def rec_events_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/rec/events`: `RecordEvents`, the robot's own event records in its recorder's order (§15)."""
    return robot_key(robot_id, "rec/events")


def rec_frames_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/rec/frames`: `FrameIndex`, the camera frames the robot's fusion took (§15)."""
    return robot_key(robot_id, "rec/frames")


def rec_table_key(robot_id: str, name: str) -> str:
    """`<ns>/robot/<id>/rec/table/<name>`: `RecordRows`, rows of one of the robot's tables as CSV text (§15)."""
    if not name or "/" in name or name in ("*", "**"):
        raise ValueError(f"not a table name: {name!r}")
    return robot_key(robot_id, REC_TABLE_PREFIX + name)


def rec_run_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/rec/run`: `RunRecord`, a run's start and end (§15)."""
    return robot_key(robot_id, "rec/run")


def rec_status_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/rec/status`: `RecordStatus`, what the robot's ring holds, every second (§15)."""
    return robot_key(robot_id, "rec/status")


def rec_replay_key(robot_id: str) -> str:
    """`<ns>/robot/<id>/rec/replay`: a query carrying a `RecordRequest`; the robot replies with a `RecordReply` (§15)."""
    return robot_key(robot_id, "rec/replay")


def session_hole_key() -> str:
    """`<ns>/session/hole`: `RecordHole`, a gap in the session's record the logger could not fill (§15)."""
    return session_key("hole")


def lab_pose_key(robot_id: str) -> str:
    """`<ns>/lab/pose/<robot>`: the robot's pose in the lab frame from the lab cameras (docs/lab-tags.md)."""
    return lab_key(f"pose/{robot_id}")


def lab_tags_key(camera: str) -> str:
    """`<ns>/lab/camera/<camera>/tags`: what the tag service saw in each frame of a lab camera."""
    return lab_key(f"camera/{camera}/tags")


def host_clock_key(host: str | None = None) -> str:
    return f"{namespace()}/host/{host or clock.hostname()}/clock"


def host_of_clock_topic(topic: str) -> str | None:
    """The host of a `host/<host>/clock` topic, else None."""
    parts = topic.split("/")
    return parts[1] if len(parts) == 3 and parts[0] == "host" and parts[2] == "clock" else None


def message_type(key: str) -> type | None:
    topic = topic_of(key)[1]
    if topic.startswith("camera/") and topic.endswith("/video"):
        return pb.VideoRecording
    if topic.startswith(REC_TABLE_PREFIX) and len(topic) > len(REC_TABLE_PREFIX):
        return pb.RecordRows
    if host_of_clock_topic(topic):
        return pb.HostClock
    if topic.startswith("lab/pose/"):
        return pb.LabPose
    if topic.startswith("lab/camera/") and topic.endswith("/tags"):
        return pb.LabTags
    return MESSAGE_TYPES.get(topic)


def host_clock_message(state: clock.ClockState, host: str | None = None) -> pb.HostClock:
    return pb.HostClock(host=host or clock.hostname(), synced=state.synced, method=state.method,
                        server=state.server, stratum=state.stratum, offset_known=state.offset_ms is not None,
                        offset_ms=state.offset_ms or 0.0, error_ms=state.error_ms or 0.0, detail=state.detail,
                        checked_ns=state.checked_ns)


def host_clock_dict(m: pb.HostClock) -> dict:
    """A HostClock as the session manifest records it."""
    return {"synced": m.synced, "method": m.method, "server": m.server, "stratum": m.stratum,
            "offset_ms": m.offset_ms if m.offset_known else None,
            "error_ms": m.error_ms if m.offset_known else None, "detail": m.detail, "checked_ns": m.checked_ns}


CLOCK_REPORT_S = 10.0
REOPEN_CLOSE_TIMEOUT_S = 10.0   # Bus.reopen: how long the old session may take to close (and free its listening port)
REOPEN_RETRY_S = 2.0           # ... and how often a failed open of the new one is tried again


def clock_synced() -> bool:
    """True only when this host's clock is known to be synchronised (robo/clock.py)."""
    return clock.current().synced


def now_ns() -> int:
    return time.time_ns()


def _env_list(var: str) -> list[str]:
    return [e for e in os.environ.get(var, "").split(",") if e]


def env_connect() -> list[str]:
    return _env_list("ROBO_ZENOH_CONNECT")


def env_scouting() -> bool:
    return os.environ.get("ROBO_ZENOH_SCOUTING", "1") != "0"


def _config(listen: list[str], connect: list[str], scouting: bool) -> zenoh.Config:
    cfg = zenoh.Config()
    cfg.insert_json5("mode", json.dumps(os.environ.get("ROBO_ZENOH_MODE", "peer")))
    if listen:
        cfg.insert_json5("listen/endpoints", json.dumps(listen))
    if connect:
        cfg.insert_json5("connect/endpoints", json.dumps(connect))
    if not scouting:
        # Gossip stays on: peers that share one known endpoint learn of each other through it and
        # connect directly. Zenoh peers do not relay for one another.
        cfg.insert_json5("scouting/multicast/enabled", "false")
    return cfg


class Bus:
    """One Zenoh session. Callbacks run on Zenoh's threads: hand off to your own thread.

    `connect`, `scouting` and `listen` default to the environment (ROBO_ZENOH_*).
    """

    def __init__(self, connect: list[str] | None = None, scouting: bool | None = None, *,
                 listen: list[str] | None = None) -> None:
        self.listen = list(listen) if listen is not None else _env_list("ROBO_ZENOH_LISTEN")
        self.connect = list(connect) if connect is not None else env_connect()
        self.scouting = scouting if scouting is not None else env_scouting()
        # None only while `reopen` replaces it.
        self._session: zenoh.Session | None = zenoh.open(_config(self.listen, self.connect, self.scouting))
        self._pubs: dict[str, zenoh.Publisher] = {}
        self._handles: list = []
        # What `subscribe` and `serve` declared, to declare again on a reopened session: (kind, key expr, callback).
        self._decls: list[tuple[str, str, Callable]] = []
        self.reopened = 0
        self._seq: dict[str, int] = {}
        # Never held across a Zenoh call: Zenoh may hold its own locks while it runs a callback, and a
        # callback may publish.
        self._lock = threading.Lock()
        self._closed = False
        self._clock_key = host_clock_key()
        self._clock_reported: tuple[float, bool] | None = None   # (monotonic time, synced) of the last report
        clock.current()   # start the check now, so the first messages carry its answer

    def header(self, key: str, sim_time_ns: int = 0) -> pb.Header:
        with self._lock:
            seq = self._seq[key] = self._seq.get(key, 0) + 1
        return pb.Header(source_time_ns=now_ns(), synced=clock_synced(), seq=seq, sim_time_ns=sim_time_ns)

    def publish(self, key: str, msg) -> None:
        """Publish msg on key, stamping its header if it has none; report this host's clock when due."""
        self._put(key, msg)
        if key != self._clock_key:
            self._report_clock()

    def _report_clock(self) -> None:
        st = clock.current()
        now = time.monotonic()
        with self._lock:
            last = self._clock_reported
            if last is not None and last[1] == st.synced and now - last[0] < CLOCK_REPORT_S:
                return
            self._clock_reported = (now, st.synced)
        self._put(self._clock_key, host_clock_message(st))

    def _put(self, key: str, msg) -> None:
        if not msg.header.source_time_ns:
            msg.header.CopyFrom(self.header(key))
        with self._lock:
            session = self._session
            pub = self._pubs.get(key)
        if session is None:
            return                      # being reopened: lost, as on a link that is gone
        try:
            if pub is None:
                topic = topic_of(key)[1]
                pub = session.declare_publisher(
                    key,
                    reliability=zenoh.Reliability.BEST_EFFORT if topic in BEST_EFFORT else zenoh.Reliability.RELIABLE,
                    congestion_control=(zenoh.CongestionControl.DROP if drop_on_congestion(topic)
                                        else zenoh.CongestionControl.BLOCK),
                )
                with self._lock:
                    if self._session is session:
                        pub = self._pubs.setdefault(key, pub)
            pub.put(msg.SerializeToString())
        except Exception:
            if self._session is session:
                raise
            # The session was closed under us by `reopen`: lost, as above.

    def subscribe(self, key_expr: str, callback: Callable[[str, object], None], cls: Type[M] | None = None) -> None:
        """callback(key, message). Without cls the type comes from the key; unknown keys get raw bytes."""

        def on_sample(sample: zenoh.Sample) -> None:
            key = str(sample.key_expr)
            typ = cls or message_type(key)
            data = sample.payload.to_bytes()
            if typ is None:
                callback(key, data)
                return
            msg = typ()
            try:
                msg.ParseFromString(data)
            except Exception:
                return
            callback(key, msg)

        self._declare("subscriber", key_expr, on_sample)

    def _declare(self, kind: str, key_expr: str, callback: Callable) -> None:
        """Declare a subscriber or queryable now, and again on every session `reopen` opens."""
        with self._lock:
            self._decls.append((kind, key_expr, callback))
            session = self._session
        if session is None:
            return                      # being reopened: `reopen` declares it on the new session
        try:
            handle = _declare_on(session, kind, key_expr, callback)
        except Exception:
            if self._session is session:
                raise
            return                      # closed under us by `reopen`, which declares it on the new session
        with self._lock:
            self._handles.append(handle)

    def serve(self, key: str, handler: Callable[..., object], cls: Type[M], *, keyed: bool = False) -> None:
        """Answer the Zenoh queries on key: handler(request) runs on a thread of its own per query and returns
        the reply message, which is sent once (its header stamped), or a list of reply messages, each sent in turn
        (a whole map in parts: `request_all` collects them; an empty list: no reply). A request that does not parse is
        not answered. `keyed`: handler(key asked, request), for a key expression with a wildcard (`robot/*/map/ask`)."""

        def run(query: zenoh.Query, req: M) -> None:
            try:
                result = handler(str(query.key_expr), req) if keyed else handler(req)
                for reply in (result if isinstance(result, (list, tuple)) else [result]):
                    if not reply.header.source_time_ns:
                        reply.header.CopyFrom(self.header(key))
                    query.reply(query.key_expr, reply.SerializeToString())
            except Exception as exc:  # the asker gets no reply and times out; say why here
                print(f"bus: answering {key} failed: {exc!r}", flush=True)
            finally:
                query.drop()

        def on_query(query: zenoh.Query) -> None:
            req = cls()
            try:
                req.ParseFromString(query.payload.to_bytes() if query.payload is not None else b"")
            except Exception:
                query.drop()
                return
            threading.Thread(target=run, args=(query, req), name=f"serve:{key}", daemon=True).start()

        self._declare("queryable", key, on_query)

    def request(self, key: str, msg, reply_cls: Type[M], timeout_s: float) -> M | None:
        """Send msg as a Zenoh query on key and return the first reply that parses as reply_cls, or None when
        none came within timeout_s (nobody answers on key, or not in time)."""
        if not msg.header.source_time_ns:
            msg.header.CopyFrom(self.header(key))
        for data in self._get(key, msg, timeout_s):
            out = reply_cls()
            try:
                out.ParseFromString(data)
            except Exception:
                continue
            return out
        return None

    def _get(self, key: str, msg, timeout_s: float, **kw) -> Iterator[bytes]:
        """The payloads of the replies to a query, as they come. None while `reopen` replaces the session, and none
        more once it has closed the session the query went out on."""
        session = self._session
        if session is None:
            return
        try:
            for r in session.get(key, payload=msg.SerializeToString(), timeout=timeout_s, **kw):
                if r.ok is not None:
                    yield r.ok.payload.to_bytes()
        except Exception:
            if self._session is session:
                raise

    def request_all(self, key: str, msg, reply_cls: Type[M], timeout_s: float) -> list[M]:
        """Like `request`, but every reply that parses as reply_cls, in arrival order, until the query ends or
        timeout_s passes (an answerer that sends several messages, a map in parts)."""
        if not msg.header.source_time_ns:
            msg.header.CopyFrom(self.header(key))
        out: list[M] = []
        for data in self._get(key, msg, timeout_s, consolidation=zenoh.ConsolidationMode.NONE):
            m = reply_cls()
            try:
                m.ParseFromString(data)
            except Exception:
                continue
            out.append(m)
        return out

    def peers(self) -> set[str]:
        """The Zenoh ids of the peers this session has a transport to now (empty while it is being reopened)."""
        session = self._session
        if session is None:
            return set()
        try:
            return {str(z) for z in session.info.peers_zid()}
        except Exception:
            return set()

    def zid(self) -> str:
        session = self._session
        return str(session.info.zid()) if session is not None else ""

    def reopen(self, close_timeout_s: float = REOPEN_CLOSE_TIMEOUT_S, retry_s: float = REOPEN_RETRY_S) -> bool:
        """Close the Zenoh session and open a new one with the same configuration (a new Zenoh id), declaring again
        every subscriber and queryable: the cure for a link that routes nothing (robo-control#192). Meanwhile a
        publish is lost and a query has no answer. The old session's listening endpoint must be free before the new
        one binds it, so the close is waited for (at most close_timeout_s) and a failed open is tried again every
        retry_s until it works or the bus is closed. False when the bus was closed meanwhile."""
        with self._lock:
            if self._closed:
                return False
            old, self._session = self._session, None
            self._pubs = {}
            self._handles = []
        if old is not None:
            closer = threading.Thread(target=_close_quietly, args=(old,), name="bus-reopen-close", daemon=True)
            closer.start()
            closer.join(close_timeout_s)
        while True:
            try:
                session = zenoh.open(_config(self.listen, self.connect, self.scouting))
                break
            except Exception as exc:
                print(f"bus: reopening the Zenoh session failed: {exc!r}; trying again in {retry_s:g} s", flush=True)
                with self._lock:
                    if self._closed:
                        return False
                time.sleep(retry_s)
        handles = []
        for kind, key_expr, callback in list(self._decls):
            handles.append(_declare_on(session, kind, key_expr, callback))
        with self._lock:
            if self._closed:
                _close_quietly(session)
                return False
            # A declaration added while the session was None (none had a session to go on) is declared now.
            for kind, key_expr, callback in self._decls[len(handles):]:
                handles.append(_declare_on(session, kind, key_expr, callback))
            self._session, self._handles = session, handles
            self.reopened += 1
        return True

    def close(self, timeout_s: float = 3.0) -> None:
        """Close the session. Waits at most timeout_s for Zenoh (a session still trying to reach an
        endpoint that never answered can take ~10 s to close); the rest finishes in the background."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            session = self._session
        if session is None:
            return                      # `reopen` sees the bus closed and closes what it opened
        closer = threading.Thread(target=_close_quietly, args=(session,), name="bus-close", daemon=True)
        closer.start()
        closer.join(timeout_s)


def _declare_on(session: zenoh.Session, kind: str, key_expr: str, callback: Callable):
    if kind == "subscriber":
        return session.declare_subscriber(key_expr, callback)
    return session.declare_queryable(key_expr, callback)


def _close_quietly(session: zenoh.Session) -> None:
    try:
        session.close()
    except Exception:
        pass
