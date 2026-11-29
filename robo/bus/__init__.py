"""The bus: Zenoh session, key names and typed publish/subscribe (docs/interfaces.md §1)."""
from __future__ import annotations

import json
import os
import threading
import time
from typing import Callable, Type, TypeVar

import zenoh
import robo_v1_pb2 as pb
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
}
BEST_EFFORT = {"state", "cmd/intent"}


def namespace() -> str:
    return os.environ.get("ROBO_NS", "robo")


def robot_key(robot_id: str, topic: str) -> str:
    return f"{namespace()}/robot/{robot_id}/{topic}"


def session_key(topic: str) -> str:
    return f"{namespace()}/session/{topic}"


def topic_of(key: str) -> tuple[str | None, str]:
    """(robot id or None, topic) for a key in this namespace."""
    parts = key.split("/")
    if len(parts) >= 4 and parts[1] == "robot":
        return parts[2], "/".join(parts[3:])
    return None, "/".join(parts[1:])


def camera_video_key(robot_id: str, camera: str) -> str:
    return robot_key(robot_id, f"camera/{camera}/video")


def message_type(key: str) -> type | None:
    topic = topic_of(key)[1]
    if topic.startswith("camera/") and topic.endswith("/video"):
        return pb.VideoRecording
    return MESSAGE_TYPES.get(topic)


def clock_synced() -> bool:
    """True only when this host reports a synchronised clock; macOS has no cheap answer."""
    try:
        with open("/run/systemd/timesync/synchronized"):
            return True
    except OSError:
        return False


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
        self._session = zenoh.open(_config(self.listen, self.connect, self.scouting))
        self._pubs: dict[str, zenoh.Publisher] = {}
        self._handles: list = []
        self._seq: dict[str, int] = {}
        # Never held across a Zenoh call: Zenoh may hold its own locks while it runs a callback, and a
        # callback may publish.
        self._lock = threading.Lock()
        self._closed = False
        self._synced = clock_synced()

    def header(self, key: str, sim_time_ns: int = 0) -> pb.Header:
        with self._lock:
            seq = self._seq[key] = self._seq.get(key, 0) + 1
        return pb.Header(source_time_ns=now_ns(), synced=self._synced, seq=seq, sim_time_ns=sim_time_ns)

    def publish(self, key: str, msg) -> None:
        """Publish msg on key, stamping its header if it has none."""
        if not msg.header.source_time_ns:
            msg.header.CopyFrom(self.header(key))
        with self._lock:
            pub = self._pubs.get(key)
        if pub is None:
            best_effort = topic_of(key)[1] in BEST_EFFORT
            pub = self._session.declare_publisher(
                key,
                reliability=zenoh.Reliability.BEST_EFFORT if best_effort else zenoh.Reliability.RELIABLE,
                congestion_control=zenoh.CongestionControl.DROP if best_effort else zenoh.CongestionControl.BLOCK,
            )
            with self._lock:
                pub = self._pubs.setdefault(key, pub)
        pub.put(msg.SerializeToString())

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

        handle = self._session.declare_subscriber(key_expr, on_sample)
        with self._lock:
            self._handles.append(handle)

    def close(self, timeout_s: float = 3.0) -> None:
        """Close the session. Waits at most timeout_s for Zenoh (a session still trying to reach an
        endpoint that never answered can take ~10 s to close); the rest finishes in the background."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
        closer = threading.Thread(target=_close_quietly, args=(self._session,), name="bus-close", daemon=True)
        closer.start()
        closer.join(timeout_s)


def _close_quietly(session: zenoh.Session) -> None:
    try:
        session.close()
    except Exception:
        pass
