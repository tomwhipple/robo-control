"""The bus: Zenoh session, key names and typed publish/subscribe (docs/interfaces.md §1)."""
from __future__ import annotations

import json
import os
import threading
import time
from typing import Callable, Type, TypeVar

import zenoh
import robo_v1_pb2 as pb

M = TypeVar("M")

MESSAGE_TYPES: dict[str, type] = {
    "info": pb.Info,
    "state": pb.State,
    "event": pb.Event,
    "control/state": pb.ControlState,
    "control/request": pb.ControlRequest,
    "cmd/intent": pb.Intent,
    "cmd/stop": pb.Stop,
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


def message_type(key: str) -> type | None:
    return MESSAGE_TYPES.get(topic_of(key)[1])


def clock_synced() -> bool:
    """True only when this host reports a synchronised clock; macOS has no cheap answer."""
    try:
        with open("/run/systemd/timesync/synchronized"):
            return True
    except OSError:
        return False


def now_ns() -> int:
    return time.time_ns()


def _config() -> zenoh.Config:
    env = os.environ
    cfg = zenoh.Config()
    cfg.insert_json5("mode", json.dumps(env.get("ROBO_ZENOH_MODE", "peer")))
    for var, path in (("ROBO_ZENOH_LISTEN", "listen/endpoints"), ("ROBO_ZENOH_CONNECT", "connect/endpoints")):
        if env.get(var):
            cfg.insert_json5(path, json.dumps([e for e in env[var].split(",") if e]))
    if env.get("ROBO_ZENOH_SCOUTING", "1") == "0":
        # Gossip stays on: peers that share one known endpoint learn of each other through it and
        # connect directly. Zenoh peers do not relay for one another.
        cfg.insert_json5("scouting/multicast/enabled", "false")
    return cfg


class Bus:
    """One Zenoh session. Callbacks run on Zenoh's threads: hand off to your own thread."""

    def __init__(self) -> None:
        self._session = zenoh.open(_config())
        self._pubs: dict[str, zenoh.Publisher] = {}
        self._subs: list = []
        self._seq: dict[str, int] = {}
        self._lock = threading.Lock()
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
                pub = self._pubs[key] = self._session.declare_publisher(
                    key,
                    reliability=zenoh.Reliability.BEST_EFFORT if best_effort else zenoh.Reliability.RELIABLE,
                    congestion_control=zenoh.CongestionControl.DROP if best_effort else zenoh.CongestionControl.BLOCK,
                )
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

        self._subs.append(self._session.declare_subscriber(key_expr, on_sample))

    def close(self) -> None:
        self._session.close()
