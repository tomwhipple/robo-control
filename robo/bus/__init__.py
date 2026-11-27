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


class _Sub:
    def __init__(self, key_expr: str, callback: Callable[[str, object], None], cls: type | None) -> None:
        self.key_expr, self.callback, self.cls = key_expr, callback, cls


class Bus:
    """One Zenoh session. Callbacks run on Zenoh's threads: hand off to your own thread.

    `connect`, `scouting` and `listen` default to the environment (ROBO_ZENOH_*). `reconnect()` swaps
    the session for one with other endpoints and keeps every subscription.
    """

    def __init__(self, connect: list[str] | None = None, scouting: bool | None = None, *,
                 listen: list[str] | None = None) -> None:
        self.listen = list(listen) if listen is not None else _env_list("ROBO_ZENOH_LISTEN")
        self.connect = list(connect) if connect is not None else env_connect()
        self.scouting = scouting if scouting is not None else env_scouting()
        self._session = zenoh.open(_config(self.listen, self.connect, self.scouting))
        self._pubs: dict[str, zenoh.Publisher] = {}
        self._subs: list[_Sub] = []
        self._handles: list = []
        self._seq: dict[str, int] = {}
        # Never held across a Zenoh call: Zenoh may hold its own locks while it runs a callback, and a
        # callback may publish.
        self._lock = threading.Lock()
        # Samples are delivered only from the current generation's session; reconnect() bumps it.
        self._gen_lock = threading.Condition()
        self._generation = 0
        self._session_generation = 0
        self._in_flight = 0
        self._local = threading.local()
        self._reconnect_lock = threading.Lock()
        self._closers: list[threading.Thread] = []
        self._closed = False
        self._listeners: list[Callable[[int], None]] = []
        self._synced = clock_synced()

    @property
    def generation(self) -> int:
        """Bumped by every reconnect()."""
        return self._generation

    @property
    def delivering_generation(self) -> int:
        """Inside a subscription callback: the generation of the session the sample came from."""
        return getattr(self._local, "generation", self._generation)

    def on_reconnect(self, fn: Callable[[int], None]) -> None:
        """fn(new_generation), called by reconnect() once the old session's callbacks have finished and
        before the new session delivers anything (on the reconnecting thread)."""
        self._listeners.append(fn)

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
            session, generation = self._session, self._session_generation
        try:
            if pub is None:
                best_effort = topic_of(key)[1] in BEST_EFFORT
                pub = session.declare_publisher(
                    key,
                    reliability=zenoh.Reliability.BEST_EFFORT if best_effort else zenoh.Reliability.RELIABLE,
                    congestion_control=zenoh.CongestionControl.DROP if best_effort else zenoh.CongestionControl.BLOCK,
                )
                with self._lock:
                    if generation == self._session_generation:
                        pub = self._pubs.setdefault(key, pub)
            pub.put(msg.SerializeToString())
        except zenoh.ZError:
            if generation == self._session_generation:
                raise
            # The session reconnect() replaced is closing: the message is dropped.

    def subscribe(self, key_expr: str, callback: Callable[[str, object], None], cls: Type[M] | None = None) -> None:
        """callback(key, message). Without cls the type comes from the key; unknown keys get raw bytes."""
        sub = _Sub(key_expr, callback, cls)
        with self._lock:
            self._subs.append(sub)
            session, generation = self._session, self._session_generation
        handle = self._declare(session, sub, generation)
        with self._lock:
            self._handles.append(handle)

    def _declare(self, session: zenoh.Session, sub: _Sub, generation: int):
        def on_sample(sample: zenoh.Sample) -> None:
            with self._gen_lock:
                if generation != self._generation:
                    return
                self._in_flight += 1
            outer = getattr(self._local, "generation", None)
            self._local.generation = generation
            try:
                key = str(sample.key_expr)
                typ = sub.cls or message_type(key)
                data = sample.payload.to_bytes()
                if typ is None:
                    sub.callback(key, data)
                    return
                msg = typ()
                try:
                    msg.ParseFromString(data)
                except Exception:
                    return
                sub.callback(key, msg)
            finally:
                if outer is None:
                    del self._local.generation
                else:
                    self._local.generation = outer
                with self._gen_lock:
                    self._in_flight -= 1
                    self._gen_lock.notify_all()

        return session.declare_subscriber(sub.key_expr, on_sample)

    def reconnect(self, connect: list[str] | None, scouting: bool | None = None, *,
                  drain_timeout_s: float = 2.0) -> int:
        """Replace the session with one that connects to `connect` (None or [] = no endpoint), with
        multicast scouting `scouting` (None = on exactly when there is no endpoint); listen and mode stay
        as they were. Every subscription is declared again on the new session and cached publishers are
        dropped. When this returns, no callback of the old session is running or will run. Returns the
        new generation. Raises zenoh.ZError if the new session cannot be opened (the old one is kept).

        Blocks for about half a second (zenoh.open); call it off a GUI thread. An unreachable endpoint
        does not fail: Zenoh keeps retrying it in the background.
        """
        connect = list(connect or [])
        scouting = (not connect) if scouting is None else scouting
        with self._reconnect_lock:
            if self._closed:
                raise RuntimeError("the bus is closed")
            new = zenoh.open(_config(self.listen, connect, scouting))
            mine = 1 if getattr(self._local, "generation", None) is not None else 0
            with self._gen_lock:
                self._generation += 1
                generation = self._generation
                # Callbacks already past the generation check finish first (but not one that is
                # calling us: it cannot finish until we return).
                self._gen_lock.wait_for(lambda: self._in_flight <= mine, timeout=drain_timeout_s)
            for fn in list(self._listeners):
                fn(generation)
            with self._lock:
                old, old_handles = self._session, self._handles
                self._session, self._session_generation, self._handles = new, generation, []
                self._pubs = {}
                subs = list(self._subs)
                self.connect, self.scouting = connect, scouting
            # A subscribe() from here on sees the new session and declares itself.
            handles = [self._declare(new, sub, generation) for sub in subs]
            with self._lock:
                self._handles.extend(handles)
            # Closing a session whose endpoint never answered can take ~10 s.
            closer = threading.Thread(target=_close_quietly, args=(old, old_handles), name="bus-close",
                                      daemon=True)
            closer.start()
            self._closers = [t for t in self._closers if t.is_alive()] + [closer]
        return generation

    def close(self, timeout_s: float = 3.0) -> None:
        """Close the session. Waits at most timeout_s for Zenoh (a session still trying to reach an
        endpoint that never answered can take ~10 s to close); the rest finishes in the background."""
        with self._reconnect_lock:
            if self._closed:
                return
            self._closed = True
            with self._gen_lock:
                self._generation += 1
            closer = threading.Thread(target=_close_quietly, args=(self._session,), name="bus-close", daemon=True)
            closer.start()
            deadline = time.monotonic() + timeout_s
            for t in self._closers + [closer]:
                t.join(max(0.0, deadline - time.monotonic()))


def _close_quietly(session: zenoh.Session, _handles: list | None = None) -> None:
    try:
        session.close()
    except Exception:
        pass
