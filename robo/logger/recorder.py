"""The recorder: bus messages in, one MCAP and manifest per session out (docs/recording.md)."""
from __future__ import annotations

import collections
import datetime as dt
import hashlib
import json
import os
import queue
import re
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from mcap.writer import CompressionType, Writer as McapWriter
from mcap_protobuf.schema import register_schema

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import clock

MANIFEST_VERSION = 1
CONTEXT_PERIOD_S = 10.0
FLUSH_PERIOD_S = 1.0
MANIFEST_PERIOD_S = 2.0
STATE_PERIOD_S = 1.0
QUEUE_SIZE = 20000
RING_MAX = 50000
RETRY_AFTER_FAILURE_S = 10.0
# Modes a robot can sit in for hours without anyone driving it (a rover on the bench with a low pack):
# a State in one of them is activity only when an actuator's value changes. MOVING is never resting, even
# with a SLOWED flag: the rover is driving.
RESTING_MODES = {"", "IDLE", "NO_LINK", "LOW_PACK"}
CONTEXT_TOPICS = {"info", "control/state"}
HOST_CLOCK_FRESH_S = 30
LOGGER_AUTHOR = "logger"
REPO_ROOT = Path(__file__).resolve().parents[2]


def default_sessions_dir() -> str:
    return os.environ.get("ROBO_SESSIONS_DIR") or str(Path.home() / "robo-sessions")


def utc_iso(ns: int) -> str:
    t = dt.datetime.fromtimestamp(ns / 1e9, dt.timezone.utc)
    return t.strftime("%Y-%m-%dT%H:%M:%S.") + f"{t.microsecond // 1000:03d}Z"


def schema_provenance() -> dict[str, Any]:
    proto = REPO_ROOT / "schemas" / "robo_v1.proto"
    commit: str | None = None
    dirty: bool | None = None
    try:
        commit = subprocess.run(["git", "-C", str(REPO_ROOT), "rev-parse", "HEAD"], capture_output=True,
                                text=True, timeout=5, check=True).stdout.strip()
        dirty = bool(subprocess.run(["git", "-C", str(REPO_ROOT), "status", "--porcelain", "--", "schemas"],
                                    capture_output=True, text=True, timeout=5, check=True).stdout.strip())
    except (OSError, subprocess.SubprocessError):
        pass
    sha = hashlib.sha256(proto.read_bytes()).hexdigest() if proto.exists() else None
    return {"git_commit": commit, "schemas_dirty": dirty, "proto_sha256": sha}


@dataclass
class _Entry:
    key: str
    msg: Any
    recv_ns: int
    written: bool = False


def header_time(msg: Any) -> int:
    if isinstance(msg, (bytes, bytearray)):
        return 0
    h = getattr(msg, "header", None)
    return int(h.source_time_ns) if h is not None else 0


def _sanitize(s: str) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]", "_", s)


class Recorder:
    def __init__(self, bus: robo_bus.Bus, sessions_dir: str | Path, idle_s: float = 180.0, preroll_s: float = 5.0,
                 session_gap_s: float = 1800.0, label: str = "", service: bool = False) -> None:
        self.bus = bus
        self.sessions_dir = Path(sessions_dir).expanduser()
        self.idle_ns = int(idle_s * 1e9)
        self.preroll_ns = int(preroll_s * 1e9)
        self.gap_ns = int(session_gap_s * 1e9)
        self.label = label
        self.service = service
        self.ns = robo_bus.namespace()
        self.host = socket.gethostname()

        self._q: queue.Queue[tuple[str, Any, int]] = queue.Queue(QUEUE_SIZE)
        self._enqueue_lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._stopped_input = False
        self.dropped = 0

        self._ring: collections.deque[_Entry] = collections.deque(maxlen=RING_MAX)
        self._ctx_latest: dict[str, _Entry] = {}
        self._ctx_written_ns: dict[str, int] = {}
        self._info: dict[str, Any] = {}
        self._synced: dict[str, bool] = {}
        self._hosts: dict[str, tuple[int, dict[str, Any]]] = {}   # host -> (receipt ns, its latest HostClock)
        self._last_intent: dict[str, dict[str, float]] = {}
        self._last_actuators: dict[str, list[tuple[str, float, float]]] = {}
        self._last_activity_ns = 0
        self._started_ns = time.time_ns()

        self._recording = False
        self._sess: dict[str, Any] | None = None
        self._retry_at_ns = 0
        self.error: str | None = None
        self._last_flush = 0.0
        self._last_manifest = 0.0
        self._last_state = 0.0
        self._dirty = False

    def start(self) -> None:
        self.sessions_dir.mkdir(parents=True, exist_ok=True)
        self._thread = threading.Thread(target=self._run, name="logger-writer", daemon=True)
        self._thread.start()
        self.bus.subscribe(f"{self.ns}/**", self._on_sample)

    def stop(self) -> None:
        self._stopped_input = True
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=30)

    def _on_sample(self, key: str, msg: Any) -> None:
        if self._stopped_input:
            return
        with self._enqueue_lock:
            try:
                self._q.put_nowait((key, msg, time.time_ns()))
            except queue.Full:
                self.dropped += 1

    def _run(self) -> None:
        while True:
            try:
                item = self._q.get(timeout=0.1)
            except queue.Empty:
                item = None
            if item is not None:
                try:
                    self._handle(*item)
                except Exception as exc:
                    self._fail(exc)
            elif self._stop.is_set():
                break
            try:
                self._tick()
            except Exception as exc:
                self._fail(exc)
        try:
            self._close_session()
        except Exception as exc:
            self._warn(f"finalising failed: {exc!r}")

    def _warn(self, text: str) -> None:
        print(f"logger: {text}", file=sys.stderr, flush=True)

    def _is_activity(self, key: str, msg: Any) -> bool:
        if isinstance(msg, (bytes, bytearray)):
            return False
        rid, topic = robo_bus.topic_of(key)
        if topic == "cmd/intent":
            ch = dict(msg.channels)
            last = self._last_intent.get(rid or "", {})
            changed = any(ch.get(k, 0.0) != last.get(k, 0.0) for k in ch.keys() | last.keys())
            self._last_intent[rid or ""] = ch
            # A held setpoint (a camera pan) is not activity; steady driving shows in State.
            return changed
        if topic == "state":
            # An actuator's `active` flag is not motion: roverd marks the pan servo active whenever the link is
            # up, holding still. Motion is a non-resting mode or a commanded or applied value that changed.
            acts = [(a.name, round(a.commanded, 3), round(a.applied, 3)) for a in msg.actuators]
            last = self._last_actuators.get(rid or "")
            self._last_actuators[rid or ""] = acts
            return msg.mode not in RESTING_MODES or (last is not None and acts != last)
        if topic == "session/note":
            return msg.author != LOGGER_AUTHOR
        # A director's answer (map/answer) is someone's question about the robot: recorded, like a note (robo-control#173).
        return topic in ("cmd/stop", "cmd/home", "control/request", "event", "cli/in", "map/answer")

    def _observe(self, e: _Entry) -> None:
        rid, topic = robo_bus.topic_of(e.key)
        if isinstance(e.msg, (bytes, bytearray)):
            return
        if rid and topic == "info":
            self._info[rid] = e.msg
        if rid and isinstance(e.msg, pb.VideoRecording):
            self._observe_video(rid, e.msg)
        if rid and hasattr(e.msg, "header") and topic in ("info", "state", "control/state"):
            self._synced[rid] = bool(e.msg.header.synced)
        host = robo_bus.host_of_clock_topic(topic) if rid is None else None
        if host and isinstance(e.msg, pb.HostClock):
            self._hosts[host] = (e.recv_ns, robo_bus.host_clock_dict(e.msg))
            if self._sess is not None:
                self._sess["hosts"][host] = self._hosts[host][1]
        if topic in CONTEXT_TOPICS:
            self._ctx_latest[e.key] = e

    def _observe_video(self, rid: str, v: Any) -> None:
        """A camera reports a recording file of this session: list it in the manifest (it is not activity)."""
        s = self._sess
        if s is None or v.session_id != s["id"] or not v.path:
            return
        s["video"][v.path] = {
            "robot": rid, "camera": v.camera, "path": v.path, "start_ns": v.start_ns, "frames_path": v.frames_path,
            "end_ns": v.end_ns, "frames": v.frames, "format": v.format, "timestamp_source": v.timestamp_source,
            "drops": v.drops, "active": v.active}
        s["end_ns"] = max(s["end_ns"], v.end_ns)  # the session's span covers its video

    def _handle(self, key: str, msg: Any, t: int) -> None:
        e = _Entry(key, msg, t)
        self._maybe_pause(t)
        self._observe(e)
        activity = self._is_activity(key, msg)
        if activity:
            self._last_activity_ns = t
        if self._recording:
            self._write(e)
            return
        self._ring.append(e)
        while self._ring and t - self._ring[0].recv_ns > self.preroll_ns:
            self._ring.popleft()
        if activity:
            if t >= self._retry_at_ns:
                self._begin_segment(t)
        elif self._sess is not None and robo_bus.topic_of(key)[1] in CONTEXT_TOPICS:
            if t - self._ctx_written_ns.get(key, 0) >= CONTEXT_PERIOD_S * 1e9:
                self._write(e)

    def _maybe_pause(self, now_ns: int) -> None:
        if self._recording and now_ns - self._last_activity_ns > self.idle_ns:
            self._end_segment()

    def _tick(self) -> None:
        now = time.time_ns()
        mono = time.monotonic()
        self._maybe_pause(now)
        if self._sess is not None and not self._recording and now - self._last_activity_ns > self.gap_ns:
            self._close_session()
        if self._sess is not None and mono - self._last_flush >= FLUSH_PERIOD_S:
            self._last_flush = mono
            if self._dirty:
                self._sess["writer"].flush()
                self._dirty = False
        if self._sess is not None and mono - self._last_manifest >= MANIFEST_PERIOD_S:
            self._last_manifest = mono
            self._write_manifest()
        if mono - self._last_state >= STATE_PERIOD_S:
            self._last_state = mono
            self._publish_state(now)

    def _publish_state(self, now: int) -> None:
        s = self._sess
        last = self._last_activity_ns or self._started_ns
        self.bus.publish(robo_bus.session_key("state"), pb.SessionState(
            recording=self._recording,
            session_id=s["id"] if s else "",
            path=str(s["dir"]) if s else "",
            idle_s=max(0.0, (now - last) / 1e9),
            messages=s["messages"] if s else 0,
            bytes=s["bytes"] if s else 0,
            service=self.service, host=self.host, pid=os.getpid(), sessions_dir=str(self.sessions_dir)))

    def _begin_segment(self, now: int) -> None:
        pending = [e for e in self._ring if not e.written]
        if self._sess is None:
            for e in self._ctx_latest.values():
                e.written = False
            pending = [e for e in self._ring]
            ids = {id(e) for e in pending}
            ctx = [e for e in self._ctx_latest.values() if id(e) not in ids]
            pending = sorted(ctx, key=lambda e: e.recv_ns) + pending
            self._open_session(pending, now)
        self._recording = True
        self._sess["segments"].append({"start_ns": pending[0].recv_ns if pending else now,
                                       "end_ns": pending[0].recv_ns if pending else now})
        for e in pending:
            self._write(e)
        self._ring.clear()
        self._write_manifest()

    def _end_segment(self) -> None:
        self._recording = False
        if self._sess is not None:
            self._sess["writer"].flush()
            self._dirty = False
            self._write_manifest()

    def _open_session(self, entries: list[_Entry], now: int) -> None:
        robots = sorted({r for e in entries if (r := robo_bus.topic_of(e.key)[0])})
        start = dt.datetime.fromtimestamp(entries[0].recv_ns / 1e9 if entries else now / 1e9, dt.timezone.utc)
        base = start.strftime("%Y%m%d-%H%M%SZ") + "-" + (_sanitize("+".join(robots))[:40] or "none")
        self.sessions_dir.mkdir(parents=True, exist_ok=True)
        name, n = base, 1
        while True:
            try:
                (self.sessions_dir / name).mkdir()
                break
            except FileExistsError:
                n += 1
                name = f"{base}-{n}"
        d = self.sessions_dir / name
        f = open(d / "bus.mcap", "wb")
        w = McapWriter(f, chunk_size=1024 * 1024, compression=CompressionType.ZSTD)
        w.start(profile="", library="robo-logger")
        self._sess = {"id": name, "dir": d, "file": f, "writer": w, "channels": {}, "schemas": {},
                      "start_ns": entries[0].recv_ns if entries else now, "end_ns": 0,
                      "segments": [], "video": {}, "messages": 0, "bytes": 0, "topics": {}, "notes": [],
                      "robots": set(), "clock_start": robo_bus.clock_synced(), "dropped_at_start": self.dropped,
                      "logger_clock": clock.current().as_dict(),
                      # Hosts heard from shortly before the start: a publishing host reports every 10 s.
                      "hosts": {h: d for h, (t, d) in self._hosts.items() if now - t <= HOST_CLOCK_FRESH_S * 1e9}}
        self._ctx_written_ns.clear()
        self.error = None

    def _channel(self, key: str, msg: Any) -> int:
        s = self._sess
        ch = s["channels"].get(key)
        if ch is not None:
            return ch
        w: McapWriter = s["writer"]
        if isinstance(msg, (bytes, bytearray)):
            ch = w.register_channel(topic=key, message_encoding="raw", schema_id=0)
        else:
            cls = type(msg)
            sid = s["schemas"].get(cls)
            if sid is None:
                sid = s["schemas"][cls] = register_schema(w, cls)
            ch = w.register_channel(topic=key, message_encoding="protobuf", schema_id=sid)
        s["channels"][key] = ch
        return ch

    def _write(self, e: _Entry) -> None:
        s = self._sess
        raw = isinstance(e.msg, (bytes, bytearray))
        data = bytes(e.msg) if raw else e.msg.SerializeToString()
        ch = self._channel(e.key, e.msg)
        pub = header_time(e.msg) or e.recv_ns
        seq = 0 if raw else int(e.msg.header.seq) & 0xFFFFFFFF if hasattr(e.msg, "header") else 0
        s["writer"].add_message(channel_id=ch, log_time=e.recv_ns, data=data, publish_time=pub, sequence=seq)
        e.written = True
        self._dirty = True
        s["messages"] += 1
        s["bytes"] += len(data)
        s["topics"][e.key] = s["topics"].get(e.key, 0) + 1
        s["end_ns"] = max(s["end_ns"], e.recv_ns)
        rid, topic = robo_bus.topic_of(e.key)
        if rid:
            s["robots"].add(rid)
        if topic in CONTEXT_TOPICS:
            self._ctx_written_ns[e.key] = e.recv_ns
        if self._recording and s["segments"]:
            s["segments"][-1]["end_ns"] = max(s["segments"][-1]["end_ns"], e.recv_ns)
        if topic == "session/note" and not raw and e.msg.author != LOGGER_AUTHOR:
            s["notes"].append({"time_utc": utc_iso(pub), "author": e.msg.author, "text": e.msg.text})

    def _manifest(self, final: bool) -> dict[str, Any]:
        s = self._sess
        robots = {}
        for rid in sorted(s["robots"]):
            info = self._info.get(rid)
            robots[rid] = ({
                "kind": info.kind, "firmware_version": info.firmware_version,
                "adapter_version": info.adapter_version, "description_commit": info.description_commit,
                "simulated": info.simulated, "cameras": dict(info.cameras), "limits": dict(info.limits),
            } if info is not None else {})
        seg = [{"start_utc": utc_iso(x["start_ns"]), "end_utc": utc_iso(x["end_ns"]),
                "start_ns": x["start_ns"], "end_ns": x["end_ns"]} for x in s["segments"]]
        return {
            "manifest_version": MANIFEST_VERSION,
            "session_id": s["id"],
            "start_utc": utc_iso(s["start_ns"]), "start_ns": s["start_ns"],
            "end_utc": utc_iso(s["end_ns"] or s["start_ns"]), "end_ns": s["end_ns"] or s["start_ns"],
            "finalized": final,
            "label": self.label,
            "logger": {"host": self.host, "pid": os.getpid(), "service": self.service},
            "notes": s["notes"],
            "namespace": self.ns,
            "robots": robots,
            "schema": schema_provenance(),
            "clock": {"logger_host_synced_at_start": s["clock_start"],
                      "logger_host_synced_now": robo_bus.clock_synced(),
                      "logger_host": {"host": clock.hostname(), "at_start": s["logger_clock"],
                                      "now": clock.current().as_dict()},
                      "hosts": dict(sorted(s["hosts"].items())),
                      "robots_synced": {r: self._synced.get(r) for r in sorted(s["robots"])}},
            "segments": seg,
            "messages": s["messages"], "bytes": s["bytes"],
            "dropped_messages": self.dropped - s["dropped_at_start"],
            "topics": dict(sorted(s["topics"].items())),
            "video": sorted(s["video"].values(), key=lambda v: (v["start_ns"], v["path"])),
            "error": self.error,
        }

    def _write_manifest(self, final: bool = False) -> None:
        if self._sess is None:
            return
        path = self._sess["dir"] / "manifest.json"
        tmp = path.with_suffix(".json.tmp")
        try:
            tmp.write_text(json.dumps(self._manifest(final), indent=2))
            os.replace(tmp, path)
        except OSError as exc:
            self._warn(f"manifest write failed: {exc}")

    def _close_session(self) -> None:
        s = self._sess
        if s is None:
            return
        self._recording = False
        self._finish_video(s)
        try:
            s["writer"].finish()
            s["file"].close()
        finally:
            self._write_manifest(final=self.error is None)
            self._sess = None
            self._dirty = False

    @staticmethod
    def _finish_video(s: dict[str, Any]) -> None:
        """The session is over, so no camera is still recording: whatever report was lost (the camera side may
        have been stopped after the logger), take the frame count and end time from the frames file."""
        for v in s["video"].values():
            v["active"] = False
            try:
                with open(s["dir"] / v["frames_path"], "rb") as f:
                    size = f.seek(0, 2)
                    f.seek(max(0, size - 4096))
                    rows = f.read().decode("ascii", "replace").split("\n")[:-1]  # complete rows only
                last = rows[-1].split(",") if rows else []
                if len(last) == 5 and last[0].isdigit() and last[1].isdigit():
                    v["frames"] = int(last[0]) + 1
                    v["end_ns"] = max(v["end_ns"], int(last[1]))
                    s["end_ns"] = max(s["end_ns"], v["end_ns"])
            except (OSError, ValueError):
                pass

    def _fail(self, exc: Exception) -> None:
        text = f"recording failed: {exc!r}"
        self._warn(text)
        self.error = text
        self._retry_at_ns = time.time_ns() + int(RETRY_AFTER_FAILURE_S * 1e9)
        self._recording = False
        s = self._sess
        if s is not None:
            self._write_manifest()
            try:
                s["file"].close()
            except Exception:
                pass
            self._sess = None
            self._dirty = False
        try:
            self.bus.publish(robo_bus.session_key("note"), pb.Note(author=LOGGER_AUTHOR, text=text))
        except Exception:
            pass
