"""Read sessions back: decoded messages in time order, and a listing of a sessions directory."""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterator

from mcap.reader import make_reader
from mcap.stream_reader import StreamReader
from mcap.records import Channel, Message, Schema

import robo_v1_pb2 as pb


@dataclass
class Record:
    key: str
    log_time: int
    publish_time: int
    message: Any  # a robo.v1 message, or bytes for a key whose schema is unknown
    schema: str = ""
    sequence: int = 0


@dataclass
class SessionInfo:
    path: Path
    session_id: str
    start_ns: int = 0
    end_ns: int = 0
    robots: list[str] = field(default_factory=list)
    messages: int = 0
    label: str = ""
    finalized: bool = False

    @property
    def duration_s(self) -> float:
        return max(0.0, (self.end_ns - self.start_ns) / 1e9)


def _mcap_path(path: str | Path) -> Path:
    p = Path(path)
    return p / "bus.mcap" if p.is_dir() else p


def _decode(schema_name: str, data: bytes) -> Any:
    cls = getattr(pb, schema_name.rsplit(".", 1)[-1], None) if schema_name.startswith("robo.v1.") else None
    if cls is None:
        return data
    msg = cls()
    msg.ParseFromString(data)
    return msg


def _iter_stream(path: Path) -> Iterator[Record]:
    """Sequential read that tolerates a file cut off mid-write (no footer or index)."""
    schemas: dict[int, Schema] = {}
    channels: dict[int, Channel] = {}
    try:
        with open(path, "rb") as f:
            for rec in StreamReader(f, skip_magic=False, emit_chunks=False).records:
                if isinstance(rec, Schema):
                    schemas[rec.id] = rec
                elif isinstance(rec, Channel):
                    channels[rec.id] = rec
                elif isinstance(rec, Message):
                    ch = channels[rec.channel_id]
                    sch = schemas.get(ch.schema_id)
                    name = sch.name if sch else ""
                    yield Record(ch.topic, rec.log_time, rec.publish_time,
                                 _decode(name, rec.data) if sch else rec.data, name, rec.sequence)
    except Exception:
        return


def iter_messages(path: str | Path, topics: set[str] | None = None) -> Iterator[Record]:
    """Messages of a session directory or .mcap file, ordered by log_time (then file order).

    A finalised file is read through its index; an unfinalised one (crash) as far as it was flushed.
    """
    mcap_path = _mcap_path(path)
    try:
        with open(mcap_path, "rb") as f:
            reader = make_reader(f)
            summary = reader.get_summary()
            if summary is None:
                raise ValueError("no summary")
            for schema, channel, msg in reader.iter_messages(topics=list(topics) if topics else None,
                                                             log_time_order=True):
                name = schema.name if schema else ""
                yield Record(channel.topic, msg.log_time, msg.publish_time,
                             _decode(name, msg.data) if schema else msg.data, name, msg.sequence)
            return
    except Exception:
        pass
    recs = [r for r in _iter_stream(mcap_path) if topics is None or r.key in topics]
    recs.sort(key=lambda r: r.log_time)
    yield from recs


def read_manifest(path: str | Path) -> dict[str, Any]:
    p = Path(path)
    return json.loads((p / "manifest.json" if p.is_dir() else p).read_text())


def list_sessions(directory: str | Path, robot: str | None = None) -> list[SessionInfo]:
    """Sessions under a directory, newest first; `robot` keeps only those that recorded it."""
    out: list[SessionInfo] = []
    d = Path(directory).expanduser()
    if not d.is_dir():
        return out
    for sub in d.iterdir():
        if not (sub / "bus.mcap").exists():
            continue
        try:
            m = read_manifest(sub)
        except (OSError, ValueError):
            m = {}
        robots = sorted(m.get("robots", {}))
        if robot is not None and robot not in robots:
            continue
        out.append(SessionInfo(sub, m.get("session_id", sub.name), m.get("start_ns", 0), m.get("end_ns", 0),
                               robots, m.get("messages", 0), m.get("label", ""), bool(m.get("finalized"))))
    out.sort(key=lambda s: (s.start_ns, s.session_id), reverse=True)
    return out
