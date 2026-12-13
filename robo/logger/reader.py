"""Read sessions back: decoded messages in time order, and a listing of a sessions directory."""
from __future__ import annotations

import bisect
import csv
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


@dataclass
class Frame:
    index: int
    capture_ns: int   # the camera's capture time, on the telemetry clock
    rx_ns: int        # when the recorder received it
    offset: int       # byte offset of the JPEG in the video file
    length: int
    seq: int = 0              # the camera's X-Frame-Seq (0: the camera numbers no frames)
    sensor_boot_ns: int = 0   # its X-Sensor-Boot-Ns (0: not sent)


@dataclass
class Video:
    """One recorded camera file of a session (manifest `video` entry)."""
    robot: str
    camera: str
    path: Path           # the MJPEG file (JPEGs back to back)
    frames_path: Path    # CSV of per-frame capture times
    start_ns: int = 0
    end_ns: int = 0
    frames_count: int = 0
    format: str = "mjpeg-concat"
    timestamp_source: str = "camera"   # "receipt": the camera sent no capture time
    active: bool = False
    _frames: list[Frame] | None = field(default=None, repr=False, compare=False)

    def frames(self) -> list[Frame]:
        """Every frame in the file, in capture order, read from the frames file. A row cut off by a crash, or
        one that points past the end of the video file, ends the list."""
        if self._frames is None:
            out: list[Frame] = []
            try:
                size = self.path.stat().st_size
                text = self.frames_path.read_text()
                lines = text.split("\n")
                lines = lines[:-1]  # the text after the last newline is an unfinished row
                for row in csv.DictReader(lines):
                    try:
                        fr = Frame(int(row["index"]), int(row["capture_ns"]), int(row["rx_ns"]),
                                   int(row["offset"]), int(row["length"]), int(row.get("seq") or 0),
                                   int(row.get("sensor_boot_ns") or 0))
                    except (KeyError, ValueError, TypeError):
                        break
                    if fr.offset < 0 or fr.length <= 0 or fr.offset + fr.length > size:
                        break
                    out.append(fr)
            except OSError:
                pass
            self._frames = out
        return self._frames

    def nearest(self, t_ns: int) -> Frame | None:
        fr = self.frames()
        if not fr:
            return None
        i = bisect.bisect_left([f.capture_ns for f in fr], t_ns)
        cands = fr[max(0, i - 1):i + 1]
        return min(cands, key=lambda f: abs(f.capture_ns - t_ns))

    def jpeg(self, frame: Frame) -> bytes:
        with open(self.path, "rb") as f:
            f.seek(frame.offset)
            return f.read(frame.length)


def list_videos(session: str | Path, robot: str | None = None, camera: str | None = None) -> list[Video]:
    """The camera files a session's manifest lists, oldest first; paths are made absolute."""
    d = Path(session)
    d = d if d.is_dir() else d.parent
    try:
        entries = read_manifest(d).get("video", [])
    except (OSError, ValueError):
        return []
    out: list[Video] = []
    root = d.resolve()
    for i, e in enumerate(entries):
        if (robot is not None and e.get("robot") != robot) or (camera is not None and e.get("camera") != camera):
            continue
        paths = []
        for k in ("path", "frames_path"):
            rel = e.get(k)
            if not isinstance(rel, str) or not rel:
                raise ValueError(f"{d / 'manifest.json'}: video entry {i} has no {k!r}")
            p = (d / rel).resolve()
            if Path(rel).is_absolute() or not p.is_relative_to(root):
                raise ValueError(f"{d / 'manifest.json'}: video entry {i}: {k} {rel!r} is outside the session directory")
            paths.append(d / rel)
        out.append(Video(e.get("robot", ""), e.get("camera", ""), paths[0], paths[1],
                         e.get("start_ns", 0), e.get("end_ns", 0), e.get("frames", 0),
                         e.get("format", "mjpeg-concat"), e.get("timestamp_source", "camera"),
                         bool(e.get("active"))))
    out.sort(key=lambda v: (v.start_ns, str(v.path)))
    return out


def nearest_frame(session: str | Path, t_ns: int, robot: str | None = None,
                  camera: str | None = None) -> tuple[Video, Frame] | None:
    """The frame (over all of a camera's files in the session) captured nearest to `t_ns`."""
    best: tuple[int, Video, Frame] | None = None
    for v in list_videos(session, robot, camera):
        f = v.nearest(t_ns)
        if f is not None and (best is None or abs(f.capture_ns - t_ns) < best[0]):
            best = (abs(f.capture_ns - t_ns), v, f)
    return (best[1], best[2]) if best else None
