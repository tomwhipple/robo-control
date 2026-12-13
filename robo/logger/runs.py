"""A robot's runs from lab sessions (docs/recording.md, "The reader: a run from a lab session"; robo-control#137).

    python -m robo.logger.runs list SESSION...
    python -m robo.logger.runs extract SESSION... [--run ID|last] --out DIR [--allow-holes]

`list` prints the runs the sessions hold (`rec/run`): id, robot, kind, map, start, length, how it ended, and the holes
in its span. `extract` writes DIR as the robot's own run directory (the rover's `/var/lib/rover/recordings/<id>/`, which
`slam-fetch` copies today), so the rover's report, replay and truth-table tools read it unchanged:

- `events.bin`: the `rec/events` records whose boot time is in the run's span, in the recorder's order, unchanged;
- `frames.bin`, `frames.idx`: the `rec/frames` rows whose exposure is in the span, each JPEG taken from the session's
  video by `camera_stream` and `seq` and checked by size and CRC-32; the index in the rover's layout (32 bytes a frame:
  int64 sensor_boot_ns, int64 arrival_ns, uint64 offset, uint32 size, uint32 flags 0);
- `run.txt`: the `RunRecord` run lines (the end's, all of run.txt; the start's for a run still open);
- `meta.txt`: `format=1`, then the start's meta lines and the end's;
- `<table>.csv` for each `rec/table/<name>` with rows tagged with the run's id: the header line, then the rows;
- `lab-record.txt`: the sessions read, the run's stream and span, the holes in it and the messages recovered.

The span is `RUN_START - pre_ns` to `RUN_END + tail_ns` on the robot's boot clock (4 s each on the rover). A run with
no `RUN_END` is open and is cut at the robot's last event record. A run can span sessions (a logger restart): give
them all. A hole is anything of the run's span the sessions lack: a hole the logger marked (manifest `holes`), a gap in
a topic's `seq`, a frame missing from the video or not the one the fusion took. `extract` refuses a run with holes
(it prints them, writes nothing and exits 2) unless `--allow-holes`, which writes what there is and lists the holes in
`lab-record.txt`.
"""
from __future__ import annotations

import argparse
import datetime as dt
import os
import re
import struct
import sys
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable

import robo_v1_pb2 as pb
from robo.bus import topic_of
from robo.logger import reader

REC_HEAD = struct.Struct("<qHHI")      # an events.bin record: int64 boot_ns, u16 kind, u16 0, u32 payload length
IDX = struct.Struct("<qqQII")          # a frames.idx row: sensor_boot_ns, arrival_ns, offset, size, flags
RUN_ID = re.compile(r"^\d{8}-\d{6}(-\d+)?$")
EXIT_HOLES = 2


# -- reading the sessions ----------------------------------------------------------------------------------------
@dataclass
class Hole:
    topic: str            # "rec/events", "rec/frames", "rec/table/odom", "camera/mast", ...
    from_seq: int
    to_seq: int
    reason: str
    from_ns: int = 0      # UTC, 0 when unknown
    to_ns: int = 0

    def text(self) -> str:
        span = ""
        if self.from_ns or self.to_ns:
            span = f" ({_utc(self.from_ns)} to {_utc(self.to_ns)})"
        return f"{self.topic} seq {self.from_seq}-{self.to_seq}{span}: {self.reason}"


@dataclass
class Stream:
    """What the sessions hold of one publisher (robot, Header.stream): its rec/ messages by topic and seq."""
    robot: str
    stream: int
    topics: dict[str, dict[int, Any]] = field(default_factory=dict)       # topic -> seq -> message

    def sorted(self, topic: str) -> list[tuple[int, Any]]:
        return sorted(self.topics.get(topic, {}).items())


@dataclass
class Run:
    robot: str
    run_id: str
    stream: int
    start: pb.RunRecord
    end: pb.RunRecord | None = None
    last_boot_ns: int = 0          # an open run: the robot's last event record

    @property
    def kind(self) -> str:
        return self.start.kind

    @property
    def open(self) -> bool:
        return self.end is None

    @property
    def end_boot_ns(self) -> int:
        return int(self.end.end_boot_ns) if self.end is not None else max(self.last_boot_ns, int(self.start.start_boot_ns))

    def boot_span(self) -> tuple[int, int]:
        """The run's record on the robot's boot clock, inclusive: its pre-roll before the start, its tail after the
        end (none for an open run, which is cut at the last record)."""
        lo = int(self.start.start_boot_ns) - int(self.start.pre_ns)
        hi = self.end_boot_ns + (int(self.end.tail_ns) if self.end is not None else 0)
        return lo, hi

    def utc(self, boot_ns: int) -> int:
        return int(self.start.start_utc_ns) + (boot_ns - int(self.start.start_boot_ns))

    def utc_span(self) -> tuple[int, int]:
        lo, hi = self.boot_span()
        return self.utc(lo), self.utc(hi)


@dataclass
class Record:
    """Everything the sessions hold of the robots' records."""
    sessions: list[Path]
    streams: dict[tuple[str, int], Stream] = field(default_factory=dict)
    runs: list[Run] = field(default_factory=list)
    holes: list[dict] = field(default_factory=list)               # the manifests' holes, as written
    videos: list[tuple[Path, dict]] = field(default_factory=list)  # (session, manifest video entry)
    recovered: dict[str, int] = field(default_factory=dict)


def resolve_session(name: str) -> Path:
    """A session directory: a path, or a session id under $ROBO_SESSIONS_DIR, ~/lab-sessions/robo or ~/robo-sessions."""
    p = Path(name).expanduser()
    if (p / "bus.mcap").exists():
        return p
    roots = [os.environ.get("ROBO_SESSIONS_DIR", ""), str(Path.home() / "lab-sessions" / "robo"),
             str(Path.home() / "robo-sessions")]
    for root in roots:
        if root and (Path(root) / name / "bus.mcap").exists():
            return Path(root) / name
    raise FileNotFoundError(f"no session {name!r} (a directory with bus.mcap, or an id under {', '.join(r for r in roots if r)})")


def load(sessions: Iterable[str | Path]) -> Record:
    rec = Record([resolve_session(str(s)) for s in sessions])
    runs: dict[tuple[str, str], Run] = {}
    for sess in rec.sessions:
        try:
            m = reader.read_manifest(sess)
        except (OSError, ValueError):
            m = {}
        rec.holes += [h for h in m.get("holes", []) if isinstance(h, dict)]
        for robot, n in (m.get("record", {}).get("recovered", {}) or {}).items():
            rec.recovered[robot] = rec.recovered.get(robot, 0) + int(n)
        rec.videos += [(sess, v) for v in m.get("video", []) if isinstance(v, dict)]
        for r in reader.iter_messages(sess):
            robot, topic = topic_of(r.key)
            if not robot or not topic.startswith("rec/") or isinstance(r.message, (bytes, bytearray)):
                continue
            if topic in ("rec/status", "rec/replay"):
                continue
            h = r.message.header
            st = rec.streams.setdefault((robot, h.stream), Stream(robot, h.stream))
            st.topics.setdefault(topic, {}).setdefault(h.seq, r.message)     # the same (stream, seq) twice: one
    for (robot, stream), st in sorted(rec.streams.items()):
        last_boot = max((int(m.last_boot_ns) for _, m in st.sorted("rec/events")), default=0)
        for _, m in st.sorted("rec/run"):
            if not m.run_id:
                continue
            run = runs.get((robot, m.run_id))
            if run is None:
                run = runs[(robot, m.run_id)] = Run(robot, m.run_id, stream, m)
            if m.phase == pb.RUN_START:
                run.start = m
            elif m.phase == pb.RUN_END:
                run.end = m
                if run.start.phase != pb.RUN_START:      # its start is not in these sessions: the end carries the same
                    run.start = m
            run.last_boot_ns = last_boot
    rec.runs = sorted(runs.values(), key=lambda r: (int(r.start.start_utc_ns), r.robot, r.run_id))
    return rec


def find_run(rec: Record, run_id: str, robot: str | None = None) -> Run:
    runs = [r for r in rec.runs if robot is None or r.robot == robot]
    if not runs:
        raise LookupError("no run in " + ", ".join(str(s) for s in rec.sessions))
    if run_id == "last":
        return runs[-1]
    for r in runs:
        if r.run_id == run_id:
            return r
    raise LookupError(f"no run {run_id} in these sessions (they hold {', '.join(r.run_id for r in runs)})")


# -- one run's record ----------------------------------------------------------------------------------------------
@dataclass
class Extract:
    run: Run
    events: bytes = b""
    frames: list[tuple[int, int, int, bytes]] = field(default_factory=list)   # (sensor_boot_ns, arrival_ns, flags, jpeg)
    tables: dict[str, tuple[str, list[str]]] = field(default_factory=dict)    # name -> (header, rows)
    holes: list[Hole] = field(default_factory=list)
    counts: dict[str, int] = field(default_factory=dict)


def _seq_gaps(topic: str, msgs: list[tuple[int, Any]], lo_ns: int, hi_ns: int, *, open_end: bool) -> list[Hole]:
    """Gaps in a topic's seq that may hold part of the span [lo_ns, hi_ns] (UTC, by the messages' own times): between
    two messages held, before the first held when it is later than the span's start, after the last when earlier
    than its end."""
    out: list[Hole] = []
    if not msgs:
        return [Hole(topic, 0, 0, "nothing of it in the sessions", lo_ns, hi_ns)]
    t = [(s, int(m.header.source_time_ns)) for s, m in msgs]
    for (s0, t0), (s1, t1) in zip(t, t[1:]):
        if s1 > s0 + 1 and t1 >= lo_ns and t0 <= hi_ns:
            out.append(Hole(topic, s0 + 1, s1 - 1, "not in the sessions", t0, t1))
    if t[0][0] > 1 and t[0][1] > lo_ns:
        out.append(Hole(topic, 1, t[0][0] - 1, "before the first message held", 0, t[0][1]))
    if not open_end and t[-1][1] < hi_ns:
        out.append(Hole(topic, t[-1][0] + 1, 0, "after the last message held", t[-1][1], 0))
    return out


def _video_frames(rec: Record, robot: str, camera: str, camera_stream: int) -> dict[int, tuple[reader.Video, reader.Frame]]:
    out: dict[int, tuple[reader.Video, reader.Frame]] = {}
    for sess, e in rec.videos:
        if e.get("robot") != robot or e.get("camera") != camera or int(e.get("camera_stream") or 0) != camera_stream:
            continue
        for v in reader.list_videos(sess, robot, camera):
            if v.path.name != Path(e.get("path", "")).name:
                continue
            for f in v.frames():
                if f.seq:
                    out.setdefault(f.seq, (v, f))
    return out


def _marked(rec: Record, run: Run, lo_ns: int, hi_ns: int, cameras: dict[str, tuple[int, int, int]]) -> list[Hole]:
    """The holes the logger and the video recorder marked that touch the run: its stream's rec/ topics in its span,
    and its cameras' frames between the first and the last frame the run took (cameras: name -> (camera_stream,
    first seq, last seq))."""
    out: list[Hole] = []

    def in_frames(camera: str, stream: int, a: int, b: int) -> bool:
        c = cameras.get(camera)
        return c is not None and c[0] == stream and a <= c[2] and (b or a) >= c[1]

    for h in rec.holes:
        robot, topic = topic_of(str(h.get("key", "")))
        if robot != run.robot:
            continue
        stream = int(h.get("stream") or 0)
        a, b = int(h.get("from_seq") or 0), int(h.get("to_seq") or 0)
        f, t = int(h.get("from_ns") or 0), int(h.get("to_ns") or 0)
        if topic.startswith("rec/"):
            if stream != run.stream or ((f or t) and ((t and t < lo_ns) or (f and f > hi_ns))):
                continue
        elif topic.startswith("camera/"):
            if not in_frames(topic.split("/")[1], stream, a, b):
                continue
        else:
            continue
        out.append(Hole(topic, a, b, f"marked by the logger: {h.get('reason', '')}", f, t))
    for _, e in rec.videos:
        if e.get("robot") != run.robot:
            continue
        for x in e.get("holes") or []:
            a, b = int(x.get("from_seq") or 0), int(x.get("to_seq") or 0)
            if in_frames(str(e.get("camera", "")), int(e.get("camera_stream") or 0), a, b):
                out.append(Hole(f"camera/{e.get('camera')}", a, b, "marked by the video recorder"))
    return out


def extract(rec: Record, run: Run) -> Extract:
    out = Extract(run)
    st = rec.streams[(run.robot, run.stream)]
    lo, hi = run.boot_span()
    ulo, uhi = run.utc_span()
    # events.bin: the records in the span, in the recorder's order
    parts: list[bytes] = []
    n = 0
    taken: list[tuple[int, Any]] = []
    for seq, m in st.sorted("rec/events"):
        if m.count and (m.last_boot_ns < lo or m.first_boot_ns > hi):
            continue
        taken.append((seq, m))
        data, i = m.records, 0
        while i + REC_HEAD.size <= len(data):
            t, _, _, ln = REC_HEAD.unpack_from(data, i)
            j = i + REC_HEAD.size + ln
            if lo <= t <= hi:
                parts.append(data[i:j])
                n += 1
            i = j
    out.events = b"".join(parts)
    out.counts["events"] = n
    out.holes += _seq_gaps("rec/events", st.sorted("rec/events"), ulo, uhi, open_end=run.open)
    # frames: the index rows in the span, each JPEG from the session's video
    cameras: dict[str, tuple[int, int, int]] = {}
    videos: dict[tuple[str, int], dict[int, tuple[reader.Video, reader.Frame]]] = {}
    missing: dict[str, list[int]] = {}
    for _, m in st.sorted("rec/frames"):
        for k in range(len(m.seq)):
            sensor = m.sensor_boot_ns[k]
            if not lo <= sensor <= hi:
                continue
            c = cameras.get(m.camera)
            if c is None or c[0] != m.camera_stream:
                c = (m.camera_stream, m.seq[k], m.seq[k])
            cameras[m.camera] = (c[0], min(c[1], m.seq[k]), max(c[2], m.seq[k]))
            vid = videos.get((m.camera, m.camera_stream))
            if vid is None:
                vid = videos[(m.camera, m.camera_stream)] = _video_frames(rec, run.robot, m.camera, m.camera_stream)
            seq = m.seq[k]
            got = vid.get(seq)
            jpeg = got[0].jpeg(got[1]) if got else b""
            topic = f"camera/{m.camera}"
            if not got:
                missing.setdefault(topic + "|not in the session's video", []).append(seq)
                continue
            if len(jpeg) != m.size[k] or zlib.crc32(jpeg) != m.crc32[k]:
                missing.setdefault(topic + "|not the frame the fusion took (size or CRC)", []).append(seq)
                continue
            out.frames.append((sensor, m.arrival_boot_ns[k], 0, jpeg))
    out.counts["frames"] = len(out.frames)
    out.holes += _seq_gaps("rec/frames", st.sorted("rec/frames"), ulo, uhi, open_end=run.open)
    for what, seqs in missing.items():
        topic, reason = what.split("|", 1)
        for a, b in _ranges(seqs):
            out.holes.append(Hole(topic, a, b, reason))
    # tables: the rows tagged with the run's id
    for topic in sorted(t for t in st.topics if t.startswith("rec/table/")):
        msgs = st.sorted(topic)
        mine = [(s, m) for s, m in msgs if m.run_id == run.run_id]
        if not mine:
            continue
        name = mine[0][1].table or topic.split("/", 2)[2]
        header = mine[0][1].columns
        rows = [r for _, m in mine for r in m.rows]
        out.tables[name] = (header, rows)
        out.counts[name] = len(rows)
        tlo = int(mine[0][1].header.source_time_ns)
        thi = int(mine[-1][1].header.source_time_ns)
        out.holes += _seq_gaps(topic, msgs, tlo, thi, open_end=True)
        for s, m in mine[1:]:
            if m.columns != header:
                out.holes.append(Hole(topic, s, s, f"its header changed in the run: {m.columns!r}"))
    out.holes += _seq_gaps("rec/run", st.sorted("rec/run"), int(run.start.header.source_time_ns),
                           int(run.end.header.source_time_ns) if run.end is not None else uhi, open_end=True)
    if run.start.phase != pb.RUN_START:
        out.holes.append(Hole("rec/run", 0, 0, "the run's RUN_START is not in these sessions"))
    out.holes += _marked(rec, run, ulo, uhi, cameras)
    out.holes = _dedupe(out.holes)
    return out


def _ranges(seqs: list[int]) -> list[tuple[int, int]]:
    out: list[tuple[int, int]] = []
    for s in sorted(set(seqs)):
        if out and s == out[-1][1] + 1:
            out[-1] = (out[-1][0], s)
        else:
            out.append((s, s))
    return out


def _dedupe(holes: list[Hole]) -> list[Hole]:
    seen, out = set(), []
    for h in holes:
        k = (h.topic, h.from_seq, h.to_seq, h.reason)
        if k not in seen:
            seen.add(k)
            out.append(h)
    return out


# -- writing the run directory -------------------------------------------------------------------------------------
def _lines(kvs) -> str:
    return "".join(f"{kv.key}={kv.value}\n" for kv in kvs)


def write_dir(rec: Record, ex: Extract, out: Path) -> None:
    run = ex.run
    out.mkdir(parents=True, exist_ok=True)
    (out / "events.bin").write_bytes(ex.events)
    with open(out / "frames.bin", "wb") as fb, open(out / "frames.idx", "wb") as fi:
        off = 0
        for sensor, arrival, flags, jpeg in ex.frames:
            fb.write(jpeg)
            fi.write(IDX.pack(sensor, arrival, off, len(jpeg), flags))
            off += len(jpeg)
    meta = "" if run.start.meta and run.start.meta[0].key == "format" else "format=1\n"
    meta += _lines(run.start.meta) + (_lines(run.end.meta) if run.end is not None else "")
    (out / "meta.txt").write_text(meta)
    (out / "run.txt").write_text(_lines(run.end.run if run.end is not None else run.start.run))
    for name, (header, rows) in ex.tables.items():
        if "/" in name or name.startswith("."):
            raise ValueError(f"a table named {name!r}")
        (out / f"{name}.csv").write_text("".join(line + "\n" for line in [header, *rows]))
    lo, hi = run.boot_span()
    ulo, uhi = run.utc_span()
    lines = [f"run_id={run.run_id}", f"robot={run.robot}", f"kind={run.kind}", f"map_id={run.start.map_id}",
             f"stream={run.stream}", f"open={'yes' if run.open else 'no'}",
             f"span_boot_ns={lo},{hi}", f"span_utc={_utc(ulo)},{_utc(uhi)}"]
    lines += [f"session={s}" for s in rec.sessions]
    lines += [f"count_{k}={v}" for k, v in ex.counts.items()]
    lines += [f"recovered_{k}={v}" for k, v in sorted(rec.recovered.items())]
    lines += [f"holes={len(ex.holes)}"] + [f"hole={h.text()}" for h in ex.holes]
    (out / "lab-record.txt").write_text("\n".join(lines) + "\n")


def _utc(ns: int) -> str:
    if not ns:
        return "?"
    t = dt.datetime.fromtimestamp(ns / 1e9, dt.timezone.utc)
    return t.strftime("%Y-%m-%dT%H:%M:%S.") + f"{t.microsecond // 1000:03d}Z"


# -- the command line ----------------------------------------------------------------------------------------------
def cmd_list(args) -> int:
    rec = load(args.sessions)
    runs = [r for r in rec.runs if args.robot is None or r.robot == args.robot]
    if not runs:
        print("no runs")
        return 0
    for r in runs:
        ex = extract(rec, r)
        lo, hi = r.utc_span()
        end = "open" if r.open else (pb.ExploreEnd.Name(r.end.end_reason)
                                     if r.end.end_reason in pb.ExploreEnd.values() else str(r.end.end_reason))
        length = (r.end_boot_ns - int(r.start.start_boot_ns)) / 1e9
        print(f"{r.run_id}  {r.robot}  {r.kind}  map {r.start.map_id or '-'}  start {_utc(int(r.start.start_utc_ns))}"
              f"  {length:.1f} s  {end}{(' ' + repr(r.end.end_text)) if r.end is not None and r.end.end_text else ''}"
              f"  span {_utc(lo)} to {_utc(hi)}  holes {len(ex.holes)}")
        for h in ex.holes:
            print(f"    hole: {h.text()}")
    return 0


def cmd_extract(args) -> int:
    sessions, run_id = list(args.sessions), args.run
    if run_id is None and len(sessions) > 1 and (sessions[-1] == "last" or RUN_ID.match(sessions[-1])):
        run_id = sessions.pop()                 # `extract SESSION ID --out DIR`
    rec = load(sessions)
    try:
        run = find_run(rec, run_id or "last", args.robot)
    except LookupError as exc:
        print(f"runs: {exc}", file=sys.stderr)
        return 1
    ex = extract(rec, run)
    out = Path(args.out).expanduser()
    if out.exists() and any(out.iterdir()):
        print(f"runs: {out} exists and is not empty", file=sys.stderr)
        return 1
    if ex.holes:
        print(f"runs: run {run.run_id} has {len(ex.holes)} hole(s) in its span:", file=sys.stderr)
        for h in ex.holes:
            print(f"  {h.text()}", file=sys.stderr)
        if not args.allow_holes:
            print("runs: nothing written (--allow-holes writes what there is, with the holes in lab-record.txt)",
                  file=sys.stderr)
            return EXIT_HOLES
    write_dir(rec, ex, out)
    print(f"{out}: run {run.run_id} ({run.robot}, {run.kind}{', open' if run.open else ''}): "
          + ", ".join(f"{k} {v}" for k, v in ex.counts.items())
          + (f"; {len(ex.holes)} hole(s), see lab-record.txt" if ex.holes else "; no holes"))
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.logger.runs",
                                 description="A robot's runs from lab sessions, written as its run directory.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("list", help="the runs in the sessions, with their holes")
    p.add_argument("sessions", nargs="+", help="session directories or ids")
    p.add_argument("--robot", default=None)
    p.set_defaults(fn=cmd_list)
    p = sub.add_parser("extract", help="write one run as the robot's run directory")
    p.add_argument("sessions", nargs="+", help="session directories or ids (then, optionally, the run id or 'last')")
    p.add_argument("--run", default=None, help="the run id (20261212-212816) or 'last' (the default)")
    p.add_argument("--robot", default=None)
    p.add_argument("--out", required=True, help="the run directory to write (new or empty)")
    p.add_argument("--allow-holes", action="store_true", help="write a run with holes; they are listed in lab-record.txt")
    p.set_defaults(fn=cmd_extract)
    args = ap.parse_args(argv)
    try:
        return args.fn(args)
    except (FileNotFoundError, ValueError) as exc:
        print(f"runs: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
