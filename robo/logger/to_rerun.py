"""Bus messages as a Rerun recording: for a recorded session and for the live bus (docs/recording.md).

Entity layout, per robot `<id>`:
  /robots/<id>/act/<actuator>/{commanded,applied,measured}   one plot per actuator
  /robots/<id>/active/<actuator>                             state timeline: active / idle
  /robots/<id>/sensors/<sensor>, /robots/<id>/health/*       sensors, pack voltage, loop time, link age
  /robots/<id>/intent/<channel>                              commanded intent channels
  /robots/<id>/status/{mode,flags,control}                   state timelines
  /robots/<id>/summary                                       markdown snapshot of the State (latest-at the cursor)
  /robots/<id>/camera/<name>                                 the recorded camera frame at the cursor (SourceTime = capture time)
  /robots/<id>/log, /session/log                             events, stops, control changes, notes
  /bus/...                                                   every message as one text line, by message type
Two timelines: `source_time` (Header.source_time_ns, falls back to receipt) and `log_time` (receipt).
"""
from __future__ import annotations

import argparse
import os
import queue
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable

import numpy as np
import rerun as rr
import rerun.blueprint as rrb
from google.protobuf import text_format

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo.logger import reader

APP_ID = "robo-control history"
SRC, LOG = "source_time", "log_time"
COMMANDED, APPLIED, MEASURED = (31, 119, 180), (255, 127, 14), (44, 160, 44)
SEVERITY = {pb.SEVERITY_ERROR: "ERROR", pb.SEVERITY_WARNING: "WARN"}
FLUSH_ROWS = 50_000
DEFAULT_WINDOW_S = 30.0
VIDEO_MAX_FPS = 5.0   # frames sent to the viewer per camera, at most


def ep(*parts: str) -> str:
    return rr.new_entity_path(list(parts))


@dataclass
class RobotShape:
    actuators: dict[str, bool] = field(default_factory=dict)  # name -> has a measured value
    sensors: set[str] = field(default_factory=set)
    channels: set[str] = field(default_factory=set)
    cameras: set[str] = field(default_factory=set)


Shape = dict[str, RobotShape]


def _shape_of(rid: str, shape: Shape) -> RobotShape:
    return shape.setdefault(rid, RobotShape())


def update_shape(shape: Shape, key: str, msg: Any) -> bool:
    """Add what a message reveals; True if the shape grew."""
    rid, topic = robo_bus.topic_of(key)
    if rid is None or isinstance(msg, (bytes, bytearray)):
        return False
    new = rid not in shape
    s = _shape_of(rid, shape)
    if topic == "state":
        for a in msg.actuators:
            if a.name not in s.actuators or (a.has_measured and not s.actuators[a.name]):
                new = True
                s.actuators[a.name] = s.actuators.get(a.name, False) or a.has_measured
        for x in msg.sensors:
            if x.name not in s.sensors:
                s.sensors.add(x.name)
                new = True
    elif topic == "cmd/intent":
        for c in msg.channels:
            if c not in s.channels:
                s.channels.add(c)
                new = True
    return new


class Emitter:
    """Buffers rows per entity and sends them as columns."""

    def __init__(self) -> None:
        self._rows: dict[tuple[str, str], tuple[list[int], list[int], list[Any], list[Any]]] = {}
        self._styled: set[str] = set()
        self.pending = 0

    def _add(self, kind: str, path: str, src: int, log: int, value: Any, extra: Any = None) -> None:
        s, l, v, x = self._rows.setdefault((kind, path), ([], [], [], []))
        s.append(src); l.append(log); v.append(value); x.append(extra)
        self.pending += 1

    def scalar(self, path: str, src: int, log: int, value: float, color: tuple[int, int, int], name: str) -> None:
        if path not in self._styled:
            self._styled.add(path)
            rr.log(path, rr.SeriesLines(colors=[color], names=[name]), static=True)
        self._add("scalar", path, src, log, float(value))

    def text(self, path: str, src: int, log: int, text: str, level: str = "INFO") -> None:
        self._add("text", path, src, log, text, level)

    def state(self, path: str, src: int, log: int, state: str | None) -> None:
        self._add("state", path, src, log, state)

    def doc(self, path: str, src: int, log: int, markdown: str) -> None:
        self._add("doc", path, src, log, markdown)

    def flush(self) -> None:
        for (kind, path), (s, l, v, x) in self._rows.items():
            idx = [rr.TimeColumn(SRC, timestamp=np.array(s, dtype="datetime64[ns]")),
                   rr.TimeColumn(LOG, timestamp=np.array(l, dtype="datetime64[ns]"))]
            if kind == "scalar":
                cols = rr.Scalars.columns(scalars=np.array(v, dtype=np.float64))
            elif kind == "text":
                cols = rr.TextLog.columns(text=v, level=x)
            elif kind == "state":
                cols = rr.StateChange.columns(state=v)
            else:
                cols = rr.TextDocument.columns(text=v, media_type=["text/markdown"] * len(v))
            rr.send_columns(path, idx, cols)
        self._rows.clear()
        self.pending = 0


class Converter:
    def __init__(self, emitter: Emitter, raw_messages: bool = True) -> None:
        self.e = emitter
        self.raw = raw_messages
        self._control: dict[str, tuple[str, bool]] = {}
        self._active: dict[tuple[str, str], bool] = {}
        self._mode: dict[str, str] = {}
        self._flags: dict[str, str] = {}

    @staticmethod
    def _summary(msg: Any) -> str:
        m = type(msg)()
        m.CopyFrom(msg)
        if hasattr(m, "header"):
            m.ClearField("header")
        return text_format.MessageToString(m, as_one_line=True)

    def feed(self, key: str, msg: Any, log_ns: int) -> None:
        e = self.e
        rid, topic = robo_bus.topic_of(key)
        if isinstance(msg, (bytes, bytearray)):
            if self.raw:
                e.text(ep("bus", "other", *key.split("/")[1:]), log_ns, log_ns, f"{len(msg)} bytes: {bytes(msg[:48]).hex()}")
            return
        src = (int(msg.header.source_time_ns) if hasattr(msg, "header") else 0) or log_ns
        level = "INFO"
        if topic == "state":
            level = "TRACE"
            self._state(rid or "", msg, src, log_ns)
        elif topic == "cmd/intent":
            level = "TRACE"
            for ch, v in msg.channels.items():
                e.scalar(ep("robots", rid or "", "intent", ch), src, log_ns, v, COMMANDED, ch)
        elif topic == "event":
            level = SEVERITY.get(msg.severity, "INFO")
            e.text(ep("robots", rid or "", "log"), src, log_ns, f"{msg.code}: {msg.text}", level)
        elif topic == "cmd/stop":
            level = "WARN"
            e.text(ep("robots", rid or "", "log"), src, log_ns, f"STOP from {msg.sender_id}: {msg.reason}", level)
        elif topic == "cmd/home":
            e.text(ep("robots", rid or "", "log"), src, log_ns, f"HOME from {msg.controller_id}")
        elif topic == "control/request":
            name = pb.ControlRequest.Action.Name(msg.action).removeprefix("ACTION_")
            e.text(ep("robots", rid or "", "log"), src, log_ns, f"control {name} by {msg.controller_id} ({msg.label})")
        elif topic == "control/state":
            self._control_state(rid or "", msg, src, log_ns)
        elif topic == "session/note":
            e.text(ep("session", "log"), src, log_ns, f"[{msg.author}] {msg.text}")
        if self.raw:
            parts = ["bus", rid, *topic.split("/")] if rid else ["bus", *topic.split("/")]
            e.text(ep(*[p for p in parts if p]), src, log_ns, f"{type(msg).__name__} {self._summary(msg)}", level)

    def _control_state(self, rid: str, msg: pb.ControlState, src: int, log: int) -> None:
        holder = msg.holder_label or msg.holder_id or "free"
        label = holder + (" [STOPPED]" if msg.stopped else "")
        self.e.state(ep("robots", rid, "status", "control"), src, log, label)
        cur = (holder, msg.stopped)
        if self._control.get(rid) != cur:
            self._control[rid] = cur
            self.e.text(ep("robots", rid, "log"), src, log, f"control: {label}")

    def _state(self, rid: str, m: pb.State, src: int, log: int) -> None:
        e = self.e
        base = ("robots", rid)
        for a in m.actuators:
            e.scalar(ep(*base, "act", a.name, "commanded"), src, log, a.commanded, COMMANDED, "commanded")
            e.scalar(ep(*base, "act", a.name, "applied"), src, log, a.applied, APPLIED, "applied")
            if a.has_measured:
                e.scalar(ep(*base, "act", a.name, "measured"), src, log, a.measured, MEASURED, "measured")
            if self._active.get((rid, a.name)) != a.active:
                self._active[(rid, a.name)] = a.active
                e.state(ep(*base, "active", a.name), src, log, "active" if a.active else "idle")
        for x in m.sensors:
            if x.valid:
                e.scalar(ep(*base, "sensors", x.name), src, log, x.value, COMMANDED, x.name)
        e.scalar(ep(*base, "health", "pack_v"), src, log, m.pack_v, COMMANDED, "pack_v")
        e.scalar(ep(*base, "health", "loop_time_ms"), src, log, m.loop_time_ms, COMMANDED, "loop_time_ms")
        e.scalar(ep(*base, "health", "link_age_ms"), src, log, m.firmware_link_age_ms, COMMANDED, "link_age_ms")
        if self._mode.get(rid) != m.mode:
            self._mode[rid] = m.mode
            e.state(ep(*base, "status", "mode"), src, log, m.mode or None)
        flags = ",".join(sorted(m.flags)) or "none"
        if self._flags.get(rid) != flags:
            self._flags[rid] = flags
            e.state(ep(*base, "status", "flags"), src, log, flags)
        rows = "\n".join(
            f"| {a.name} | {a.commanded:.3g} | {a.applied:.3g} | {f'{a.measured:.3g}' if a.has_measured else '-'} | "
            f"{'active' if a.active else 'idle'} |" for a in m.actuators)
        sens = ", ".join(f"{x.name}={x.value:.3g}" if x.valid else f"{x.name}=invalid" for x in m.sensors)
        e.doc(ep(*base, "summary"), src, log,
              f"**{rid}** mode **{m.mode or '-'}**, pack {m.pack_v:.2f} V, flags: {flags}\n\n"
              f"| actuator | commanded | applied | measured | |\n|---|---|---|---|---|\n{rows}\n\n"
              f"sensors: {sens or '-'}\n\nloop {m.loop_time_ms:.2f} ms, link age {m.firmware_link_age_ms:.0f} ms, "
              f"deadline misses {m.deadline_misses}")


def _plot(origin: str, name: str, window: Window) -> rrb.TimeSeriesView:
    return rrb.TimeSeriesView(origin=origin, name=name, time_ranges=window.visible(), axis_x=window.axis(),
                              plot_legend=rrb.PlotLegend(corner=rrb.Corner2D.LeftTop))


@dataclass(frozen=True)
class Window:
    """The time window every plot shows, relative to the viewer's time cursor."""
    before_s: float = DEFAULT_WINDOW_S
    after_s: float = 0.0

    def _range(self) -> tuple[rrb.TimeRangeBoundary, rrb.TimeRangeBoundary]:
        return (rrb.TimeRangeBoundary.cursor_relative(seconds=-self.before_s),
                rrb.TimeRangeBoundary.cursor_relative(seconds=self.after_s))

    def visible(self) -> rrb.VisibleTimeRange:
        start, end = self._range()
        return rrb.VisibleTimeRange(SRC, start=start, end=end)

    def axis(self) -> rrb.TimeAxis:
        start, end = self._range()
        return rrb.TimeAxis(link=rrb.components.LinkAxis.LinkToGlobal,
                            view_range=rr.TimeRange(start=start, end=end))


def build_blueprint(shape: Shape, window_s: float = DEFAULT_WINDOW_S, raw_messages: bool = True,
                    live: bool = False) -> rrb.Blueprint:
    """`live` keeps the cursor at the newest data; a recorded session shows a little of what follows the cursor."""
    window = Window(window_s, 0.0 if live else window_s / 6)
    tabs = []
    for rid in sorted(shape):
        s = shape[rid]
        base = ("robots", rid)
        plots: list[rrb.View] = [_plot(ep(*base, "act", a), f"{a}: commanded / applied / measured", window)
                                 for a in sorted(s.actuators)]
        plots += [_plot(ep(*base, "intent", c), f"intent {c}", window) for c in sorted(s.channels)]
        plots += [_plot(ep(*base, "sensors", x), f"sensor {x}", window) for x in sorted(s.sensors)]
        plots += [_plot(ep(*base, "health", h), h, window) for h in ("pack_v", "loop_time_ms", "link_age_ms")]
        timelines = rrb.StateTimelineView(
            origin="/", name="mode, flags, control, actuator activity", time_ranges=window.visible(),
            time_view=window.axis(), contents=[ep(*base, "status") + "/**", ep(*base, "active") + "/**"])
        cams: list[rrb.View] = [rrb.Spatial2DView(origin=ep(*base, "camera", c), name=f"camera {c}")
                                for c in sorted(s.cameras)]
        messages: list[rrb.View] = [rrb.TextLogView(
            origin="/", name="events, stops, control, notes",
            contents=[ep(*base, "log"), ep("session", "log")])]
        if raw_messages:
            messages.append(rrb.TextLogView(origin="/bus", name="all bus messages (filter by entity path)",
                                            contents=["/bus/**"]))
        right = rrb.Vertical(timelines, rrb.TextDocumentView(origin=ep(*base, "summary"), name="state at cursor"),
                             row_shares=[3, 2], name="state")
        tabs.append(rrb.Vertical(
            rrb.Grid(*cams, *plots, grid_columns=2, name="plots"),
            rrb.Horizontal(*messages, right, name="messages and state"),
            row_shares=[3, 2], name=rid))
    body: rrb.Container | rrb.View = tabs[0] if len(tabs) == 1 else rrb.Tabs(*tabs)
    if not tabs:
        body = rrb.TextLogView(origin="/session", name="waiting for robots")
    return rrb.Blueprint(body, rrb.TimePanel(timeline=SRC, expanded=True,
                        **({"play_state": rrb.components.PlayState.Following} if live else {})), rrb.SelectionPanel(state="collapsed"))


def convert_session(path: str | Path, raw_messages: bool = True) -> tuple[Shape, int]:
    """Log a session into the current recording stream. Returns the shape and message count."""
    records = list(reader.iter_messages(path))
    shape: Shape = {}
    for r in records:
        update_shape(shape, r.key, r.message)
    em = Emitter()
    conv = Converter(em, raw_messages)
    for r in records:
        conv.feed(r.key, r.message, r.log_time)
        if em.pending >= FLUSH_ROWS:
            em.flush()
    em.flush()
    if Path(path).is_dir():
        _log_video(path, shape)
    return shape, len(records)


def _log_video(session: str | Path, shape: Shape) -> None:
    """Every recorded camera frame, on both timelines at its capture time (the viewer shows the one at the cursor)."""
    for v in reader.list_videos(session):
        frames = v.frames()
        if not frames or not v.path.exists():
            continue
        _shape_of(v.robot, shape).cameras.add(v.camera)
        path = ep("robots", v.robot, "camera", v.camera)
        with open(v.path, "rb") as f:
            last = -10**18
            for fr in frames:
                if fr.capture_ns - last < 1e9 / VIDEO_MAX_FPS:
                    continue
                last = fr.capture_ns
                f.seek(fr.offset)
                rr.set_time(SRC, timestamp=np.datetime64(fr.capture_ns, "ns"))
                rr.set_time(LOG, timestamp=np.datetime64(fr.rx_ns, "ns"))
                rr.log(path, rr.EncodedImage(contents=f.read(fr.length), media_type="image/jpeg"))
    rr.reset_time()


def rerun_executable() -> str:
    found = shutil.which("rerun") or str(Path(sys.executable).parent / "rerun")
    if not Path(found).exists():
        raise FileNotFoundError("the rerun viewer executable was not found (pip package rerun-sdk)")
    return found


def resolve_session(arg: str) -> Path:
    p = Path(arg).expanduser()
    if p.is_dir() and (p / "bus.mcap").exists():
        return p
    if p.is_file() and p.suffix == ".mcap":
        return p
    raise FileNotFoundError(f"not a session directory (no bus.mcap): {p}")


def session_to_rrd(session: Path, out: Path, window_s: float, raw_messages: bool) -> int:
    rr.init(APP_ID, recording_id=session.name if session.is_dir() else session.stem, spawn=False)
    rr.save(out)
    shape, n = convert_session(session, raw_messages)
    bp = build_blueprint(shape, window_s, raw_messages)
    rr.send_blueprint(bp)
    rr.disconnect()
    return n


def run_live(window_s: float, raw_messages: bool, viewer: str | None = None) -> int:
    exe = viewer or rerun_executable()
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    proc = subprocess.Popen([exe, "--port", str(port), "--hide-welcome-screen"])
    rr.init(APP_ID, spawn=False)
    rr.connect_grpc(f"rerun+http://127.0.0.1:{port}/proxy")
    stop = False

    def on_signal(*_: Any) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    q: queue.Queue[tuple[str, Any, int]] = queue.Queue(50_000)
    b = robo_bus.Bus()
    b.subscribe(f"{robo_bus.namespace()}/**", lambda k, m: q.put_nowait((k, m, time.time_ns())) if not q.full() else None)
    shape: Shape = {}
    em = Emitter()
    conv = Converter(em, raw_messages)
    last_flush = last_bp = 0.0
    dirty = False
    sent_bp = False
    try:
        while not stop and proc.poll() is None:
            try:
                k, m, t = q.get(timeout=0.1)
                dirty |= update_shape(shape, k, m)
                conv.feed(k, m, t)
            except queue.Empty:
                pass
            now = time.monotonic()
            if now - last_flush > 0.25 and em.pending:
                em.flush()
                last_flush = now
            if dirty and now - last_bp > (0.5 if not sent_bp else 3.0):
                rr.send_blueprint(build_blueprint(shape, window_s, raw_messages, live=True))
                sent_bp, dirty, last_bp = True, False, now
    finally:
        b.close()
        if proc.poll() is None:
            proc.terminate()
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.logger.to_rerun")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--session", help="session directory (or .mcap file) to open in the Rerun viewer")
    g.add_argument("--live", action="store_true", help="open the viewer and stream the live bus until killed")
    ap.add_argument("--save", metavar="OUT.rrd", help="with --session: write an .rrd instead of opening the viewer")
    ap.add_argument("--window-s", type=float, default=DEFAULT_WINDOW_S,
                    help="seconds of history every plot shows before the time cursor (default: %(default)s)")
    ap.add_argument("--no-raw", action="store_true", help="do not log every message as a text line")
    a = ap.parse_args(argv)
    raw = not a.no_raw
    try:
        if a.live:
            return run_live(a.window_s, raw)
        session = resolve_session(a.session)
        if a.save:
            n = session_to_rrd(session, Path(a.save), a.window_s, raw)
            print(f"{n} messages -> {a.save}")
            return 0
        out_dir = Path(tempfile.gettempdir()) / "robo-history"
        out_dir.mkdir(exist_ok=True)
        out = out_dir / f"{session.name if session.is_dir() else session.stem}.rrd"
        n = session_to_rrd(session, out, a.window_s, raw)
        subprocess.Popen([rerun_executable(), str(out), "--hide-welcome-screen"], start_new_session=True,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(f"{n} messages -> {out}; viewer started")
        return 0
    except Exception as exc:
        print(f"to_rerun: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
