"""A fake robot's run record on the bus (docs/interfaces.md §15): `rec/events`, `rec/frames`, `rec/table/<name>`,
`rec/run` and `rec/status`, every message numbered by `Header.stream` and `seq` and kept in a ring of the last 180 s
(at most 16 MiB), which answers `rec/replay` with the rover's limits: 256 KiB a reply, 2 MB/s, one query at a time.

For the logger's and the reader's tests (robo-control#137 Next 2 and 3); no robot, no simulator. Its rates and sizes
are the rover's (recording.md, "What a replay needs"). `messages()` returns what it published in time order with the
source times (as robo/testing/slam_fake.py's), `publish_live` puts them on a bus as time passes and `serve` answers
`rec/replay` there. A message `publish_live` is told to skip goes into the ring but not on the bus: a gap to catch up.
"""
from __future__ import annotations

import struct
import threading
import time
import zlib
from collections import deque
from typing import Callable, Iterator

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import record

RECORD_FORMAT = "rover-events-1"
BOOT0_NS = 3_600_000_000_000            # the fake robot's boot clock at its start: up an hour
EVENTS_PERIOD_S = 0.1                   # rec/events: a batch every 100 ms
IMU_HZ = 324                            # IMU reports a second (three sensors at about 100 Hz each)
STATE_HZ = 20
INTENT_HZ = 20
FRAME_HZ = 15
TRACE_HZ = 10                           # explore-trace rows while a run is on
KIND_IMU, KIND_STATE, KIND_INTENT = 1, 2, 3   # the fake's record kinds (the rover's own are in its recording.hpp)
_REC_HEAD = struct.Struct("<qHHI")      # boot_ns, kind, 0, payload length
ODOM_COLUMNS = "frame_seq,sensor_boot_ns,x_m,y_m,yaw_rad,v_mps,w_radps,gyro_z,vision_ok,match_px,cov_xx,cov_yy,cov_tt"
TRACE_COLUMNS = "boot_ns,state,activity,target_x,target_y,dist_m,heading_err,forward,turn,stop_mm,gap_src"
PRE_NS = 4_000_000_000                  # a run's record begins this long before its start, and ends this long after
TAIL_NS = 4_000_000_000


_FILL = bytes(range(251))               # a frame's filler: never 0xFF, so no JPEG marker inside it


def frame_jpeg(seq: int) -> bytes:
    """The fake camera's frame `seq`: JPEG start and end markers around filler, 19 to 23 KB (the rover's average)."""
    n = 19_000 + (seq * 37) % 4000 - 4
    k = seq % len(_FILL)
    pat = _FILL[k:] + _FILL[:k]
    return b"\xff\xd8" + (pat * (n // len(pat) + 1))[:n] + b"\xff\xd9"


def encode_records(records: list[tuple[int, int, bytes]]) -> bytes:
    """(boot_ns, kind, payload) records back to back, in the rover's events.bin layout."""
    return b"".join(_REC_HEAD.pack(t, k, 0, len(p)) + p for t, k, p in records)


def decode_records(data: bytes) -> list[tuple[int, int, bytes]]:
    out, i = [], 0
    while i < len(data):
        t, k, _, n = _REC_HEAD.unpack_from(data, i)
        i += _REC_HEAD.size
        out.append((t, k, bytes(data[i:i + n])))
        i += n
    return out


class Ring:
    """What one publisher sent, serialised as sent, for `seconds` or `capacity` bytes, whichever is less: the oldest
    message goes first. Its age is reckoned from the newest message's time, so a test's clock is the fake's own."""

    def __init__(self, capacity: int = record.RING_BYTES, seconds: float = record.RING_S) -> None:
        self.capacity = capacity
        self.max_age_ns = int(seconds * 1e9)
        self.bytes = 0
        self._all: deque[tuple[str, int, int, bytes]] = deque()            # (topic, seq, t_ns, data), oldest first
        self._topics: dict[str, deque[tuple[int, int, bytes]]] = {}        # topic -> (seq, t_ns, data), seq rising by 1
        self._newest_ns = 0

    def add(self, topic: str, seq: int, t_ns: int, data: bytes) -> None:
        held = self._topics.setdefault(topic, deque())
        if held and held[-1][0] + 1 != seq:
            raise ValueError(f"{topic}: seq {seq} after {held[-1][0]}")
        held.append((seq, t_ns, data))
        self._all.append((topic, seq, t_ns, data))
        self.bytes += len(data)
        self._newest_ns = max(self._newest_ns, t_ns)
        while self._all and (self.bytes > self.capacity or self._all[0][2] < self._newest_ns - self.max_age_ns):
            t, s, _, d = self._all.popleft()
            gone = self._topics[t].popleft()
            assert gone[0] == s
            self.bytes -= len(d)

    def topics(self) -> list[str]:
        return list(self._topics)

    def oldest(self, topic: str) -> tuple[int, int]:
        """(seq, t_ns) of the oldest message held of topic; (0, 0) for none."""
        held = self._topics.get(topic)
        return (held[0][0], held[0][1]) if held else (0, 0)

    def seconds(self) -> float:
        return (self._newest_ns - self._all[0][2]) / 1e9 if self._all else 0.0

    def first_since(self, topic: str, t_ns: int) -> int:
        """The seq of the first message held of topic at or after t_ns; 0 for none."""
        for seq, t, _ in self._topics.get(topic, ()):
            if t >= t_ns:
                return seq
        return 0

    def get(self, topic: str, from_seq: int, to_seq: int) -> list[tuple[int, bytes]]:
        held = self._topics.get(topic)
        if not held or to_seq < from_seq:
            return []
        first = held[0][0]
        lo, hi = max(from_seq, first) - first, min(to_seq, held[-1][0]) - first
        return [(held[i][0], held[i][2]) for i in range(lo, hi + 1)]


class Pacer:
    """At most `rate` bytes a second: a reply waits until the ones before it would have been sent at that rate."""

    def __init__(self, rate: float = record.REPLAY_BYTES_PER_S, clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        self.rate, self.clock, self.sleep = rate, clock, sleep
        self._free = 0.0

    def wait(self, nbytes: int) -> None:
        now = self.clock()
        if now < self._free:
            self.sleep(self._free - now)
            now = self._free
        self._free = now + nbytes / self.rate


class FakeRecord:
    """The fake robot's recorder: what it publishes, its ring, its answers to `rec/replay`."""

    def __init__(self, robot: str = "rover", stream: int = 0, *, ring_bytes: int = record.RING_BYTES,
                 ring_s: float = record.RING_S, run: tuple[float, float] | None = (5.0, 25.0), map_id: str = "room-1",
                 pacer: Pacer | None = None) -> None:
        """stream: Header.stream (0: from the first message's time). run: a run's start and end, seconds after the
        start of `messages()` or `publish_live`; None for none."""
        self.robot = robot
        self.stream = stream
        self.ring = Ring(ring_bytes, ring_s)
        self.pacer = pacer or Pacer()
        self.run = run
        self.map_id = map_id
        # What the robot itself would write (rover-bot's run directory), the reader's reference: every event record in
        # the recorder's order (boot_ns, kind, payload), every frame (seq, sensor_boot_ns, arrival_boot_ns), each
        # table's (columns, run_id, row) in order, and each run's RunRecords by phase.
        self.source_records: list[tuple[int, int, bytes]] = []
        self.source_frames: list[tuple[int, int, int]] = []
        self.source_rows: dict[str, list[tuple[str, str, str]]] = {}
        self.source_runs: dict[str, dict[int, pb.RunRecord]] = {}
        self.seq: dict[str, int] = {}
        self.replies = 0
        self.run_id = ""
        self._run_first: dict[str, int] = {}
        self._frame_seq = 0
        self._lock = threading.Lock()          # one query at a time, and never while a message goes into the ring
        self._answer_lock = threading.Lock()
        self._live_t0_ns = 0                   # publish_live's start (wall clock): the boot clock of announce()

    # -- what it publishes ---------------------------------------------------------------------------------------
    def key(self, topic: str) -> str:
        return robo_bus.robot_key(self.robot, topic)

    def emit(self, topic: str, msg, t_ns: int) -> tuple[str, object]:
        """Number msg (stream, seq, its time) and keep it in the ring: what the robot does as it publishes it."""
        with self._lock:
            if not self.stream:
                self.stream = record.stream_now(t_ns)
            seq = self.seq[topic] = self.seq.get(topic, 0) + 1
            msg.header.CopyFrom(pb.Header(source_time_ns=t_ns, synced=True, seq=seq, stream=self.stream))
            self.ring.add(topic, seq, t_ns, msg.SerializeToString())
            if self.run_id and not self._run_first.get(topic):
                self._run_first[topic] = seq       # a topic's first message in the run (its RUN_START, a new table)
        return self.key(topic), msg

    def timeline(self, seconds: float, t0_ns: int) -> Iterator[tuple[int, str, object]]:
        """(t_ns, topic, message without its header) in publishing order, made as it is consumed."""
        step_ns = int(EVENTS_PERIOD_S * 1e9)
        ticks = int(round(seconds / EVENTS_PERIOD_S))
        run_start, run_end = (None, None) if self.run is None else self.run
        frames: list[tuple[int, int]] = []        # (frame seq, boot_ns) taken in the current second
        odom: list[str] = []
        trace: list[str] = []
        for i in range(1, ticks + 1):
            t_ns, boot = t0_ns + i * step_ns, BOOT0_NS + i * step_ns
            t_s = i * EVENTS_PERIOD_S
            on = run_start is not None and run_start < t_s <= run_end
            if run_start is not None and abs(t_s - run_start) < EVENTS_PERIOD_S / 2:
                yield t_ns, "rec/run", self._run_start(t_ns, boot)
            yield t_ns, "rec/events", self._events(boot - step_ns, boot, i)
            for k in range(FRAME_HZ * i // 10 - FRAME_HZ * (i - 1) // 10):
                self._frame_seq += 1
                fb = boot - step_ns + (k + 1) * step_ns // 2
                frames.append((self._frame_seq, fb))
                self.source_frames.append((self._frame_seq, fb, fb + 45_000_000))
                odom.append(f"{self._frame_seq},{fb},{0.01 * i:.3f},{0.002 * i:.3f},0.100,0.200,0.000,0.001,1,"
                            f"{k + 3},0.0001,0.0001,0.0002")
            if on:
                trace.append(f"{boot},EXPLORING,DRIVING,1.200,0.400,{2.0 - 0.01 * (i % 100):.2f},0.050,0.30,0.00,"
                             f"{900 - i % 400},cam")
            if i % 10 == 0:
                yield t_ns, "rec/frames", self._frames(frames)
                yield t_ns, "rec/table/odom", self._rows("odom", ODOM_COLUMNS, odom, self.run_id if on else "")
                if trace:
                    yield t_ns, "rec/table/explore-trace", self._rows("explore-trace", TRACE_COLUMNS, trace,
                                                                      self.run_id)
                frames, odom, trace = [], [], []
                yield t_ns, "rec/status", self.status(boot, t_ns)
            if run_end is not None and abs(t_s - run_end) < EVENTS_PERIOD_S / 2:
                yield t_ns, "rec/run", self._run_end(t_ns, boot)

    def messages(self, seconds: float, t0_ns: int) -> list[tuple[str, object, int]]:
        """Run for `seconds` from t0_ns: (key, message, t_ns) of everything published, each in the ring."""
        out = []
        for t_ns, topic, msg in self.timeline(seconds, t0_ns):
            key, m = self.emit(topic, msg, t_ns)
            out.append((key, m, t_ns))
        return out

    def publish_live(self, bus, seconds: float, *, skip: Callable[[str, object], bool] | None = None,
                     stop: threading.Event | None = None) -> int:
        """Publish on bus as time passes; a message skip(key, message) is true for goes into the ring only.
        Returns the number of messages published."""
        t0 = self._live_t0_ns = time.time_ns()
        start = time.monotonic()
        sent = 0
        for t_ns, topic, msg in self.timeline(seconds, t0):
            delay = start + (t_ns - t0) / 1e9 - time.monotonic()
            if delay > 0 and (stop.wait(delay) if stop else time.sleep(delay)):
                break
            key, m = self.emit(topic, msg, t_ns)
            if skip is None or not skip(key, m):
                bus.publish(key, m)
                sent += 1
        return sent

    def announce(self, bus) -> None:
        """Publish a rec/status now, as the robot does every second whether or not it is publishing anything else.
        rec/* is dropped on congestion (robo/bus DROP_ON_CONGESTION), so a logger that lost the last messages and the
        last rec/status of publish_live learns of them only from a later one (robo-control#192). It is stamped at the
        fake's own clock, the newest message's time, so announcing does not age the ring."""
        with self._lock:
            t_ns = self.ring._newest_ns or time.time_ns()
        boot = BOOT0_NS + (t_ns - self._live_t0_ns if self._live_t0_ns else 0)
        key, m = self.emit("rec/status", self.status(boot, t_ns), t_ns)
        bus.publish(key, m)

    def _events(self, b0: int, b1: int, i: int) -> pb.RecordEvents:
        recs: list[tuple[int, int, bytes]] = []
        n_imu = IMU_HZ * i // 10 - IMU_HZ * (i - 1) // 10
        for k in range(n_imu):
            recs.append((b0 + (k + 1) * (b1 - b0) // n_imu, KIND_IMU, struct.pack("<4f", 0.01 * k, -0.02, 9.81, 0.001 * i)))
        for k in range(STATE_HZ // 10):
            st = pb.State(mode="MOVING", pack_v=7.4, flags=["SLOWED"] if i % 50 == 0 else [],
                          actuators=[pb.Actuator(name="left", commanded=0.3, applied=0.3, measured=0.29, has_measured=True)])
            recs.append((b0 + (k + 1) * (b1 - b0) // 2 - 1, KIND_STATE, st.SerializeToString()))
        for k in range(INTENT_HZ // 10):
            it = pb.Intent(channels={"forward": 0.3, "turn": 0.0})
            recs.append((b0 + (k + 1) * (b1 - b0) // 2 - 2, KIND_INTENT, it.SerializeToString()))
        recs.sort(key=lambda r: r[0])
        self.source_records += recs
        return pb.RecordEvents(format=RECORD_FORMAT, count=len(recs), records=encode_records(recs),
                               first_boot_ns=recs[0][0], last_boot_ns=recs[-1][0])

    def _frames(self, frames: list[tuple[int, int]]) -> pb.FrameIndex:
        return pb.FrameIndex(camera="mast", camera_stream=self.stream + 1, seq=[s for s, _ in frames],
                             sensor_boot_ns=[b for _, b in frames], arrival_boot_ns=[b + 45_000_000 for _, b in frames],
                             size=[len(frame_jpeg(s)) for s, _ in frames],
                             crc32=[zlib.crc32(frame_jpeg(s)) for s, _ in frames],
                             pan_mrad=[(s * 53) % 1600 - 800 for s, _ in frames], flags=[0 for _ in frames])

    def _rows(self, table: str, columns: str, rows: list[str], run_id: str) -> pb.RecordRows:
        self.source_rows.setdefault(table, []).extend((columns, run_id, r) for r in rows)
        return pb.RecordRows(table=table, columns=columns, rows=rows, run_id=run_id)

    def _run_start(self, t_ns: int, boot: int) -> pb.RunRecord:
        self.run_id = time.strftime("%Y%m%d-%H%M%S", time.gmtime(t_ns / 1e9))
        with self._lock:
            self._run_first = {t: self.ring.first_since(t, t_ns - PRE_NS) for t in self.ring.topics()}
        m = pb.RunRecord(phase=pb.RUN_START, run_id=self.run_id, kind="explore", map_id=self.map_id, request_id=7,
                         start_boot_ns=boot, start_utc_ns=t_ns, pre_ns=PRE_NS, tail_ns=TAIL_NS,
                         run=[pb.KeyValue(key="run_id", value=self.run_id), pb.KeyValue(key="map", value=self.map_id),
                              pb.KeyValue(key="time_limit_s", value="300"), pb.KeyValue(key="state", value="running")],
                         meta=[pb.KeyValue(key="roverslam", value="fake"), pb.KeyValue(key="events_format",
                                                                                      value=RECORD_FORMAT),
                               pb.KeyValue(key="run_map", value=self.map_id),
                               pb.KeyValue(key="preroll_window_ms", value=str(PRE_NS // 1_000_000))])
        self.source_runs.setdefault(self.run_id, {})[pb.RUN_START] = m
        return m

    def _run_end(self, t_ns: int, boot: int) -> pb.RunRecord:
        assert self.run is not None
        start_boot = BOOT0_NS + int(round(self.run[0] / EVENTS_PERIOD_S)) * int(EVENTS_PERIOD_S * 1e9)
        m = pb.RunRecord(phase=pb.RUN_END, run_id=self.run_id, kind="explore", map_id=self.map_id, request_id=7,
                         start_boot_ns=start_boot, start_utc_ns=t_ns - (boot - start_boot), pre_ns=PRE_NS,
                         end_boot_ns=boot, tail_ns=TAIL_NS, end_reason=pb.END_DONE, end_text="nothing left to see",
                         run=[pb.KeyValue(key="run_id", value=self.run_id), pb.KeyValue(key="map", value=self.map_id),
                              pb.KeyValue(key="time_limit_s", value="300"), pb.KeyValue(key="state", value="ended"),
                              pb.KeyValue(key="end_reason", value="DONE")],
                         meta=[pb.KeyValue(key="run_end_reason", value="DONE")])
        self.source_runs.setdefault(self.run_id, {})[pb.RUN_END] = m
        self.run_id = ""
        self._run_first = {}
        return m

    def write_run_dir(self, out, run_id: str) -> None:
        """Write the run's directory as the robot itself would have (rover-bot pi/slam/run_recording.hpp): the event
        records and the frames from its start less PRE_NS to its end plus TAIL_NS (boot clock), frames.idx rows of
        (sensor_boot_ns, arrival_ns, offset, size, 0), meta.txt (format=1, the start's lines, the closing ones),
        run.txt (all its lines at the end) and each table's rows of the run under its header. For the reader's
        tests: what `robo.logger.runs extract` must give back from a lab session."""
        from pathlib import Path
        out = Path(out)
        out.mkdir(parents=True, exist_ok=True)
        runs = self.source_runs[run_id]
        start, end = runs[pb.RUN_START], runs.get(pb.RUN_END)
        lo = start.start_boot_ns - start.pre_ns
        hi = end.end_boot_ns + end.tail_ns if end is not None else max(r[0] for r in self.source_records)
        (out / "events.bin").write_bytes(encode_records([r for r in self.source_records if lo <= r[0] <= hi]))
        off, idx, jpegs = 0, [], []
        for seq, sensor, arrival in self.source_frames:
            if lo <= sensor <= hi:
                j = frame_jpeg(seq)
                idx.append(struct.pack("<qqQII", sensor, arrival, off, len(j), 0))
                jpegs.append(j)
                off += len(j)
        (out / "frames.bin").write_bytes(b"".join(jpegs))
        (out / "frames.idx").write_bytes(b"".join(idx))
        kv = lambda lines: "".join(f"{x.key}={x.value}\n" for x in lines)   # noqa: E731
        (out / "meta.txt").write_text("format=1\n" + kv(start.meta) + (kv(end.meta) if end is not None else ""))
        (out / "run.txt").write_text(kv((end or start).run))
        for table, rows in self.source_rows.items():
            mine = [(c, r) for c, rid, r in rows if rid == run_id]
            if mine:
                (out / f"{table}.csv").write_text(mine[0][0] + "\n" + "".join(r + "\n" for _, r in mine))

    def status(self, boot: int, t_ns: int) -> pb.RecordStatus:
        """What the ring holds now (rec/status)."""
        with self._lock:
            topics = []
            for topic in sorted(self.seq):
                oldest, oldest_ns = self.ring.oldest(topic)
                topics.append(pb.RecordTopic(topic=topic, newest_seq=self.seq[topic], oldest_seq=oldest,
                                             oldest_ns=oldest_ns, run_first_seq=self._run_first.get(topic, 0)))
            return pb.RecordStatus(boot_ns=boot, run_id=self.run_id, topics=topics, ring_bytes=self.ring.bytes,
                                   ring_capacity=self.ring.capacity, ring_seconds=self.ring.seconds(),
                                   replies=self.replies)

    # -- catching up ----------------------------------------------------------------------------------------------
    def answer(self, req: pb.RecordRequest) -> pb.RecordReply:
        """The reply to one rec/replay query: the wanted messages the ring holds, from max(from_seq, oldest), at most
        REPLY_MAX_BYTES of them (`more` then), exactly as published. Reads the ring only."""
        reply = pb.RecordReply(topic=req.topic, stream=req.stream)
        with self._lock:
            reply.known_stream = bool(self.stream) and req.stream == self.stream
            if not reply.known_stream:
                return reply
            reply.oldest_seq = self.ring.oldest(req.topic)[0]
            reply.newest_seq = self.seq.get(req.topic, 0)
            wanted = self.ring.get(req.topic, max(req.from_seq, 1), req.to_seq or reply.newest_seq)
        size = 0
        for _, data in wanted:
            if size + len(data) > record.REPLY_MAX_BYTES:
                reply.more = True
                break
            reply.messages.append(data)
            size += len(data)
        return reply

    def serve_request(self, req: pb.RecordRequest) -> pb.RecordReply:
        """answer(), one query at a time and paced to REPLAY_BYTES_PER_S: what the robot's replay thread does."""
        with self._answer_lock:
            reply = self.answer(req)
            self.pacer.wait(record.reply_bytes(reply))
            self.replies += 1
            return reply

    def serve(self, bus) -> None:
        """Answer rec/replay on bus."""
        bus.serve(robo_bus.rec_replay_key(self.robot), self.serve_request, pb.RecordRequest)
