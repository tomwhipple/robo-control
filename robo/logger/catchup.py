"""The logger's holes in a robot's record and how it fills them (docs/recording.md, "The logger with a gap";
docs/interfaces.md §15).

Every message a ring keeps has `Header.stream` set. For each key and stream the logger keeps the highest `seq` it
has written (`top`) and the holes below it, asks `rec/replay` for each hole (oldest first, one query in flight per
robot), drops a message it already has, and marks what cannot be had as a `RecordHole`. This module is the
bookkeeping only, with no bus and no thread: the recorder (robo/logger/recorder.py) feeds it what it writes, the
robots' `rec/status` and the replies, and sends the queries it hands out.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import record

REQUEST_TIMEOUT_S = 3.0                 # a query with no answer in this long is asked again ...
RETRY_S = (1.0, 2.0, 4.0)               # ... after these delays, then every RETRY_LAST_S
RETRY_LAST_S = 10.0
GIVE_UP_S = record.RING_S               # a hole still unanswered after this long is "no answer"
TAIL_WAIT_S = 1.0                       # rec/status ahead of what arrived, with nothing new for this long: a tail gap


@dataclass
class Hole:
    """Missing messages of one key and stream, from_seq to to_seq inclusive."""
    key: str
    stream: int
    from_seq: int
    to_seq: int
    from_ns: int = 0                    # the source times of the messages had on either side (0: not known)
    to_ns: int = 0
    opened_ns: int = 0
    next_ask_ns: int = 0
    tries: int = 0                      # queries that went unanswered


@dataclass
class Track:
    """One key and stream as written in this session."""
    key: str = ""
    stream: int = 0
    top: int = 0                        # the highest seq written
    top_ns: int = 0
    fresh: bool = True                  # the next message starts the segment's record of this key (no hole below it)
    first_seq: int = 0                  # the first seq of the current segment
    floor: int = 0                      # the top when the segment began: what is at or below it is had (or a hole)
    late_checked: bool = False          # the join-late rule (rec/status run_first_seq) has been applied this segment
    tail: tuple[int, int] | None = None   # (newest_seq a rec/status announced past top, when it was first seen)
    holes: list[Hole] = field(default_factory=list)


@dataclass
class Ask:
    """A rec/replay query to send: to robot `robot`, for (part of) `hole`."""
    robot: str
    key: str
    stream: int
    request: pb.RecordRequest


class CatchUp:
    def __init__(self, requester: str = "") -> None:
        self.requester = requester
        self.tracks: dict[tuple[str, int], Track] = {}
        self.marked: list[pb.RecordHole] = []          # this session's holes that could not be filled
        self.recovered: dict[str, int] = {}            # robot -> messages written from replies
        self.in_flight: set[str] = set()               # robots with a query out
        self._status: dict[tuple[str, int], pb.RecordStatus] = {}   # (robot, stream) -> its latest rec/status
        self.session_id = ""

    # -- the session's shape -------------------------------------------------------------------------------------
    def reset(self, session_id: str = "") -> None:
        """A new session: nothing is known of it yet."""
        self.tracks.clear()
        self.marked = []
        self.recovered = {}
        self.session_id = session_id

    def new_segment(self) -> None:
        """Recording (re)starts: what a paused logger did not write is the activity gate, not a hole. The holes
        already open are still chased."""
        for t in self.tracks.values():
            t.fresh = True
            t.floor = t.top
            t.late_checked = False
            t.tail = None

    def open_holes(self) -> list[Hole]:
        return [h for t in self.tracks.values() for h in t.holes]

    @property
    def recovering(self) -> int:
        return sum(len(t.holes) for t in self.tracks.values())

    # -- what is written -----------------------------------------------------------------------------------------
    def accept(self, key: str, header: pb.Header, now_ns: int, *, recovered: bool = False) -> bool:
        """A message of a ringed topic is about to be written: True to write it, False when it is one already had.
        A seq past the next one expected opens a hole; a seq inside a hole fills it."""
        stream, seq = int(header.stream), int(header.seq)
        if not stream or not seq:
            return True
        t_ns = int(header.source_time_ns)
        tr = self.tracks.get((key, stream))
        if tr is None:
            tr = self.tracks[(key, stream)] = Track(key=key, stream=stream)
            # A publisher that restarted while this key was being recorded: its new stream's first messages were
            # published to us too, so the ones before this one are missed.
            restarted = any(k == key and s != stream and not old.fresh for (k, s), old in self.tracks.items())
            if restarted and not recovered:
                tr.fresh, tr.first_seq, tr.late_checked = False, 1, True
        if self._fill(tr, seq, t_ns):
            if recovered:
                self._count(key)
            return True
        if tr.fresh:
            if seq <= tr.top:
                return False
            tr.fresh = False
            tr.top, tr.top_ns, tr.first_seq = seq, t_ns, seq
            if recovered:
                self._count(key)
            self._join_late(key, stream, tr, now_ns)
            return True
        if seq <= tr.top:
            return False
        if seq > tr.top + 1:
            tr.holes.append(Hole(key, stream, tr.top + 1, seq - 1, from_ns=tr.top_ns, to_ns=t_ns, opened_ns=now_ns,
                                 next_ask_ns=now_ns))
        tr.top, tr.top_ns = seq, t_ns
        if tr.tail and tr.top >= tr.tail[0]:
            tr.tail = None
        if recovered:
            self._count(key)
        return True

    def _count(self, key: str) -> None:
        rid = robo_bus.topic_of(key)[0] or ""
        self.recovered[rid] = self.recovered.get(rid, 0) + 1

    @staticmethod
    def _fill(tr: Track, seq: int, t_ns: int) -> bool:
        for i, h in enumerate(tr.holes):
            if h.from_seq <= seq <= h.to_seq:
                if h.from_seq == h.to_seq:
                    del tr.holes[i]
                elif seq == h.from_seq:
                    h.from_seq, h.from_ns = seq + 1, t_ns
                elif seq == h.to_seq:
                    h.to_seq, h.to_ns = seq - 1, t_ns
                else:
                    upper = Hole(h.key, h.stream, seq + 1, h.to_seq, from_ns=t_ns, to_ns=h.to_ns, opened_ns=h.opened_ns,
                                 next_ask_ns=h.next_ask_ns, tries=h.tries)
                    h.to_seq, h.to_ns = seq - 1, t_ns
                    tr.holes.insert(i + 1, upper)
                return True
        return False

    # -- what the robot says it holds ----------------------------------------------------------------------------
    def on_status(self, robot: str, status: pb.RecordStatus, now_ns: int) -> None:
        """A robot's rec/status: the join-late rule for the keys first written this segment, a tail gap for a key
        whose newest is past what arrived, and a key of a run on that nothing has arrived of."""
        stream = int(status.header.stream)
        if not stream:
            return
        self._status[(robot, stream)] = status
        for tp in status.topics:
            key = robo_bus.robot_key(robot, tp.topic)
            tr = self.tracks.get((key, stream))
            if tr is None:
                # Nothing of this key yet in this stream: a run that is on has its record from run_first_seq.
                if status.run_id and tp.run_first_seq and tp.newest_seq >= tp.run_first_seq:
                    tr = self.tracks[(key, stream)] = Track(key=key, stream=stream, top=tp.newest_seq, fresh=False,
                                                            first_seq=tp.run_first_seq, late_checked=True)
                    tr.holes.append(Hole(key, stream, tp.run_first_seq, tp.newest_seq, opened_ns=now_ns,
                                         next_ask_ns=now_ns))
                continue
            if tr.fresh:
                continue
            if not tr.late_checked:
                self._join_late(key, stream, tr, now_ns)
            if tp.newest_seq > tr.top and tr.tail is None:
                tr.tail = (int(tp.newest_seq), now_ns)

    def _join_late(self, key: str, stream: int, tr: Track, now_ns: int) -> None:
        rid, topic = robo_bus.topic_of(key)
        st = self._status.get((rid or "", stream))
        if st is None:
            return                               # decided at the robot's next rec/status
        tr.late_checked = True
        if not st.run_id:
            return
        for tp in st.topics:
            lo = max(int(tp.run_first_seq), tr.floor + 1)
            if tp.topic == topic and tp.run_first_seq and lo < tr.first_seq:
                tr.holes.insert(0, Hole(key, stream, lo, tr.first_seq - 1, opened_ns=now_ns, next_ask_ns=now_ns))
                tr.first_seq = lo

    def check_tails(self, now_ns: int) -> None:
        """A tail gap that the next message has not closed within TAIL_WAIT_S becomes a hole."""
        for tr in self.tracks.values():
            if tr.tail is None:
                continue
            newest, seen = tr.tail
            if tr.top >= newest:
                tr.tail = None
            elif now_ns - seen >= TAIL_WAIT_S * 1e9:
                tr.holes.append(Hole(tr.key, tr.stream, tr.top + 1, newest, from_ns=tr.top_ns, opened_ns=now_ns,
                                     next_ask_ns=now_ns))
                tr.top, tr.tail = newest, None

    # -- asking --------------------------------------------------------------------------------------------------
    def due(self, now_ns: int) -> list[Ask]:
        """The queries to send now: for each robot with none out, its oldest hole whose time to ask has come."""
        best: dict[str, Hole] = {}
        for h in self.open_holes():
            rid = robo_bus.topic_of(h.key)[0]
            if not rid or rid in self.in_flight or h.next_ask_ns > now_ns:
                continue
            cur = best.get(rid)
            if cur is None or (h.from_ns or h.opened_ns, h.key, h.from_seq) < (cur.from_ns or cur.opened_ns, cur.key,
                                                                                cur.from_seq):
                best[rid] = h
        out = []
        for rid, h in best.items():
            self.in_flight.add(rid)
            out.append(Ask(rid, h.key, h.stream, pb.RecordRequest(
                topic=robo_bus.topic_of(h.key)[1], stream=h.stream, from_seq=h.from_seq, to_seq=h.to_seq,
                requester=self.requester)))
        return out

    def on_reply(self, ask: Ask, reply: pb.RecordReply | None, now_ns: int) -> list[pb.RecordHole]:
        """After the reply's messages have been written (accept): mark the parts of the request the ring cannot
        give, schedule the rest. Returns the holes marked now."""
        self.in_flight.discard(ask.robot)
        tr = self.tracks.get((ask.key, ask.stream))
        if tr is None:
            return []
        req = ask.request
        lo, hi = int(req.from_seq), int(req.to_seq)
        if reply is None:
            for h in tr.holes:
                if h.from_seq <= hi and h.to_seq >= lo:
                    delay = RETRY_S[h.tries] if h.tries < len(RETRY_S) else RETRY_LAST_S
                    h.tries += 1
                    h.next_ask_ns = now_ns + int(delay * 1e9)
            return []
        gone = [(a, b, why) for a, b, why in record.unfilled(req, reply)]
        if not reply.more:
            # What the ring gave is all it has of the request: the rest of it is gone too.
            gone.append((lo, hi, record.OUT_OF_THE_RING))
        marked = []
        for a, b, why in gone:
            marked += self._mark(tr, a, b, why)
        for h in tr.holes:
            if h.from_seq <= hi and h.to_seq >= lo:
                h.next_ask_ns = now_ns           # cut at the reply's size: ask again at once from where it stopped
        return marked

    def _mark(self, tr: Track, a: int, b: int, reason: str) -> list[pb.RecordHole]:
        out = []
        keep: list[Hole] = []
        for h in tr.holes:
            if h.to_seq < a or h.from_seq > b:
                keep.append(h)
                continue
            lo, hi = max(a, h.from_seq), min(b, h.to_seq)
            out.append(record.hole(h.key, h.stream, lo, hi, reason, session_id=self.session_id,
                                   from_ns=h.from_ns if lo == h.from_seq else 0,
                                   to_ns=h.to_ns if hi == h.to_seq else 0))
            if h.from_seq < lo:
                keep.append(Hole(h.key, h.stream, h.from_seq, lo - 1, h.from_ns, 0, h.opened_ns, h.next_ask_ns, h.tries))
            if hi < h.to_seq:
                keep.append(Hole(h.key, h.stream, hi + 1, h.to_seq, 0, h.to_ns, h.opened_ns, h.next_ask_ns, h.tries))
        tr.holes = sorted(keep, key=lambda h: h.from_seq)
        self.marked += out
        return out

    def expire(self, now_ns: int) -> list[pb.RecordHole]:
        """Holes unanswered for GIVE_UP_S: "no answer"."""
        out = []
        for tr in self.tracks.values():
            for h in list(tr.holes):
                if h.tries and now_ns - h.opened_ns >= GIVE_UP_S * 1e9:
                    out += self._mark(tr, h.from_seq, h.to_seq, record.NO_ANSWER)
        return out

    def give_up(self) -> list[pb.RecordHole]:
        """The session ends with holes still open: each is marked, none left silently missing."""
        out = []
        for tr in self.tracks.values():
            for h in list(tr.holes):
                out += self._mark(tr, h.from_seq, h.to_seq, record.NO_ANSWER)
        return out


def hole_dict(h: pb.RecordHole) -> dict:
    """A RecordHole as the manifest's `holes` lists it."""
    return {"key": h.key, "stream": h.stream, "from_seq": h.from_seq, "to_seq": h.to_seq, "from_ns": h.from_ns,
            "to_ns": h.to_ns, "reason": h.reason}
