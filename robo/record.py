"""A run's record from the robot (docs/interfaces.md §15, docs/recording.md "A run's record from the robot"): the
ring's sizes, the reply limits of `rec/replay`, and what of a request a reply could not fill.

Publishers (the fake one in robo/testing/record_fake.py; the rover's `roverslam` in C++ with the same numbers) and
the logger, which asks for what it missed and marks the rest as a `RecordHole`, share these rules. Standard library and
the message classes only.
"""
from __future__ import annotations

import robo_v1_pb2 as pb

RING_S = 180.0                         # a ring holds the last this many seconds of what its publisher sent
RING_BYTES = 16 * 1024 * 1024          # the rover's roverslam ring, allocated once (about 6 MB used at its rates)
REPLY_MAX_BYTES = 256 * 1024           # the messages of one RecordReply together; `more` asks for the rest
REPLAY_BYTES_PER_S = 2_000_000         # a publisher sends catch-up replies at most this fast, one query at a time
BATCH_CLOSE_BYTES = 16 * 1024          # a record batch is closed at its period or at this size (each < 32 KiB)

OUT_OF_THE_RING = "out of the ring"
PUBLISHER_RESTARTED = "publisher restarted"
NO_ANSWER = "no answer"


def stream_now(t_ns: int) -> int:
    """A publishing process's `Header.stream`: its start (UTC) in microseconds."""
    return t_ns // 1000


def reply_bytes(reply: pb.RecordReply) -> int:
    """What a reply carries of messages: the size its limit counts."""
    return sum(len(m) for m in reply.messages)


def next_from(req: pb.RecordRequest, reply: pb.RecordReply) -> int:
    """The from_seq to ask next after a reply cut at its limit (`more`); 0 when nothing is left to ask."""
    if not reply.more or not reply.messages:
        return 0
    return header_of(reply.messages[-1]).seq + 1


def header_of(data: bytes) -> pb.Header:
    """The Header of a serialised message a ring keeps, whatever its type: every one carries it as field 1. Reads the
    wire format just far enough to find it (an empty Header when there is none)."""
    i, n = 0, len(data)
    while i < n:
        tag, i = _varint(data, i)
        field, wire = tag >> 3, tag & 7
        if wire == 0:
            _, i = _varint(data, i)
        elif wire == 1:
            i += 8
        elif wire == 5:
            i += 4
        elif wire == 2:
            size, i = _varint(data, i)
            if field == 1:
                return pb.Header.FromString(data[i:i + size])
            i += size
        else:
            break
    return pb.Header()


def _varint(data: bytes, i: int) -> tuple[int, int]:
    out, shift = 0, 0
    while i < len(data):
        b = data[i]
        i += 1
        out |= (b & 0x7F) << shift
        if not b & 0x80:
            break
        shift += 7
    return out, i


def unfilled(req: pb.RecordRequest, reply: pb.RecordReply | None) -> list[tuple[int, int, str]]:
    """The parts of a request a reply cannot fill, as (from_seq, to_seq, reason): the part below what the ring still
    holds ("out of the ring"), or the whole request when the publisher no longer knows the stream ("publisher
    restarted") or nobody answered (reply None: "no answer"). A reply cut short (`more`) is not a hole: ask again.
    A request open at the top (to_seq 0) is bounded by the reply's newest_seq."""
    to = req.to_seq
    if reply is None:
        return [(req.from_seq, to or req.from_seq, NO_ANSWER)]
    if not reply.known_stream:
        return [(req.from_seq, to or req.from_seq, PUBLISHER_RESTARTED)]
    to = to or reply.newest_seq
    if to < req.from_seq:
        return []
    if reply.oldest_seq == 0:            # the ring holds nothing of the topic: all of it that was published is gone
        top = min(to, reply.newest_seq)
        return [(req.from_seq, top, OUT_OF_THE_RING)] if top >= req.from_seq else []
    if req.from_seq < reply.oldest_seq:
        return [(req.from_seq, min(to, reply.oldest_seq - 1), OUT_OF_THE_RING)]
    return []


def hole(key: str, stream: int, from_seq: int, to_seq: int, reason: str, *, session_id: str = "",
         from_ns: int = 0, to_ns: int = 0) -> pb.RecordHole:
    """The `RecordHole` the logger publishes on session/hole for a part it could not fill."""
    return pb.RecordHole(session_id=session_id, key=key, stream=stream, from_seq=from_seq, to_seq=to_seq,
                         from_ns=from_ns, to_ns=to_ns, reason=reason)
