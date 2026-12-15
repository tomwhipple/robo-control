"""Replay recorded lab sessions into an archive: the same state machine as the service, fed from `bus.mcap`.

The lab logger writes the bus's own bytes (a channel with no schema), so a message is decoded by its key
(`robo.bus.message_type`); a file written with schemas gives the decoded message. Messages are fed in log-time order
with their log time as the clock, so the snapshots, the index lines and the lab session ids (from the recorded
`session/state`) come out as they would have live, to the second. Sessions are fed in the order given, through one
`Archiver`, so a run that crosses from one file of a session to the next is one run.
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Iterable

from robo import bus as robo_bus
from robo.logger.reader import iter_messages
from robo.maps.archiver import Archiver
from robo.maps.store import Archive, log

WANTED = ("map/tiles", "map/stations", "map/objects", "map/status", "pose", "info", "map/director", "map/keyframe",
          "session/state")


def decode(key: str, msg: Any) -> Any | None:
    if not isinstance(msg, (bytes, bytearray)):
        return msg
    cls = robo_bus.message_type(key)
    if cls is None:
        return None
    out = cls()
    try:
        out.ParseFromString(bytes(msg))
    except Exception:
        return None
    return out


def namespace_of(session: Path) -> str:
    p = Path(session)
    try:
        m = json.loads((p / "manifest.json").read_text()) if p.is_dir() else {}
        return m.get("namespace") or p.parent.name
    except (OSError, ValueError):
        return p.parent.name


def replay(archive: Archive, sessions: Iterable[Path], *, robots: frozenset[str] | None = None,
           interval_s: float | None = None, close_open: bool = True, namespace: str | None = None,
           merge: bool = False) -> Archiver:
    """Feed every session (a directory with `bus.mcap`, or a .mcap file) in order; returns the finished Archiver.

    `merge` fills an archive that already holds runs (a live service may be writing to it): a run the index already
    has is skipped, a map keeps its metadata, only run-end snapshots and a save `map.json` lacks are written, keyframes
    the map's file lacks are added, no state file is read or written, and at the end the robot's index is put in time
    order with the runs renumbered (see `Archive.renumber_runs`)."""
    sessions = [Path(s).expanduser() for s in sessions]
    ns = namespace or (namespace_of(sessions[0]) if sessions else "")
    kw = {} if interval_s is None else {"interval_s": interval_s}
    arc = Archiver(archive, ns, robots, merge=merge, **kw)
    for s in sessions:
        n = 0
        for rec in iter_messages(s):
            topic = robo_bus.topic_of(rec.key)[1]
            if topic not in WANTED:
                continue
            msg = decode(rec.key, rec.message)
            if msg is None:
                continue
            arc.feed(rec.key, msg, rec.log_time)
            n += 1
        log(f"replayed {s.name}: {n} messages")
    arc.finish(close_open=close_open)
    if merge:
        for rid in sorted(arc.r):
            n = archive.renumber_runs(rid)
            log(f"{rid}: index renumbered ({n} lines changed)" if n >= 0 else
                f"{rid}: the index grew while it was being renumbered; left as it is, run the replay again")
    return arc
