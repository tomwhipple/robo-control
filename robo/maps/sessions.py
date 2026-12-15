"""The archive reads the lab logger's sessions for the keyframes the bus did not bring it (robo-control#137).

A `map/keyframe` is announced once. One lost in a Wi-Fi gap never reaches the archive live, but the logger asks the
rover's ring for it (`rec/replay`) and writes it into its session (docs/recording.md, "The logger with a gap"). So the
service watches the logger's sessions directory (`~/lab-sessions/<ns>`, on the same machine) and merges each session's
`Keyframe` messages into the archive (`Archiver.merge_keyframes`):

- **while a session records**, soon after the logger caught something up: when the manifest's `record.recovered` has
  risen, at the next pass (the logger flushes its file every second and the manifest every 2 s, so what the count
  covered is on disk by then). The keyframe mirror then fetches the picture while the rover is still on that map;
- **once a session is finalised**, the whole of it, so what the service missed for any other reason (it was not
  running, its queue overflowed) is filled in too.

Only keyframes are merged. The rest of what the archive keeps comes again on the bus by itself (the whole map every
60 s, the stations every 30 s, the status every second), and a merge of runs or snapshots into an archive the service
is writing is `replay --merge`'s, by hand. A session counts once its manifest changes after the watcher first ran
(`since_ns` in `<archive>/_sessions.json`, with what was merged), so the service does not read back the lab's whole
history when it first starts; `replay --merge` does that for an older session. The file is read as a stream, which
works on a session still being written, and only the keyframe channels are decoded.
"""
from __future__ import annotations

import os
import threading
import time
from pathlib import Path
from typing import Callable

from robo.maps.archiver import Archiver
from robo.maps.replay import decode
from robo.maps.store import log, read_json, write_json

POLL_S = 15.0
STATE_FILE = "_sessions.json"
KEEP_ENTRIES = 400
MAX_FAILURES = 3
SUFFIX = "/map/keyframe"


def default_sessions_dir(namespace: str) -> Path:
    """Where the lab's logger service writes (lab-server.md: `--dir ~/lab-sessions/<ns>`)."""
    return Path(os.environ.get("ROBO_MAPS_SESSIONS") or Path.home() / "lab-sessions" / namespace).expanduser()


def session_keyframes(path: Path, finalized: bool) -> list[tuple[str, object, int]]:
    """Every `map/keyframe` of a session: (key, Keyframe, log time). A finalised file is read through its index, a file
    still being written as a stream as far as it is flushed; either way only the keyframe channels are decoded."""
    mcap = Path(path) / "bus.mcap"
    out = []
    if finalized:
        try:
            from mcap.reader import make_reader
            with open(mcap, "rb") as f:
                reader = make_reader(f)
                summary = reader.get_summary()
                if summary is None:
                    raise ValueError("no summary")
                topics = [c.topic for c in summary.channels.values() if c.topic.endswith(SUFFIX)]
                if not topics:
                    return []
                for _schema, ch, msg in reader.iter_messages(topics=topics):
                    kf = decode(ch.topic, msg.data)
                    if kf is not None:
                        out.append((ch.topic, kf, msg.log_time))
                return out
        except Exception:
            out = []
    from mcap.records import Channel, Message
    from mcap.stream_reader import StreamReader
    wanted: dict[int, str] = {}
    try:
        with open(mcap, "rb") as f:
            for rec in StreamReader(f, skip_magic=False, emit_chunks=False).records:
                if isinstance(rec, Channel):
                    if rec.topic.endswith(SUFFIX):
                        wanted[rec.id] = rec.topic
                elif isinstance(rec, Message) and rec.channel_id in wanted:
                    key = wanted[rec.channel_id]
                    kf = decode(key, rec.data)
                    if kf is not None:
                        out.append((key, kf, rec.log_time))
    except Exception:
        pass                    # a file cut off mid-write: what was read counts
    return out


class SessionWatcher:
    def __init__(self, archiver: Archiver, sessions_dir: Path, poll_s: float = POLL_S,
                 clock: Callable[[], int] = time.time_ns) -> None:
        self.archiver, self.dir, self.poll_s, self.clock = archiver, Path(sessions_dir).expanduser(), poll_s, clock
        self.state_path = archiver.archive.root / STATE_FILE
        self.counts = {"passes": 0, "merges": 0, "keyframes_added": 0, "unarchived": 0, "errors": 0}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.state = self._read_state()

    # ------------------------------------------------------------------ state
    def _read_state(self) -> dict:
        try:
            st = read_json(self.state_path)
            if isinstance(st, dict) and isinstance(st.get("since_ns"), int) and isinstance(st.get("sessions"), dict):
                return st
        except (OSError, ValueError):
            pass
        return {"since_ns": self.clock(), "sessions": {}}

    def _write_state(self) -> None:
        s = self.state["sessions"]
        if len(s) > KEEP_ENTRIES:
            for sid in sorted(s, key=lambda k: s[k].get("mtime_ns", 0))[:len(s) - KEEP_ENTRIES]:
                del s[sid]
        try:
            self.state_path.parent.mkdir(parents=True, exist_ok=True)
            write_json(self.state_path, self.state)
        except OSError as e:
            log(f"sessions: could not write {self.state_path}: {e}")

    # ------------------------------------------------------------------ one pass
    def scan(self) -> list[str]:
        """One look at the sessions directory; the sessions merged (by name)."""
        merged: list[str] = []
        changed = False
        try:
            subs = sorted(os.scandir(self.dir), key=lambda e: e.name)
        except OSError:
            subs = []
        for e in subs:
            if not e.is_dir(follow_symlinks=False):
                continue
            try:
                mtime = os.stat(os.path.join(e.path, "manifest.json"), follow_symlinks=False).st_mtime_ns
            except OSError:
                continue
            if mtime < self.state["since_ns"]:
                continue
            ent = self.state["sessions"].get(e.name, {})
            if ent.get("done") or ent.get("mtime_ns") == mtime and not ent.get("pending"):
                continue
            try:
                m = read_json(Path(e.path) / "manifest.json")
            except (OSError, ValueError):
                continue
            if not isinstance(m, dict):
                continue
            final = bool(m.get("finalized"))
            rec = m.get("record") or {}
            recovered = sum(v for v in (rec.get("recovered") or {}).values() if isinstance(v, int))
            # `seen`: the recovered count at the last look; `merged`: the count the last merge covered. A count is merged
            # one pass after it is seen, by when the logger has flushed what it counted.
            seen, upto, fails = ent.get("seen", 0), ent.get("merged", 0), ent.get("failures", 0)
            why = "finalised" if final else ("caught up" if seen > upto else "")
            new = {"mtime_ns": mtime, "seen": recovered, "merged": upto, "done": False, "failures": fails,
                   "pending": recovered > upto and not final}    # look again next pass even if the manifest is unchanged
            if why:
                if self._merge(Path(e.path), final, why):
                    merged.append(e.name)
                    new.update(merged=recovered if final else seen, done=final, failures=0)
                    new["pending"] = recovered > new["merged"] and not final
                else:
                    new.update(failures=fails + 1, pending=True)
                    if new["failures"] >= MAX_FAILURES:
                        new.update(done=True, pending=False)
                        log(f"sessions: {e.name}: given up after {MAX_FAILURES} failed reads; "
                            f"`python -m robo.maps replay --merge` it by hand")
            self.state["sessions"][e.name] = new
            changed = changed or new != ent
        self.counts["passes"] += 1
        if changed:
            self._write_state()
        return merged

    def _merge(self, path: Path, final: bool, why: str) -> bool:
        try:
            items = session_keyframes(path, final)
            res = self.archiver.merge_keyframes(items)
        except Exception as e:                   # one bad session never stops the service
            self.counts["errors"] += 1
            log(f"sessions: {path.name}: {type(e).__name__}: {e}")
            return False
        self.counts["merges"] += 1
        self.counts["keyframes_added"] += res["added"]
        self.counts["unarchived"] += res["unarchived"]
        if res["added"] or res["unarchived"]:
            log(f"sessions: {path.name} ({why}): {res['added']} keyframes added to the archive, {res['known']} already "
                f"there" + (f", {res['unarchived']} of maps the archive does not keep" if res["unarchived"] else ""))
        return True

    # ------------------------------------------------------------------ the thread
    def start(self) -> "SessionWatcher":
        self._write_state()
        self._thread = threading.Thread(target=self._run, name="maps-sessions", daemon=True)
        self._thread.start()
        log(f"sessions: merging the keyframes of {self.dir}'s sessions (changed since "
            f"{time.strftime('%Y-%m-%d %H:%M:%S', time.gmtime(self.state['since_ns'] / 1e9))}Z) every {self.poll_s:g} s")
        return self

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.scan()
            except Exception as e:
                self.counts["errors"] += 1
                log(f"sessions: {type(e).__name__}: {e}")
            self._stop.wait(self.poll_s)

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=10)

    def health(self) -> dict:
        return {"sessions_dir": str(self.dir), **{f"sessions_{k}": v for k, v in self.counts.items()}}
