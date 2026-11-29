"""The lab server's session service: the logger service's sessions, for consoles on other machines
(docs/interfaces.md §8).

    python -m robo.labsessions.service [--dir ~/lab-sessions/<ns>]

Answers `<ns>/lab/sessions/request` queries: LIST (the index of the sessions directory), FILES (one session's
files) and READ (a piece of one file, at most 1 MiB, with its CRC-32). It only reads: it never writes into the
sessions directory and never publishes anything but its replies, so it never commands a robot. It follows the
service logger's `<ns>/session/state` to say which session is being recorded now.

Only regular files inside a session directory (one that holds a `bus.mcap`) are served; dot files and the
logger's `*.tmp` files are not listed. A path that leaves the session directory, through `..` or a symbolic
link, is refused.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import signal
import socket
import sys
import threading
import time
import zlib
from pathlib import Path

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import labsessions

SESSION_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}")
STATE_FRESH_S = 3.0     # a SessionState older than this no longer says what is recording
MAX_READERS = 8         # READs served at once; the rest wait their turn


def log(text: str) -> None:
    print(f"labsessions: {text}", flush=True)


def default_dir() -> Path:
    return Path.home() / "lab-sessions" / robo_bus.namespace()


def _listed(rel: str) -> bool:
    name = rel.rsplit("/", 1)[-1]
    return not name.startswith(".") and not name.endswith(".tmp")


class Service:
    def __init__(self, bus: robo_bus.Bus, sessions_dir: str | Path, host: str | None = None) -> None:
        self.bus = bus
        self.dir = Path(sessions_dir).expanduser()
        self.host = host or socket.gethostname()
        self._lock = threading.Lock()
        self._manifests: dict[str, tuple[tuple[int, int], dict]] = {}   # id -> ((mtime_ns, size), manifest)
        self._recording: dict[tuple[str, int], tuple[str, float]] = {}  # (host, pid) -> (session id, monotonic)
        self._readers = threading.BoundedSemaphore(MAX_READERS)
        self._requesters: dict[str, float] = {}
        bus.subscribe(robo_bus.session_key("state"), self._on_state, pb.SessionState)
        bus.serve(robo_bus.lab_key(labsessions.REQUEST), self.handle, pb.LabSessionsRequest)

    # what the logger is writing now
    def _on_state(self, _key: str, m: pb.SessionState) -> None:
        if not m.sessions_dir or (m.host and m.host != self.host):
            return
        try:
            same = Path(m.sessions_dir).resolve() == self.dir.resolve()
        except OSError:
            same = False
        if same:
            with self._lock:
                self._recording[(m.host, m.pid)] = (m.session_id if m.recording else "", time.monotonic())

    def recording_ids(self) -> set[str]:
        now = time.monotonic()
        with self._lock:
            return {sid for sid, at in self._recording.values() if sid and now - at <= STATE_FRESH_S}

    # the sessions directory
    def _session_dir(self, session_id: str) -> Path:
        if not SESSION_ID.fullmatch(session_id or ""):
            raise LookupError(f"no session {session_id!r}")
        d = self.dir / session_id
        if not (d / "bus.mcap").is_file() or d.is_symlink():
            raise LookupError(f"no session {session_id!r}")
        return d

    def _manifest(self, d: Path) -> dict:
        p = d / "manifest.json"
        try:
            st = p.stat()
        except OSError:
            return {}
        key = (st.st_mtime_ns, st.st_size)
        with self._lock:
            hit = self._manifests.get(d.name)
        if hit and hit[0] == key:
            return hit[1]
        try:
            m = json.loads(p.read_text())
            if not isinstance(m, dict):
                m = {}
        except (OSError, ValueError):
            m = {}
        with self._lock:
            self._manifests[d.name] = (key, m)
        return m

    def files(self, d: Path) -> list[pb.LabSessionFile]:
        """The session's regular files, under its directory only (symbolic links are not followed)."""
        out = []
        for root, dirs, names in os.walk(d):
            dirs[:] = sorted(x for x in dirs if not x.startswith(".") and not os.path.islink(os.path.join(root, x)))
            for n in sorted(names):
                full = os.path.join(root, n)
                rel = os.path.relpath(full, d).replace(os.sep, "/")
                if not _listed(rel):
                    continue
                try:
                    st = os.lstat(full)
                except OSError:
                    continue
                if not os.path.isfile(full) or os.path.islink(full):
                    continue
                out.append(pb.LabSessionFile(path=rel, size=st.st_size, mtime_ns=st.st_mtime_ns,
                                             video=rel.startswith("video/")))
        return out

    def entry(self, d: Path, files: list[pb.LabSessionFile], recording: set[str]) -> pb.LabSession:
        m = self._manifest(d)
        robots = m.get("robots") if isinstance(m.get("robots"), dict) else {}
        cams = []
        for v in m.get("video") or []:
            if isinstance(v, dict) and v.get("robot") and v.get("camera"):
                cams.append(f"{v['robot']}/{v['camera']}")

        def num(k: str) -> int:
            try:
                return max(0, int(m.get(k) or 0))
            except (TypeError, ValueError):
                return 0

        return pb.LabSession(id=d.name, start_ns=num("start_ns"), end_ns=num("end_ns"), robots=sorted(robots),
                             messages=num("messages"), label=str(m.get("label") or ""),
                             finalized=bool(m.get("finalized")), recording=d.name in recording,
                             bytes=sum(f.size for f in files), video_bytes=sum(f.size for f in files if f.video),
                             cameras=list(dict.fromkeys(cams)), namespace=str(m.get("namespace") or ""))

    def list(self, robot: str = "") -> list[pb.LabSession]:
        recording = self.recording_ids()
        out = []
        try:
            subs = list(self.dir.iterdir())
        except OSError:
            subs = []
        for d in subs:
            try:
                d = self._session_dir(d.name)
            except LookupError:
                continue
            e = self.entry(d, self.files(d), recording)
            if robot and robot not in e.robots:
                continue
            out.append(e)
        out.sort(key=lambda e: (e.start_ns, e.id), reverse=True)
        return out

    def _file(self, d: Path, rel: str) -> Path:
        parts = rel.split("/")
        if not rel or rel.startswith("/") or any(p in ("", ".", "..") for p in parts) or not _listed(rel):
            raise LookupError(f"no file {rel!r} in session {d.name}")
        p = d.joinpath(*parts)
        try:
            real = p.resolve(strict=True)
        except OSError:
            raise LookupError(f"no file {rel!r} in session {d.name}") from None
        if not real.is_relative_to(d.resolve()) or p.is_symlink() or not real.is_file():
            raise LookupError(f"no file {rel!r} in session {d.name}")
        return p

    def read(self, d: Path, rel: str, offset: int, length: int) -> tuple[bytes, int]:
        p = self._file(d, rel)
        length = min(max(0, length) or labsessions.CHUNK, labsessions.CHUNK)
        with self._readers, open(p, "rb") as f:
            size = os.fstat(f.fileno()).st_size
            if offset > size:
                raise ValueError(f"{rel}: offset {offset} is past its end ({size} bytes)")
            f.seek(offset)
            return f.read(length), size

    # the query
    def handle(self, req: pb.LabSessionsRequest) -> pb.LabSessionsReply:
        rep = pb.LabSessionsReply(ok=True, host=self.host, sessions_dir=str(self.dir))
        try:
            if req.action == pb.LabSessionsRequest.LIST:
                rep.sessions.extend(self.list(req.robot))
            elif req.action == pb.LabSessionsRequest.FILES:
                d = self._session_dir(req.session_id)
                files = self.files(d)
                rep.sessions.append(self.entry(d, files, self.recording_ids()))
                rep.files.extend(files)
                self._note(req)
            elif req.action == pb.LabSessionsRequest.READ:
                d = self._session_dir(req.session_id)
                data, size = self.read(d, req.path, req.offset, req.length)
                rep.data, rep.offset, rep.size, rep.crc32 = data, req.offset, size, zlib.crc32(data)
            else:
                raise ValueError(f"unknown action {req.action}")
        except (LookupError, ValueError, OSError) as exc:
            return pb.LabSessionsReply(ok=False, error=str(exc), host=self.host, sessions_dir=str(self.dir))
        return rep

    def _note(self, req: pb.LabSessionsRequest) -> None:
        """Log who fetches what, once a minute per requester and session (a fetch starts with FILES)."""
        k = f"{req.requester or '?'} {req.session_id}"
        now = time.monotonic()
        with self._lock:
            if now - self._requesters.get(k, -1e9) < 60:
                return
            self._requesters[k] = now
        log(f"{req.requester or 'someone'} fetches {req.session_id}")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.labsessions.service", description=__doc__.splitlines()[0])
    ap.add_argument("--dir", default=None, help="the sessions directory to serve (default ~/lab-sessions/<ns>)")
    args = ap.parse_args(argv)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    bus = robo_bus.Bus()
    svc = Service(bus, args.dir or default_dir())
    log(f"ns={robo_bus.namespace()} serving {svc.dir} on {robo_bus.lab_key(labsessions.REQUEST)}")
    stop.wait()
    bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
