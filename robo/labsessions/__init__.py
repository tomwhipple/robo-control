"""The lab server's sessions on another machine: the client side (docs/interfaces.md §8).

The lab server's session service (`python -m robo.labsessions.service`, the unit `robo-sessions@robo`) serves
the sessions the logger service records there. This module lists them and fetches one into a local cache on
demand, over the lab bus of the environment (ROBO_NS, ROBO_ZENOH_*) or a given robo.bus.Bus:

    with labsessions.Client() as lab:
        sessions = lab.list(robot="rover")                  # [RemoteSession], newest first; NoService when none
        path = lab.fetch(sessions[0].id, progress=print)    # manifest + bus.mcap into the cache: a session dir
        path = lab.fetch(sessions[0].id, video=True)        # and its video files, later, when wanted

The fetched directory is an ordinary session: `python -m robo.logger.to_rerun --session <path>` opens it (a
session fetched without its video opens without camera views). A fetch copies only what the cache lacks, so
fetching again is cheap and brings a still-recording session up to date. The CLI is
`python -m robo.labsessions list|fetch ID|open ID`.
"""
from __future__ import annotations

import collections
import errno
import json
import os
import threading
import time
import zlib
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Iterable

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo.labsim import default_requester

REQUEST = "sessions/request"   # <ns>/lab/sessions/request: a LabSessionsRequest query, one LabSessionsReply
CHUNK = 1 << 20                # a READ carries at most 1 MiB
WINDOW = 4                     # READs in flight at once, so a link's round trip does not set the rate
DEFAULT_WAIT_S = 4.0           # to scout and link to the lab server, then hear the service answer
REQUEST_TIMEOUT_S = 10.0       # one LIST or FILES
READ_TIMEOUT_S = 10.0          # one READ
READ_TRIES = 3                 # a READ that goes unanswered or arrives corrupt is asked again this often
NO_ROUTE_RETRY_S = 0.25
PARTIAL = ".part"              # a file being fetched: its bytes so far, in order, kept for the next fetch
FETCHED = ".fetch.json"        # in a cached session: the entry and the files of its last fetch
LOCK = ".fetch.lock"


class LabSessionsError(RuntimeError):
    """The service refused or failed a request, or a fetch failed; the message is for the operator."""


class NoService(LabSessionsError):
    """No lab session service answered on this bus."""


class FetchCancelled(LabSessionsError):
    """The caller's cancel event was set; what was fetched so far is kept for the next fetch."""


def human_size(n: int) -> str:
    """Bytes for an operator: 512 B, 12.3 MB, 4.1 GB (powers of 1000)."""
    x = float(n)
    for unit in ("B", "KB", "MB", "GB"):
        if x < 1000 or unit == "GB":
            return f"{x:.0f} {unit}" if unit == "B" else f"{x:.1f} {unit}"
        x /= 1000
    return str(n)


def default_cache_dir() -> Path:
    """Where fetched sessions go: $ROBO_LAB_SESSIONS_CACHE, else ~/robo-sessions/lab (beside the local sessions,
    which never collide: a session is a directory holding a bus.mcap, and this one holds namespaces)."""
    env = os.environ.get("ROBO_LAB_SESSIONS_CACHE")
    return Path(env).expanduser() if env else Path.home() / "robo-sessions" / "lab"


@dataclass
class RemoteSession:
    """One session of the service's index. Shaped like robo.logger.reader.SessionInfo (session_id, start_ns,
    end_ns, robots, messages, label, finalized, duration_s; path = the local copy or None), plus what only the
    lab server knows."""
    id: str
    start_ns: int = 0
    end_ns: int = 0
    robots: list[str] = field(default_factory=list)
    messages: int = 0
    label: str = ""
    finalized: bool = False
    recording: bool = False      # the logger writes it now: its files grow, a later fetch brings more
    bytes: int = 0               # every file, video included
    video_bytes: int = 0
    cameras: list[str] = field(default_factory=list)   # "<robot>/<camera>" with video
    namespace: str = ""
    host: str = ""               # the lab server
    path: Path | None = None     # the cached copy, when its bus.mcap is here (it may be older than the remote)

    @property
    def session_id(self) -> str:
        return self.id

    @property
    def has_video(self) -> bool:
        return self.video_bytes > 0

    @property
    def duration_s(self) -> float:
        return max(0.0, (self.end_ns - self.start_ns) / 1e9)

    @classmethod
    def from_pb(cls, m: pb.LabSession, host: str = "", path: Path | None = None) -> "RemoteSession":
        return cls(id=m.id, start_ns=m.start_ns, end_ns=m.end_ns, robots=list(m.robots), messages=m.messages,
                   label=m.label, finalized=m.finalized, recording=m.recording, bytes=m.bytes,
                   video_bytes=m.video_bytes, cameras=list(m.cameras), namespace=m.namespace, host=host, path=path)

    def as_dict(self) -> dict:
        d = {k: v for k, v in self.__dict__.items()}
        d["path"] = str(self.path) if self.path else None
        return d


@dataclass
class Progress:
    """What a fetch has done: bytes of the session's wanted files (those already cached count as done)."""
    session_id: str
    done: int
    total: int
    file: str = ""               # the file being fetched, relative to the session directory
    finished: bool = False

    @property
    def fraction(self) -> float:
        return 1.0 if self.total <= 0 else min(1.0, self.done / self.total)


class Client:
    """Requests to the session service over a bus session on the lab namespace.

    `bus` defaults to a new robo.bus.Bus() with the environment's settings, closed with the client. Every call
    blocks (a fetch for as long as the copy takes): a window calls it from a worker thread."""

    def __init__(self, bus: robo_bus.Bus | None = None, cache_dir: str | Path | None = None,
                 requester: str | None = None) -> None:
        self._own = bus is None
        self.bus = bus or robo_bus.Bus()
        self.cache_dir = Path(cache_dir).expanduser() if cache_dir else default_cache_dir()
        self.requester = requester or default_requester()
        self.host = ""           # the service's, once it answered
        self.sessions_dir = ""

    # requests
    def _ask(self, req: pb.LabSessionsRequest, wait_s: float, timeout_s: float = REQUEST_TIMEOUT_S
             ) -> pb.LabSessionsReply:
        """One request, asked again until the service answers or wait_s passed: a query nobody serves comes back
        at once, which is what it does before this session has linked to the lab server."""
        req.requester = req.requester or self.requester
        key = robo_bus.lab_key(REQUEST)
        deadline = time.monotonic() + wait_s
        while True:
            t0 = time.monotonic()
            reply = self.bus.request(key, req, pb.LabSessionsReply, timeout_s)
            if reply is not None:
                break
            if time.monotonic() - t0 >= timeout_s * 0.9:
                raise LabSessionsError(f"the lab session service did not answer within {timeout_s:g} s")
            if time.monotonic() >= deadline:
                raise NoService(f"no lab session service on namespace {robo_bus.namespace()}")
            time.sleep(NO_ROUTE_RETRY_S)
        self.host, self.sessions_dir = reply.host, reply.sessions_dir
        if not reply.ok:
            raise LabSessionsError(reply.error or "refused")
        return reply

    def list(self, robot: str | None = None, wait_s: float = DEFAULT_WAIT_S) -> list[RemoteSession]:
        """The service's sessions, newest first; `robot` keeps those that recorded it. Raises NoService when no
        service answered within wait_s."""
        reply = self._ask(pb.LabSessionsRequest(action=pb.LabSessionsRequest.LIST, robot=robot or ""), wait_s)
        return [RemoteSession.from_pb(s, reply.host, self.cached(s.id)) for s in reply.sessions]

    # the cache
    def cache_path(self, session_id: str) -> Path:
        """Where a session of this namespace is (or would be) cached."""
        if not session_id or "/" in session_id or session_id.startswith("."):
            raise LabSessionsError(f"not a session id: {session_id!r}")
        return self.cache_dir / robo_bus.namespace() / session_id

    def cached(self, session_id: str) -> Path | None:
        """The cached copy of a session when its bus.mcap is here, else None."""
        try:
            p = self.cache_path(session_id)
        except LabSessionsError:
            return None
        return p if (p / "bus.mcap").is_file() else None

    # the fetch
    def fetch(self, session_id: str, video: bool | Iterable[str] = False,
              progress: Callable[[Progress], None] | None = None, cancel: threading.Event | None = None,
              wait_s: float = DEFAULT_WAIT_S) -> Path:
        """Copy a session into the cache and return its directory, an ordinary session directory.

        Fetched: manifest.json, bus.mcap and every other file outside video/; with `video` True every video file
        too, or with a list of cameras ("lab/emeet" or "lab-emeet") only theirs. Only what the cache lacks is
        copied: a file whose size matches is kept, one that grew (a recording session) is extended, and a file
        cut off by a failed or cancelled fetch resumes where it stopped. Each piece is checked (CRC-32) and asked
        again when it arrives corrupt or not at all. bus.mcap is put in place after the other files, so a
        session directory holding one has its manifest. `progress(Progress)` is called from this thread after
        each piece. Raises NoService, LabSessionsError, or FetchCancelled when `cancel` was set."""
        reply = self._ask(pb.LabSessionsRequest(action=pb.LabSessionsRequest.FILES, session_id=session_id), wait_s)
        host = reply.host
        files = [f for f in reply.files if _wanted(f, video)]
        files.sort(key=lambda f: (f.path == "bus.mcap", f.video, f.path))   # bus.mcap after the rest of the session
        dest = self.cache_path(session_id)
        dest.mkdir(parents=True, exist_ok=True)
        with _Lock(dest / LOCK, cancel):
            plan = [(f, _start_at(dest, f)) for f in files]
            state = Progress(session_id, sum(f.size if start is None else start for f, start in plan),
                             sum(f.size for f in files))
            if progress:
                progress(state)
            for f, start in plan:
                if start is None:   # already here
                    continue
                state.file = f.path
                self._fetch_file(host, session_id, f, dest, start, state, progress, cancel)
            meta = {"host": host, "sessions_dir": reply.sessions_dir, "namespace": robo_bus.namespace(),
                    "fetched_ns": time.time_ns(),
                    "session": RemoteSession.from_pb(reply.sessions[0], host).as_dict() if reply.sessions else {},
                    "files": [{"path": f.path, "size": f.size, "mtime_ns": f.mtime_ns, "video": f.video}
                              for f in reply.files]}
            _write_atomic(dest / FETCHED, json.dumps(meta, indent=2).encode())
        state.file, state.finished = "", True
        if progress:
            progress(state)
        return dest

    def _fetch_file(self, host: str, session_id: str, f: pb.LabSessionFile, dest: Path, start: int,
                    state: Progress, progress: Callable[[Progress], None] | None,
                    cancel: threading.Event | None) -> None:
        local = dest / f.path
        part = local.with_name(local.name + PARTIAL)
        local.parent.mkdir(parents=True, exist_ok=True)
        ex = ThreadPoolExecutor(WINDOW, thread_name_prefix="labsessions-read")
        try:
            with open(part, "r+b" if part.exists() else "wb") as out:
                out.truncate(start)
                out.seek(start)
                pending: collections.deque = collections.deque()
                nxt = start
                while nxt < f.size or pending:
                    while nxt < f.size and len(pending) < WINDOW:
                        n = min(CHUNK, f.size - nxt)
                        pending.append(ex.submit(self._read, host, session_id, f, nxt, n))
                        nxt += n
                    data = pending.popleft().result()
                    out.write(data)              # in order: the part file is always a prefix of the remote file
                    state.done += len(data)
                    if progress:
                        progress(state)
                    if cancel is not None and cancel.is_set():
                        out.flush()
                        raise FetchCancelled(f"fetch of {session_id} cancelled; {state.done} of {state.total} bytes here")
            os.replace(part, local)
        finally:
            ex.shutdown(wait=False, cancel_futures=True)

    def _read(self, host: str, session_id: str, f: pb.LabSessionFile, offset: int, n: int) -> bytes:
        req = pb.LabSessionsRequest(action=pb.LabSessionsRequest.READ, session_id=session_id, path=f.path,
                                    offset=offset, length=n, requester=self.requester)
        key = robo_bus.lab_key(REQUEST)
        why = ""
        for _ in range(READ_TRIES):
            rep = self.bus.request(key, req, pb.LabSessionsReply, READ_TIMEOUT_S)
            if rep is None:
                why = "no answer"
                time.sleep(NO_ROUTE_RETRY_S)
                continue
            if rep.host != host:
                raise LabSessionsError(f"{f.path}: answered by {rep.host!r}, not {host!r} (two session services "
                                       f"on namespace {robo_bus.namespace()}?)")
            if not rep.ok:
                raise LabSessionsError(f"{session_id}/{f.path}: {rep.error}")
            if rep.offset != offset or zlib.crc32(rep.data) != rep.crc32:
                why = "a corrupt piece"
                continue
            if len(rep.data) != n:
                raise LabSessionsError(f"{session_id}/{f.path} is shorter than listed ({rep.size} < {f.size} bytes)")
            return rep.data
        raise LabSessionsError(f"{session_id}/{f.path} at byte {offset}: {why}, {READ_TRIES} times")

    def close(self) -> None:
        if self._own:
            self.bus.close()

    def __enter__(self) -> "Client":
        return self

    def __exit__(self, *exc) -> None:
        self.close()


def _wanted(f: pb.LabSessionFile, video: bool | Iterable[str]) -> bool:
    if not f.video:
        return True
    if isinstance(video, bool):
        return video
    name = f.path.rsplit("/", 1)[-1]
    return any(name.startswith(c.replace("/", "-") + "-") for c in video)


def _start_at(dest: Path, f: pb.LabSessionFile) -> int | None:
    """Where to start copying f, or None when the cache has it. Every file of a session but its manifest only
    grows (the logger appends to bus.mcap, a camera to its files), so a shorter copy is a prefix of it. The
    manifest is rewritten in place every 2 s while recording: it is copied whole unless unchanged."""
    local = dest / f.path
    part = local.with_name(local.name + PARTIAL)
    if f.path == "manifest.json":
        try:
            old = json.loads((dest / FETCHED).read_text())
            seen = {x["path"]: (x["size"], x["mtime_ns"]) for x in old.get("files", [])}
        except (OSError, ValueError, KeyError, TypeError):
            seen = {}
        if local.is_file() and seen.get(f.path) == (f.size, f.mtime_ns) and local.stat().st_size == f.size:
            return None
        part.unlink(missing_ok=True)
        return 0
    if local.is_file():
        size = local.stat().st_size
        if size == f.size:
            return None
        if size < f.size:   # it grew: extend the copy
            os.replace(local, part)
            return size
        local.unlink()
    if part.is_file():
        size = part.stat().st_size
        if size <= f.size:
            return size
        part.unlink()
    return 0


def _write_atomic(path: Path, data: bytes) -> None:
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_bytes(data)
    os.replace(tmp, path)


class _Lock:
    """One fetch of a session at a time, across processes (fcntl.flock on a file in its cache directory)."""

    def __init__(self, path: Path, cancel: threading.Event | None) -> None:
        self.path, self.cancel, self.fd = path, cancel, -1

    def __enter__(self) -> "_Lock":
        import fcntl
        self.fd = os.open(self.path, os.O_CREAT | os.O_RDWR, 0o644)
        while True:
            try:
                fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return self
            except OSError as exc:
                if exc.errno not in (errno.EAGAIN, errno.EACCES, errno.EWOULDBLOCK):
                    raise
            if self.cancel is not None and self.cancel.is_set():
                os.close(self.fd)
                raise FetchCancelled("cancelled while another fetch of this session ran")
            time.sleep(0.1)

    def __exit__(self, *exc) -> None:
        os.close(self.fd)   # releases the lock
