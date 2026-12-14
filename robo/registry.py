"""What runs on this machine, so the New Connection dialog can list it (docs/interfaces.md §1).

Two kinds of record, one JSON file per process in the settings directory (ROBO_CONFIG_DIR, default
~/.config/robo-control):

- `sims/<pid>.json`: a simulated stack the launcher started (`python -m robo.launch --sim`), written once
  its bus endpoint is open and removed when the launcher exits.
- `consoles/<pid>.json`: an open console window, written when the window shows and removed when it closes.

Files are written atomically. A reader deletes a record whose process is gone, and a simulator record whose
endpoint refuses connections: a launcher that was killed cannot remove its own. An endpoint that does not
answer in time is skipped, not deleted (a busy adapter is not a dead one). No Qt, no bus.
"""
from __future__ import annotations

import json
import os
import socket
import uuid
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path
from typing import Callable, TypeVar

from robo.console.settings import config_dir
from robo.endpoints import _listen_host_port

SIMS = "sims"
CONSOLES = "consoles"


@dataclass
class SimRecord:
    robot_id: str
    name: str
    namespace: str
    endpoint: str          # the adapter's loopback bus endpoint
    pid: int               # the launcher's
    run_dir: str
    started: float         # time.time()
    description: str       # the robot.json the stack was started from
    no_render: bool = False   # started without rendering (`--extra twin=--no-render`): the twin makes no camera pictures
    # the recipe's optional processes left out because they are not built on this machine: {name: why} (robo/launch.py)
    left_out: dict[str, str] = field(default_factory=dict)
    path: Path | None = field(default=None, compare=False, repr=False)


@dataclass
class ConsoleRecord:
    pid: int
    ppid: int              # the launcher's pid, for the console a launcher started
    robot_id: str
    namespace: str
    connect: list[str]     # ROBO_ZENOH_CONNECT of its bus session; [] = multicast scouting
    scouting: bool
    started: float
    # From the robot's Info, once it has answered.
    hostname: str = ""
    endpoints: list[str] = field(default_factory=list)
    simulated: bool = False
    attached: bool = False  # Info and State are arriving
    path: Path | None = field(default=None, compare=False, repr=False)


R = TypeVar("R", SimRecord, ConsoleRecord)


def directory(kind: str, base: Path | None = None) -> Path:
    return (base or config_dir()) / kind


def write(kind: str, record: SimRecord | ConsoleRecord, base: Path | None = None) -> Path:
    """Write (or replace) the record of process `record.pid`; returns its path."""
    d = directory(kind, base)
    d.mkdir(parents=True, exist_ok=True)
    path = d / f"{record.pid}.json"
    data = {k: v for k, v in asdict(record).items() if k != "path"}
    tmp = d / f".{record.pid}-{uuid.uuid4().hex[:8]}.tmp"
    tmp.write_text(json.dumps(data, indent=1, sort_keys=True))
    os.replace(tmp, path)
    record.path = path
    return path


def remove(path: Path | None) -> None:
    if path is not None:
        try:
            path.unlink()
        except OSError:
            pass


def read(kind: str, cls: type[R], base: Path | None = None) -> list[R]:
    """Every record of a kind as written, live or not (unreadable files are skipped)."""
    out: list[R] = []
    names = {f.name for f in fields(cls)} - {"path"}
    try:
        paths = sorted(directory(kind, base).glob("*.json"))
    except OSError:
        return out
    for p in paths:
        try:
            data = json.loads(p.read_text())
            rec = cls(**{k: v for k, v in data.items() if k in names})
        except (OSError, ValueError, TypeError):
            continue
        rec.path = p
        out.append(rec)
    return out


def pid_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    except OSError:
        return False
    return True


def listening(endpoint: str, timeout_s: float = 0.3) -> bool | None:
    """True when something accepts TCP connections at a tcp/host:port endpoint, False when nothing listens
    there (refused, or not a TCP endpoint), None when it did not answer within timeout_s."""
    parts = _listen_host_port(endpoint)
    if not parts or parts[0] != "tcp":
        return False
    try:
        with socket.create_connection((parts[1], int(parts[2])), timeout=timeout_s):
            return True
    except (socket.timeout, TimeoutError):
        return None
    except OSError:
        return False


def running_sims(base: Path | None = None, *, alive: Callable[[int], bool] = pid_alive,
                 answering: Callable[[str], bool | None] = listening) -> list[SimRecord]:
    """The simulators that are running: their launcher is alive and their endpoint answers. Stale records
    are deleted; one whose endpoint did not answer in time is left out but kept."""
    out = []
    for rec in read(SIMS, SimRecord, base):
        state = answering(rec.endpoint) if alive(rec.pid) else False
        if state:
            out.append(rec)
        elif state is False:
            remove(rec.path)
    return out


def open_consoles(base: Path | None = None, *, alive: Callable[[int], bool] = pid_alive) -> list[ConsoleRecord]:
    """The console windows that are open. Records of exited consoles are deleted."""
    out = []
    for rec in read(CONSOLES, ConsoleRecord, base):
        if alive(rec.pid):
            out.append(rec)
        else:
            remove(rec.path)
    return out
