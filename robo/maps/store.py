"""The archive on disk: `<root>/<robot>/<map_id>/` holds the map's snapshots, `<root>/<robot>/sessions.jsonl` its runs.

    <root>/<robot>/sessions.jsonl           one JSON line per run, appended (the session index)
    <root>/<robot>/_state.json              the run the service had open when it stopped (see archiver.py)
    <root>/<robot>/<map_id>/map.json        what is known of the map as a whole (name, began at home, ...)
    <root>/<robot>/<map_id>/snap-0007.json  a snapshot: its metadata, stations, edges, objects, off-limits, home
    <root>/<robot>/<map_id>/snap-0007.npz   its cells, one array per layer
    <root>/<robot>/<map_id>/snap-0007.png   its picture (run-end, new-map, load, shutdown and imported snapshots)
    <root>/<robot>/<map_id>/keyframes.jsonl the map's `Keyframe` messages, one JSON line each, appended (the first of an id counts)
    <root>/<robot>/<map_id>/.snap.lock      locked while a snapshot is written (empty)

Every file is written to a temporary name and renamed into place, and a snapshot exists once its `.json` does (the
cells and the picture are written first), so a crash leaves either the whole snapshot or none of it. Names that reach
a path are plain (`valid_name`); nothing here takes a path from a message or a request.
"""
from __future__ import annotations

import fcntl
import io
import json
import os
import re
import sys
import threading
import time
from pathlib import Path
from typing import Any, Iterator

import numpy as np

from robo.maps.grid import Layer

DEFAULT_ROOT = Path.home() / "rover-data" / "map-archive"
NAME_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}")
SNAP_RE = re.compile(r"snap-([0-9]{4,6})\.json")
KEEP_KINDS = ("run_end", "new_map", "load", "shutdown", "imported")   # never thinned
KEYFRAMES = "keyframes.jsonl"
SNAP_LOCK = ".snap.lock"        # flock'd while a snapshot's number is chosen and its files written (write_snapshot)
KEEP_RECENT = {"interval": 8,   # the newest interval snapshots of a map are all kept ...
               "saved": 5}      # (and the newest saves: the rover keeps its newest 5 saved revisions, saving up to every 30 s)
THIN_BUCKET_S = 3600            # ... of the older ones one an hour


def log(text: str) -> None:
    print(f"maps: {text}", file=sys.stderr, flush=True)


def valid_name(name: str) -> bool:
    return bool(NAME_RE.fullmatch(name))


def utc(ns: int) -> str:
    t = ns / 1e9
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t)) + f".{int(ns // 1_000_000 % 1000):03d}Z"


def write_atomic(path: Path, data: bytes) -> None:
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def write_json(path: Path, obj: Any) -> None:
    write_atomic(path, (json.dumps(obj, indent=1, sort_keys=True) + "\n").encode())


def read_json(path: Path) -> Any:
    return json.loads(path.read_text())


def encode_layers(layers: dict[str, Layer]) -> tuple[bytes, dict]:
    """(the npz bytes, the `layers` entry of a snapshot's metadata)."""
    buf = io.BytesIO()
    np.savez_compressed(buf, **{k: v.arr for k, v in layers.items()})
    info = {k: {"x0": v.x0, "y0": v.y0, "shape": list(v.arr.shape), **v.spec} for k, v in layers.items()}
    return buf.getvalue(), info


def decode_layers(npz_path: Path, info: dict) -> dict[str, Layer]:
    out: dict[str, Layer] = {}
    with np.load(npz_path, allow_pickle=False) as z:
        for name, d in info.items():
            if name not in z.files:
                continue
            spec = {k: v for k, v in d.items() if k not in ("x0", "y0", "shape")}
            out[name] = Layer(np.array(z[name]), int(d["x0"]), int(d["y0"]), spec)
    return out


class Archive:
    def __init__(self, root: Path = DEFAULT_ROOT) -> None:
        self.root = Path(root).expanduser()
        self._lock = threading.RLock()

    # ---- paths ----
    def robot_dir(self, robot: str) -> Path:
        assert valid_name(robot), robot
        return self.root / robot

    def map_dir(self, robot: str, map_id: str) -> Path:
        assert valid_name(map_id), map_id
        return self.robot_dir(robot) / map_id

    def snap_path(self, robot: str, map_id: str, seq: int, ext: str) -> Path:
        return self.map_dir(robot, map_id) / f"snap-{seq:04d}.{ext}"

    # ---- listing ----
    def robots(self) -> list[str]:
        if not self.root.is_dir():
            return []
        return sorted(p.name for p in self.root.iterdir() if p.is_dir() and valid_name(p.name))

    def maps(self, robot: str) -> list[str]:
        d = self.robot_dir(robot)
        if not d.is_dir():
            return []
        return sorted(p.name for p in d.iterdir() if p.is_dir() and valid_name(p.name))

    def seqs(self, robot: str, map_id: str) -> list[int]:
        d = self.map_dir(robot, map_id)
        if not d.is_dir():
            return []
        out = []
        for p in d.iterdir():
            m = SNAP_RE.fullmatch(p.name)
            if m:
                out.append(int(m.group(1)))
        return sorted(out)

    # ---- map.json ----
    def map_meta(self, robot: str, map_id: str) -> dict:
        try:
            return read_json(self.map_dir(robot, map_id) / "map.json")
        except (OSError, ValueError):
            return {}

    def update_map_meta(self, robot: str, map_id: str, **fields: Any) -> dict:
        with self._lock:
            d = self.map_dir(robot, map_id)
            d.mkdir(parents=True, exist_ok=True)
            meta = self.map_meta(robot, map_id)
            meta.update({"robot": robot, "map_id": map_id})
            changed = False
            for k, v in fields.items():
                if meta.get(k) != v:
                    meta[k] = v
                    changed = True
            if changed or not (d / "map.json").exists():
                write_json(d / "map.json", meta)
            return meta

    # ---- snapshots ----
    def next_seq(self, robot: str, map_id: str) -> int:
        seqs = self.seqs(robot, map_id)
        return (seqs[-1] + 1) if seqs else 1

    def write_snapshot(self, robot: str, map_id: str, meta: dict, layers: dict[str, Layer],
                       png: bytes | None = None) -> int:
        """Write a snapshot, the next sequence number of the map; `meta` is completed with `seq` and `layers`.
        The number is chosen and the files written under a lock on the map's SNAP_LOCK file as well as the in-process
        one, so another process writing the same map (the service and an import) never takes the same number or
        shares a `.tmp` file."""
        with self._lock:
            d = self.map_dir(robot, map_id)
            d.mkdir(parents=True, exist_ok=True)
            with open(d / SNAP_LOCK, "a+b") as lockf:
                fcntl.flock(lockf.fileno(), fcntl.LOCK_EX)     # released when the file closes
                return self._write_snapshot_locked(robot, map_id, meta, layers, png)

    def _write_snapshot_locked(self, robot: str, map_id: str, meta: dict, layers: dict[str, Layer],
                               png: bytes | None) -> int:
        seqs = self.seqs(robot, map_id)
        seq = (seqs[-1] + 1) if seqs else 1
        npz, info = encode_layers(layers)
        write_atomic(self.snap_path(robot, map_id, seq, "npz"), npz)
        if png:
            write_atomic(self.snap_path(robot, map_id, seq, "png"), png)
        write_json(self.snap_path(robot, map_id, seq, "json"),
                   {**meta, "seq": seq, "robot": robot, "map_id": map_id, "layers": info, "png": bool(png)})
        return seq

    def snapshot_meta(self, robot: str, map_id: str, seq: int) -> dict:
        return read_json(self.snap_path(robot, map_id, seq, "json"))

    def snapshots(self, robot: str, map_id: str) -> list[dict]:
        out = []
        for s in self.seqs(robot, map_id):
            try:
                out.append(self.snapshot_meta(robot, map_id, s))
            except (OSError, ValueError):
                continue
        return out

    def read_snapshot(self, robot: str, map_id: str, seq: int) -> tuple[dict, dict[str, Layer]]:
        meta = self.snapshot_meta(robot, map_id, seq)
        return meta, decode_layers(self.snap_path(robot, map_id, seq, "npz"), meta.get("layers", {}))

    def latest_seq(self, robot: str, map_id: str, kinds: tuple[str, ...] | None = None) -> int | None:
        """The newest snapshot by the time it shows (a merge replay writes earlier ones after later ones, so the
        sequence number alone is not the order); an imported one yields to a bus one made at or after its time. A
        snapshot of one saved revision (`revision_only`: `import --revisions` wrote it for a tool that asks for that
        revision) is never the newest while the map has any other."""
        best = None
        for m in self.snapshots(robot, map_id):
            if kinds is None or m.get("kind") in kinds:
                key = (not m.get("revision_only"), m.get("time_ns", 0), not m.get("imported"), int(m["seq"]))
                if best is None or key > best[0]:
                    best = (key, int(m["seq"]))
        return best[1] if best else None

    def thin(self, robot: str, map_id: str, kind: str = "interval") -> list[int]:
        """Drop old snapshots of a kind that is thinned (`interval`, `saved`): the newest KEEP_RECENT[kind] by time stay,
        of the older ones the first of each hour. Every other kind stays for good. Returns the sequence numbers removed."""
        keep = KEEP_RECENT[kind]
        with self._lock:
            ivals = sorted((m for m in self.snapshots(robot, map_id) if m.get("kind") == kind),
                           key=lambda m: (m.get("time_ns", 0), int(m["seq"])))
            old = ivals[:-keep] if len(ivals) > keep else []
            seen: set[int] = set()
            gone = []
            for m in old:
                bucket = int(m.get("time_ns", 0) // 1_000_000_000 // THIN_BUCKET_S)
                if bucket not in seen:
                    seen.add(bucket)
                    continue
                gone.append(int(m["seq"]))
            for s in gone:
                for ext in ("json", "npz", "png"):        # the .json first: the snapshot is gone once it goes
                    self.snap_path(robot, map_id, s, ext).unlink(missing_ok=True)
            return gone

    def clean_orphans(self, older_than_s: float = 120.0) -> None:
        """Remove `.tmp` files and cells or pictures whose metadata never got written (a crash mid-snapshot)."""
        now = time.time()
        for robot in self.robots():
            for map_id in self.maps(robot):
                d = self.map_dir(robot, map_id)
                have = set(self.seqs(robot, map_id))
                for p in list(d.iterdir()):
                    try:
                        if now - p.stat().st_mtime < older_than_s:
                            continue
                        m = re.fullmatch(r"snap-([0-9]{4,6})\.(npz|png)", p.name)
                        if p.name.endswith(".tmp") or (m and int(m.group(1)) not in have):
                            p.unlink()
                    except OSError:
                        continue

    # ---- the session index ----
    def append_run(self, robot: str, line: dict) -> None:
        with self._lock:
            d = self.robot_dir(robot)
            d.mkdir(parents=True, exist_ok=True)
            data = (json.dumps(line, sort_keys=True) + "\n").encode()
            fd = os.open(d / "sessions.jsonl", os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o644)
            try:
                os.write(fd, data)
                os.fsync(fd)
            finally:
                os.close(fd)

    def runs(self, robot: str | None = None, map_id: str | None = None) -> list[dict]:
        out: list[dict] = []
        for rid in ([robot] if robot else self.robots()):
            try:
                text = (self.robot_dir(rid) / "sessions.jsonl").read_text()
            except OSError:
                continue
            for ln in text.split("\n"):
                if not ln.strip():
                    continue
                try:
                    d = json.loads(ln)
                except ValueError:
                    continue                        # a line cut off by a crash
                if map_id is None or d.get("map_id") == map_id:
                    out.append(d)
        out.sort(key=lambda d: (d.get("start_ns", 0), d.get("robot", ""), d.get("map_id", "")))
        return out

    def renumber_runs(self, robot: str) -> int:
        """Put the robot's index in time order and number each map's runs 1..n by start (imported lines have no
        number); the `run` of the snapshots the lines name follows. The index is replaced atomically, and not at all if
        a service appended to it while this ran (returns -1). Returns the number of lines whose number changed."""
        with self._lock:
            path = self.robot_dir(robot) / "sessions.jsonl"
            if not path.exists():
                return 0
            raw = path.read_bytes()
            lines = []
            for ln in raw.decode().split("\n"):
                try:
                    lines.append(json.loads(ln))
                except ValueError:
                    continue
            lines.sort(key=lambda d: (d.get("start_ns", 0), d.get("map_id", "")))
            count: dict[str, int] = {}
            changed = []
            for d in lines:
                if d.get("imported"):
                    continue
                n = count[d["map_id"]] = count.get(d["map_id"], 0) + 1
                if d.get("run") != n:
                    d["run"] = n
                    changed.append(d)
            if path.stat().st_size != len(raw):
                return -1
            write_atomic(path, "".join(json.dumps(d, sort_keys=True) + "\n" for d in lines).encode())
            for d in changed:
                if d.get("snapshot") is None:
                    continue
                try:
                    meta = self.snapshot_meta(robot, d["map_id"], d["snapshot"])
                    if meta.get("run") != d["run"]:
                        meta["run"] = d["run"]
                        write_json(self.snap_path(robot, d["map_id"], d["snapshot"], "json"), meta)
                except (OSError, ValueError):
                    continue
            return len(changed)

    # ---- the map's keyframes ----
    def append_keyframes(self, robot: str, map_id: str, lines: list[dict]) -> None:
        """Append keyframe lines (`{"id", "t_ns", "keyframe"}`, see archiver.keyframe_line) to the map's file."""
        if not lines:
            return
        with self._lock:
            d = self.map_dir(robot, map_id)
            d.mkdir(parents=True, exist_ok=True)
            data = "".join(json.dumps(x, sort_keys=True) + "\n" for x in lines).encode()
            fd = os.open(d / KEYFRAMES, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o644)
            try:
                os.write(fd, data)
                os.fsync(fd)
            finally:
                os.close(fd)

    def keyframes(self, robot: str, map_id: str) -> list[dict]:
        """The map's keyframe lines in id order, one per id (the first written; a line cut off by a crash is skipped)."""
        try:
            text = (self.map_dir(robot, map_id) / KEYFRAMES).read_text()
        except OSError:
            return []
        out: dict[int, dict] = {}
        for ln in text.split("\n"):
            if not ln.strip():
                continue
            try:
                d = json.loads(ln)
                kid = int(d["id"])
            except (ValueError, KeyError, TypeError):
                continue
            out.setdefault(kid, d)
        return [out[k] for k in sorted(out)]

    def keyframe_ids(self, robot: str, map_id: str) -> set[int]:
        return {int(d["id"]) for d in self.keyframes(robot, map_id)}

    # ---- the open run's state ----
    def read_state(self, robot: str) -> dict:
        try:
            return read_json(self.robot_dir(robot) / "_state.json")
        except (OSError, ValueError):
            return {}

    def write_state(self, robot: str, state: dict) -> None:
        with self._lock:
            d = self.robot_dir(robot)
            d.mkdir(parents=True, exist_ok=True)
            write_json(d / "_state.json", state)

    def all_maps(self) -> Iterator[tuple[str, str]]:
        for r in self.robots():
            for m in self.maps(r):
                yield r, m
