"""What the labeller keeps of a map so that a restart does not forget it (docs/labeller.md, "History").

Per map, in `<state dir>/<map id>/`:

  poses.jsonl      {"id", "x", "y"} for every keyframe the labeller was told of (labelled or not): the driven line
  keyframes.jsonl  one line per labelled keyframe: its id and time, the keyframe message (base64, as published: pose,
                   pan, camera, no picture), the occupancy it was checked against (`occ`: a file's name), whether the
                   model's list was cut short, the model's reply (text) and name, and the sightings that were made of it
  crops/<kf>-<i>.jpg   the crop of sighting i of keyframe kf
  occ-<hash>.json      an occupancy grid (sparse), written once
  ids.json             the numbering of the objects as last published (`write_ids`): the next id, the sightings each id
                       holds and the retired ids. Rewritten whole, through a temporary file, whenever it changes
  edits.jsonl, splits.jsonl, verdicts.jsonl   the operator's edits, the store's own splits, the ground truth (edits.py, splits.py)
  joined.json      only for a map joined from others: what was carried from which (joined.py). The lines carried say more: `block`,
                   the map a keyframe came from (`merge.Store.blocks`), `occ_at`, its pose in the frame of its occupancy grid, and
                   `gap` in a pose: the robot was not driven there from the pose before

A restart replays these through merge.Store (`restore`): the same sightings, in the same order, with the same
visibility tests, so the objects come back as they were, and the next consolidation pass runs over all of them. The
replay numbers the objects its own way, so the numbering that was published is read back from `ids.json` and given to the
objects (`merge.Store.adopt_ids`): an id a console holds still names the same object, and an id is never used twice. A
history without that file (written before it was kept) restarts with the replay's numbers. The
model's reply is kept as text, so a better placement or a better parser can be replayed over it without the model;
the sightings are kept as made, so a better merge rule can be replayed without either. Writes are append-only and
tolerate a torn last line.
"""
from __future__ import annotations

import base64
import dataclasses
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np

import robo_v1_pb2 as pb
from robo.labeller import appearance, merge, placement

SIGHTING_FIELDS = [f.name for f in dataclasses.fields(merge.Sighting) if f.name != "view"]


MAX_MAPS = 20                       # maps kept in a state directory
MAX_BYTES = 4 * 1024 ** 3           # and their size together


def _size(path: Path) -> int:
    total = 0
    for dirpath, _dirs, files in os.walk(path):
        for f in files:
            try:
                total += os.lstat(os.path.join(dirpath, f)).st_size
            except OSError:
                pass
    return total


def _newest(path: Path) -> float:
    best = 0.0
    for dirpath, _dirs, files in os.walk(path):
        for f in files:
            try:
                best = max(best, os.lstat(os.path.join(dirpath, f)).st_mtime)
            except OSError:
                pass
    return best


def _remove_tree(root: Path, target: Path) -> None:
    """Delete one map's directory: its files and directories one by one, by explicit path, never following a link, and
    only if it is a real directory directly under `root`."""
    if target.parent.resolve() != root.resolve() or target.is_symlink() or not target.is_dir():
        raise ValueError(f"not a map directory under {root}: {target}")
    for dirpath, dirs, files in os.walk(target, topdown=False, followlinks=False):
        for f in files:
            os.unlink(os.path.join(dirpath, f))
        for d in dirs:
            p = os.path.join(dirpath, d)
            if os.path.islink(p):
                os.unlink(p)
            else:
                os.rmdir(p)
    os.rmdir(target)


def prune(root: Path, keep: str, max_maps: int = MAX_MAPS, max_bytes: int = MAX_BYTES) -> list[str]:
    """Bound the state directory: the oldest maps' directories (by their newest file) are removed whole until at most
    `max_maps` maps are left and they hold at most `max_bytes`. The map `keep` (the current one) is never removed, and
    counts. Returns the map ids removed."""
    root = Path(root)
    if not root.is_dir():
        return []
    maps = [(p, _newest(p), _size(p)) for p in root.iterdir() if p.is_dir() and not p.is_symlink()]
    maps.sort(key=lambda m: m[1])                       # oldest first
    total = sum(s for _, _, s in maps)
    count = len(maps) + (0 if any(p.name == keep for p, _, _ in maps) else 1)   # the current map counts, there or not yet
    removed = []
    for p, _, size in maps:
        if count <= max_maps and total <= max_bytes:
            break
        if p.name == keep:
            continue
        _remove_tree(root, p)
        removed.append(p.name)
        count -= 1
        total -= size
    return removed


def default_state_dir(namespace: str) -> Path:
    base = Path(os.environ.get("ROBO_LABELLER_STATE") or (Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local/state")
                                                          / "robo-control" / "labeller"))
    return base / namespace


def read_ids(directory: Path) -> tuple[int, dict[tuple, int], dict[int, int]] | None:
    """The numbering `History.write_ids` kept: (the next id, sighting ref -> object id, retired id -> the id that took its
    place); None when there is no such file or it is torn or does not hold what it should (the objects are then numbered as the
    replay numbers them). The next id is at least one past every id the file names."""
    try:
        doc = json.loads((Path(directory) / "ids.json").read_text(encoding="utf-8"))
        owner = {(int(r[0]), int(r[1])): int(oid) for oid, refs in doc["objects"].items() for r in refs}
        retired = {int(a): int(b) for a, b in doc["retired"].items()}
        nxt = int(doc["next"])
    except (OSError, ValueError, KeyError, TypeError, IndexError, AttributeError):
        return None
    used = [*owner.values(), *retired, *retired.values()]
    return max([nxt, *(i + 1 for i in used)]), owner, retired


class _Seen:
    """An object where it is in another frame, for a keyframe's visibility test (placement.visible_fn)."""

    def __init__(self, x_m: float, y_m: float, depth_m: float) -> None:
        self.x_m, self.y_m, self.depth_m = x_m, y_m, depth_m


class History:
    def __init__(self, root: Path, map_id: str) -> None:
        self.map_id = map_id
        self.dir = Path(root) / map_id
        self.dir.mkdir(parents=True, exist_ok=True)
        (self.dir / "crops").mkdir(exist_ok=True)
        self._occ_written: set[str] = {p.name for p in self.dir.glob("occ-*.json")}
        self._poses: set[int] = set()
        self.records = 0
        self.labelled: set[int] = set()       # the keyframes whose sightings are kept
        # The crops' features, found once: restore() would otherwise read and extract every crop again at every rebuild
        # (1.7 s of 5.3 for 150 keyframes). Keyed by crop, checked against the file's size and time and the view's numbers.
        self._views: dict[tuple[int, int], tuple[tuple, appearance.View | None]] = {}

    def marker(self) -> tuple[int, int]:
        """How much has been written (keyframes recorded, poses noted): two markers that differ say the history grew between."""
        return (self.records, len(self._poses))

    # -- writing -----------------------------------------------------------------------------------------
    def _append(self, name: str, row: dict) -> None:
        with open(self.dir / name, "a", encoding="utf-8") as f:
            f.write(json.dumps(row, separators=(",", ":")) + "\n")

    def pose(self, kf_id: int, x: float, y: float, gap: bool = False) -> None:
        if kf_id not in self._poses:
            self._poses.add(kf_id)
            self._append("poses.jsonl", {"id": kf_id, "x": x, "y": y, "n": self.records,      # n: keyframes labelled so far
                                         **({"gap": True} if gap else {})})            # not driven to from the pose before

    def _occupancy(self, occ: placement.OccupancyView | None) -> str | None:
        if occ is None:
            return None
        key = hashlib.sha1(occ.cells.tobytes() + repr((occ.cells.shape, occ.cx0, occ.cy0, occ.cell_m)).encode()).hexdigest()[:16]
        name = f"occ-{key}.json"
        if name not in self._occ_written:
            doc = {"shape": list(occ.cells.shape), "cx0": int(occ.cx0), "cy0": int(occ.cy0), "cell_m": float(occ.cell_m),
                   "cells": np.argwhere(occ.cells).tolist()}
            (self.dir / name).write_text(json.dumps(doc, separators=(",", ":")))
            self._occ_written.add(name)
        return name

    def record(self, kf: pb.Keyframe, cam: placement.Camera, sightings: list[merge.Sighting], t_ns: int,
               occ: placement.OccupancyView | None, truncated: bool, reply: str, model: str) -> None:
        rows = []
        for i, s in enumerate(sightings):
            d = {k: getattr(s, k) for k in SIGHTING_FIELDS}
            d["box"] = list(s.box) if s.box is not None else None
            if s.view is not None:
                crop = self.dir / "crops" / f"{kf.id}-{i}.jpg"
                crop.write_bytes(s.view.crop_jpeg)
                d["view"] = {"bearing": s.view.bearing, "cam_x": s.view.cam_x, "cam_y": s.view.cam_y,
                             "size": [s.view.width, s.view.height]}
                st = crop.stat()      # the live view is the cache entry: a rebuild never has to find its features again
                self._views[(kf.id, i)] = ((st.st_size, st.st_mtime_ns, s.view.cam_x, s.view.cam_y, s.view.bearing,
                                            (s.view.width, s.view.height)), s.view)
            rows.append(d)
        slim = pb.Keyframe()
        slim.CopyFrom(kf)
        self._append("keyframes.jsonl", {
            "id": kf.id, "t_ns": t_ns, "pb": base64.b64encode(slim.SerializeToString()).decode(),
            "camera": dataclasses.asdict(cam), "occ": self._occupancy(occ), "truncated": truncated,
            "reply": reply, "model": model, "sightings": rows})
        self.records += 1
        self.labelled.add(kf.id)

    def write_ids(self, next_id: int, owner: dict[tuple, int], retired: dict[int, int]) -> None:
        """Keep the numbering of the objects: `owner` (sighting ref -> object id) as the objects' sightings, grouped, so that
        the file stays small. Written to a temporary file in the directory and moved over the old one: a crash leaves the
        old numbering or the new one, never half of one. Raises OSError when it cannot be written."""
        held: dict[int, list] = {}
        for ref, oid in owner.items():
            held.setdefault(oid, []).append(list(ref))
        doc = {"next": next_id, "objects": {str(o): sorted(refs) for o, refs in sorted(held.items())},
               "retired": {str(a): b for a, b in sorted(retired.items())}}
        tmp = self.dir / "ids.json.tmp"
        try:
            tmp.write_text(json.dumps(doc, separators=(",", ":")), encoding="utf-8")
            os.replace(tmp, self.dir / "ids.json")
        except OSError:
            tmp.unlink(missing_ok=True)
            raise

    def read_ids(self) -> tuple[int, dict[tuple, int], dict[int, int]] | None:
        return read_ids(self.dir)

    # -- reading -----------------------------------------------------------------------------------------
    def reload(self) -> None:
        """Know the keyframes that are in the files (`restore` does too, while it replays them)."""
        self._poses = {p["id"] for p in self._lines("poses.jsonl")}
        self.labelled = {r["id"] for r in self._lines("keyframes.jsonl")}
        self.records = len(self.labelled)

    def _lines(self, name: str):
        p = self.dir / name
        if not p.exists():
            return
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                yield json.loads(line)
            except ValueError:
                continue                # a torn last line

    def _occ(self, name: str | None, cache: dict) -> placement.OccupancyView | None:
        if name is None:
            return None
        if name not in cache:
            doc = json.loads((self.dir / name).read_text())
            cells = np.zeros(tuple(doc["shape"]), bool)
            for r, c in doc["cells"]:
                cells[r, c] = True
            cache[name] = placement.OccupancyView(cells, doc["cx0"], doc["cy0"], doc["cell_m"])
        return cache[name]

    def restore(self, store: merge.Store) -> int:
        """Replay what was kept into a new store; returns the keyframes replayed. Sightings come back with their crops'
        features found again from the stored JPEG."""
        poses = list(self._lines("poses.jsonl"))
        self._poses = {p["id"] for p in poses}
        occs: dict = {}
        n = 0
        j = 0                       # a pose is told to the store when it was: after `n` keyframes were labelled
        for r in self._lines("keyframes.jsonl"):
            while j < len(poses) and poses[j].get("n", 0) <= n:
                store.note_pose(poses[j]["id"], poses[j]["x"], poses[j]["y"], poses[j].get("gap", False))
                j += 1
            kf = pb.Keyframe()
            kf.ParseFromString(base64.b64decode(r["pb"]))
            cam = placement.Camera(**r["camera"])
            sightings = []
            for i, d in enumerate(r["sightings"]):
                v = d.get("view")
                kw = {k: d[k] for k in SIGHTING_FIELDS if k in d}
                if kw.get("box") is not None:
                    kw["box"] = tuple(kw["box"])
                s = merge.Sighting(**kw)
                crop = self.dir / "crops" / f"{r['id']}-{i}.jpg"
                if v is not None and crop.exists():
                    s.view = self._view(crop, r["id"], i, v)
                sightings.append(s)
            visible = self._visible(r, kf, cam, self._occ(r["occ"], occs))
            store.add_keyframe(sightings, r["t_ns"], r["id"], visible, tuple(r.get("block", ())))
            self.labelled.add(r["id"])
            n += 1
        for p in poses[j:]:
            store.note_pose(p["id"], p["x"], p["y"], p.get("gap", False))
        self.records = max(self.records, n)
        return n

    @staticmethod
    def _visible(row: dict, kf: pb.Keyframe, cam: placement.Camera, occ: placement.OccupancyView | None):
        """The keyframe's visibility test. A keyframe carried into a joined map (joined.py) keeps the occupancy grid of the map
        it was taken in, and `occ_at`, its pose there: an object is looked for in that grid, where it is from the camera."""
        at = row.get("occ_at")
        if at is None:
            return placement.visible_fn(kf.pose, kf.pan_rad, cam, occ, row["truncated"])
        seen = placement.visible_fn(pb.Pose2D(x_m=at[0], y_m=at[1], yaw_rad=at[2]), kf.pan_rad, cam, occ, row["truncated"])
        turn = at[2] - kf.pose.yaw_rad
        c, s = math.cos(turn), math.sin(turn)

        def visible(t) -> bool:
            dx, dy = t.x_m - kf.pose.x_m, t.y_m - kf.pose.y_m
            return seen(_Seen(at[0] + c * dx - s * dy, at[1] + s * dx + c * dy, t.depth_m))
        return visible

    def _view(self, crop: Path, kf_id: int, i: int, v: dict) -> appearance.View | None:
        """The view of a stored crop, from the cache when the file and the numbers are as when it was made. A View is only
        read after it is made, so stores share it."""
        st = crop.stat()
        sig = (st.st_size, st.st_mtime_ns, v["cam_x"], v["cam_y"], v["bearing"], tuple(v["size"]))
        hit = self._views.get((kf_id, i))
        if hit is not None and hit[0] == sig:
            return hit[1]
        view = appearance.view_from_jpeg(crop.read_bytes(), kf_id, v["cam_x"], v["cam_y"], v["bearing"], size=tuple(v["size"]))
        self._views[(kf_id, i)] = (sig, view)
        return view
