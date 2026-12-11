"""What the labeller keeps of a map so that a restart does not forget it (docs/labeller.md, "History").

Per map, in `<state dir>/<map id>/`:

  poses.jsonl      {"id", "x", "y"} for every keyframe the labeller was told of (labelled or not): the driven line
  keyframes.jsonl  one line per labelled keyframe: its id and time, the keyframe message (base64, as published: pose,
                   pan, camera, no picture), the occupancy it was checked against (`occ`: a file's name), whether the
                   model's list was cut short, the model's reply (text) and name, and the sightings that were made of it
  crops/<kf>-<i>.jpg   the crop of sighting i of keyframe kf
  occ-<hash>.json      an occupancy grid (sparse), written once

A restart replays these through merge.Store (`restore`): the same sightings, in the same order, with the same
visibility tests, so the objects come back as they were, and the next consolidation pass runs over all of them. The
model's reply is kept as text, so a better placement or a better parser can be replayed over it without the model;
the sightings are kept as made, so a better merge rule can be replayed without either. Writes are append-only and
tolerate a torn last line.
"""
from __future__ import annotations

import base64
import dataclasses
import hashlib
import json
import os
from pathlib import Path

import numpy as np

import robo_v1_pb2 as pb
from robo.labeller import appearance, merge, placement

SIGHTING_FIELDS = [f.name for f in dataclasses.fields(merge.Sighting) if f.name != "view"]


def default_state_dir(namespace: str) -> Path:
    base = Path(os.environ.get("ROBO_LABELLER_STATE") or (Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local/state")
                                                          / "robo-control" / "labeller"))
    return base / namespace


class History:
    def __init__(self, root: Path, map_id: str) -> None:
        self.map_id = map_id
        self.dir = Path(root) / map_id
        self.dir.mkdir(parents=True, exist_ok=True)
        (self.dir / "crops").mkdir(exist_ok=True)
        self._occ_written: set[str] = {p.name for p in self.dir.glob("occ-*.json")}
        self._poses: set[int] = set()
        self.records = 0

    # -- writing -----------------------------------------------------------------------------------------
    def _append(self, name: str, row: dict) -> None:
        with open(self.dir / name, "a", encoding="utf-8") as f:
            f.write(json.dumps(row, separators=(",", ":")) + "\n")

    def pose(self, kf_id: int, x: float, y: float) -> None:
        if kf_id not in self._poses:
            self._poses.add(kf_id)
            self._append("poses.jsonl", {"id": kf_id, "x": x, "y": y, "n": self.records})   # n: keyframes labelled so far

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
                (self.dir / "crops" / f"{kf.id}-{i}.jpg").write_bytes(s.view.crop_jpeg)
                d["view"] = {"bearing": s.view.bearing, "cam_x": s.view.cam_x, "cam_y": s.view.cam_y,
                             "size": [s.view.width, s.view.height]}
            rows.append(d)
        slim = pb.Keyframe()
        slim.CopyFrom(kf)
        self._append("keyframes.jsonl", {
            "id": kf.id, "t_ns": t_ns, "pb": base64.b64encode(slim.SerializeToString()).decode(),
            "camera": dataclasses.asdict(cam), "occ": self._occupancy(occ), "truncated": truncated,
            "reply": reply, "model": model, "sightings": rows})
        self.records += 1

    # -- reading -----------------------------------------------------------------------------------------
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
                store.note_pose(poses[j]["id"], poses[j]["x"], poses[j]["y"])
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
                    s.view = appearance.view_from_jpeg(crop.read_bytes(), r["id"], v["cam_x"], v["cam_y"], v["bearing"],
                                                       size=tuple(v["size"]))
                sightings.append(s)
            visible = placement.visible_fn(kf.pose, kf.pan_rad, cam, self._occ(r["occ"], occs), r["truncated"])
            store.add_keyframe(sightings, r["t_ns"], r["id"], visible)
            n += 1
        for p in poses[j:]:
            store.note_pose(p["id"], p["x"], p["y"])
        self.records = n
        return n
