#!/usr/bin/env python3
"""Replay a saved map's keyframes through the labeller, offline (docs/labeller.md, "Seeing the same thing twice").

    PYTHONPATH=<worktree>:<worktree>/build/gen/py <venv>/bin/python tools/labeller_replay.py \
        map-20261209-233059 [MAP ...] [--map DIR ...] [--pulled DIR] [--out DIR] [--rules old,new]

A map comes from the lab server by default (`MAP`, or `--archive-map MAP`: the map archive keeps its `Keyframe` messages
and snapshots, the keyframe mirror its pictures; the occupancy is the newest `saved` snapshot's, else the newest
snapshot's, `MAP@N` picks one). A copy of the rover's map store is read only when named: `--map DIR` (what `pull-maps`
brings: `objects/kf-N.rvkf` and `.jpg`, the newest revision's tiles), or `--pulled DIR` for the pictures the mirror
lacks; the output says which maps and how many pictures came from such a copy, the fallback until rover-bot#163 step 10
retires pull-maps (robo-control#137). The two give the labeller the same keyframes: the fields it uses are the ones
`Keyframe` carries. For every map: the keyframes in id order go through the
labeller's own `Labeller.label`, with a model that answers from a disk cache and asks the real Ollama only for a frame it
has not seen (the cache is under `--cache`, keyed by the JPEG's hash, the model, num_ctx and the prompt), once per rule:
`old` (position and name only: `Settings(appearance=False)`) and `new` (rays, crops, features, consolidation). Nothing is
published (the bus is a stub): this does not touch the live service, its topics or its port, nor the rover.

Output per map and rule, under `--out/<map_id>/`: `<rule>.json` (published objects, counts per name, how many lie on the
driven path or on free cells, the status counters, the cost per keyframe) and, for `new`, `contact-NN.png`: one row per
object with two or more views (its crops, with keyframe ids), and `near-duplicates-NN.png`: published objects of one kind
within 0.6 m of each other (pairs of rows), which a person can check for duplicates that remain.

GPU manners: no model request between `--quiet-from` (21:45) and `--quiet-to` (07:00) local time: the tool stops, cleanly,
with exit code 3 and everything it has asked is cached for the next run.
"""
from __future__ import annotations

import argparse
import collections
import datetime
import hashlib
import json
import math
import os
import struct
import sys
import time
import zlib
from pathlib import Path

import numpy as np

import robo_v1_pb2 as pb
from robo.labeller import appearance, merge, ollama, placement, reply
from robo.labeller.service import Labeller, Settings

CAMERA = dict(width=648, height=486, fx=632.0, fy=632.0, cx=324.0, cy=243.0, mount_x_m=0.13, mount_height_m=0.165,
              mount_pitch_rad=0.0)
DRIVEN_M = 0.15            # an object whose centre is this near the driven path was driven over
CONSOLIDATE_EVERY = 15     # keyframes (about a minute of the rover's keyframes)


class StopForGpu(Exception):
    pass


def in_quiet_hours(now: datetime.datetime, start: str, end: str) -> bool:
    s, e = (datetime.time.fromisoformat(x) for x in (start, end))
    t = now.time()
    return (t >= s or t < e) if s > e else (s <= t < e)


class NullBus:
    def publish(self, *_a, **_k) -> None:
        pass

    def subscribe(self, *_a, **_k) -> None:
        pass

    def close(self) -> None:
        pass


class CachedModel(ollama.Ollama):
    """Ollama, with replies kept on disk so that no frame is asked twice."""

    def __init__(self, cache: Path, quiet: tuple[str, str], **kw) -> None:
        super().__init__(**kw)
        self.cache, self.quiet = cache, quiet
        self.asked = self.hits = 0
        self.model_seconds: list[float] = []
        cache.mkdir(parents=True, exist_ok=True)

    def ask(self, jpeg: bytes, width: int, height: int) -> ollama.Answer:
        key = hashlib.sha256(jpeg + f"|{self.model}|{self.num_ctx}|{self.seed}|{self.num_predict}|".encode()
                             + reply.prompt_text(width, height).encode()).hexdigest()
        path = self.cache / f"{key}.json"
        if path.exists():
            d = json.loads(path.read_text())
            self.hits += 1
            return ollama.Answer(d["content"], d["done_reason"], d["seconds"], d["out_tokens"], d["prompt_tokens"], 0.0)
        if in_quiet_hours(datetime.datetime.now(), *self.quiet):
            raise StopForGpu(f"it is {datetime.datetime.now():%H:%M}: no model work between {self.quiet[0]} and {self.quiet[1]}")
        t0 = time.monotonic()
        a = super().ask(jpeg, width, height)
        self.model_seconds.append(time.monotonic() - t0)
        self.asked += 1
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps({"content": a.content, "done_reason": a.done_reason, "seconds": a.seconds,
                                   "out_tokens": a.out_tokens, "prompt_tokens": a.prompt_tokens}))
        tmp.replace(path)
        return a

    def same_object(self, jpeg_a: bytes, jpeg_b: bytes, timeout_s: float = 60.0):
        key = hashlib.sha256(jpeg_a + b"|" + jpeg_b + f"|same|{self.model}|{self.num_ctx}".encode()).hexdigest()
        path = self.cache / f"same-{key}.json"
        if path.exists():
            return json.loads(path.read_text())["same"]
        if in_quiet_hours(datetime.datetime.now(), *self.quiet):
            raise StopForGpu("quiet hours")
        got = super().same_object(jpeg_a, jpeg_b, timeout_s)
        path.write_text(json.dumps({"same": got}))
        return got


# -- the map store ---------------------------------------------------------------------------------------------
def read_keyframe_object(path: Path) -> dict:
    raw = path.read_bytes()
    if raw[:8] != b"RVKFR\0\0\1" or struct.unpack("<I", raw[-4:])[0] != zlib.crc32(raw[:-4]):
        raise ValueError(f"{path}: not a keyframe object, or a bad CRC")
    kid, sid, pan_deg, x, y, heading, wall, boot, jsize, jcrc, w, h, nfeat = struct.unpack("<IIddddqqIIiiI", raw[8:8 + struct.calcsize("<IIddddqqIIiiI")])
    return dict(id=kid, station=sid, pan_deg=pan_deg, x=x, y=y, heading=heading, wall_ns=wall, width=w, height=h)


def read_tiles(path: Path) -> tuple[np.ndarray, int, int, float]:
    """The newest revision's tiles as (int8 grid rows=y, cx0, cy0, cell_m); unknown cells are 0."""
    raw = path.read_bytes()
    if raw[:8] != b"RVMAP\0\0\1":
        raise ValueError(f"{path}: not a map file")
    _, cell_m, side, count = struct.unpack("<IfII", raw[8:24])
    tiles, off = [], 32
    for _ in range(count):
        tx, ty = struct.unpack("<ii", raw[off:off + 8])
        cells = np.frombuffer(raw[off + 16:off + 16 + side * side], np.int8).reshape(side, side)
        tiles.append((tx, ty, cells))
        off += 16 + side * side + 4
    if not tiles:
        return np.zeros((1, 1), np.int8), 0, 0, cell_m
    x0, x1 = min(t[0] for t in tiles), max(t[0] for t in tiles)
    y0, y1 = min(t[1] for t in tiles), max(t[1] for t in tiles)
    grid = np.zeros(((y1 - y0 + 1) * side, (x1 - x0 + 1) * side), np.int8)
    for tx, ty, cells in tiles:
        grid[(ty - y0) * side:(ty - y0 + 1) * side, (tx - x0) * side:(tx - x0 + 1) * side] = cells
    return grid, x0 * side, y0 * side, cell_m


class Grid:
    def __init__(self, raw: np.ndarray, cx0: int, cy0: int, cell_m: float) -> None:
        self.raw, self.cx0, self.cy0, self.cell_m = raw, cx0, cy0, cell_m

    def at(self, x: float, y: float) -> int | None:
        cx, cy = math.floor(x / self.cell_m) - self.cx0, math.floor(y / self.cell_m) - self.cy0
        if 0 <= cy < self.raw.shape[0] and 0 <= cx < self.raw.shape[1]:
            return int(self.raw[cy, cx])
        return None


def newest_revision(map_dir: Path) -> Path | None:
    revs = sorted(p for p in map_dir.glob("rev-*") if (p / "tiles.rvmap").exists())
    return revs[-1] if revs else None


def keyframes_of(map_dir: Path) -> list[tuple[dict, Path]]:
    out = []
    for p in sorted((map_dir / "objects").glob("kf-*.rvkf")):
        jpg = p.with_suffix(".jpg")
        if jpg.exists():
            out.append((read_keyframe_object(p), jpg))
    return out


def make_keyframe(map_id: str, meta: dict, revision: int) -> pb.Keyframe:
    kf = pb.Keyframe(map_id=map_id, id=meta["id"], station_id=meta.get("station", 0), pan_rad=math.radians(meta["pan_deg"]),
                     image_url="file://replay", capture_ns=meta["wall_ns"], map_revision=revision)
    kf.pose.x_m, kf.pose.y_m, kf.pose.yaw_rad = meta["x"], meta["y"], meta["heading"]
    for k, v in CAMERA.items():
        setattr(kf.camera, k, v)
    return kf


ROVER_COPY_NOTE = "the fallback until rover-bot#163 step 10 retires pull-maps"


class Source:
    """A map to replay: its id, its occupancy grid and its keyframes in id order, each the `Keyframe` the labeller is given
    (its `image_url` a stand-in) with its JPEG. `pulled`: how many of the pictures are from a copy of the rover's map
    store (all of them for `--map`; for a map of the archive, those the mirror lacked and `--pulled` had)."""

    def __init__(self, map_id: str, grid: Grid, keyframes: list[tuple[pb.Keyframe, bytes]], missing: int = 0,
                 origin: str = "", pulled: int = 0, rover_copy: bool = False) -> None:
        self.map_id, self.grid, self.keyframes, self.missing, self.origin = map_id, grid, keyframes, missing, origin
        self.pulled, self.rover_copy = pulled, rover_copy


def from_rover_map(map_dir: Path, limit: int | None = None) -> Source:
    """A map as the rover saved it (`pull-maps`): the newest revision's tiles and `objects/kf-N.rvkf` with `.jpg`."""
    rev = newest_revision(map_dir)
    grid = Grid(*read_tiles(rev / "tiles.rvmap")) if rev else Grid(np.zeros((1, 1), np.int8), 0, 0, 0.05)
    kfs = [(make_keyframe(map_dir.name, meta, 1), jpg.read_bytes()) for meta, jpg in keyframes_of(map_dir)[:limit]]
    return Source(map_dir.name, grid, kfs, origin=str(map_dir), pulled=len(kfs), rover_copy=True)


def from_archive(ref: str, archive_dir: Path, mirror_dir: Path, pulled_dir: Path | None = None,
                 limit: int | None = None) -> Source:
    """A map as the lab server keeps it: the `Keyframe` messages from the map archive, their pictures from the keyframe
    mirror (and, only when `pulled_dir` is given, a pulled map's for those the mirror lacks, counted in `pulled`), and
    the occupancy of the newest `saved` snapshot, else of the newest snapshot (`MAP@N`: snapshot N). A keyframe whose
    picture is not there is left out and counted."""
    from robo.keyframes.store import SOURCE_PULLED, Store
    from robo.maps.archiver import keyframe_message
    from robo.maps.compare import resolve
    from robo.maps.store import Archive
    arch = Archive(archive_dir)
    robot, map_id, seq = resolve(arch, ref)
    if seq is None:
        seq = arch.latest_seq(robot, map_id, ("saved",)) or arch.latest_seq(robot, map_id)
    if seq is not None:
        _, layers = arch.read_snapshot(robot, map_id, seq)
        occ = layers.get("occupancy")
        meta = arch.snapshot_meta(robot, map_id, seq)
        grid = (Grid(occ.arr.astype(np.int8), occ.x0, occ.y0, float(meta["cell_m"])) if occ is not None
                else Grid(np.zeros((1, 1), np.int8), 0, 0, float(meta["cell_m"])))
    else:
        grid = Grid(np.zeros((1, 1), np.int8), 0, 0, 0.05)
    store = Store(mirror_dir, pulled_dir)
    kfs, missing, pulled = [], 0, 0
    for line in arch.keyframes(robot, map_id)[:limit]:
        kf = keyframe_message(line)
        fd, where = store.open_jpeg_from(robot, map_id, kf.id)
        if fd is None:
            missing += 1
            continue
        pulled += where == SOURCE_PULLED
        with open(fd, "rb") as f:
            data = f.read()
        kf.image_url, kf.map_revision = "file://replay", 1
        kfs.append((kf, data))
    return Source(map_id, grid, kfs, missing, origin=f"{robot}/{map_id}" + (f"@{seq}" if seq is not None else ""),
                  pulled=pulled)


# -- evaluation ------------------------------------------------------------------------------------------------
def distance_to_path(px: float, py: float, path: list[tuple[float, float]]) -> float:
    best = float("inf")
    for (ax, ay), (bx, by) in zip(path, path[1:] or path):
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
        best = min(best, math.hypot(px - (ax + t * dx), py - (ay + t * dy)))
    return best


def head_word(label: str) -> str:
    return merge.head(merge.normalise(label)) or label


def evaluate(lab: Labeller, rid: str, grid: Grid, path: list[tuple[float, float]]) -> dict:
    store = lab._robots[rid].store
    objs = []
    published = {o.id for o in store.snapshot()}       # what goes on the bus: not the contradicted, not the faded
    for t in sorted(store.tracks.values(), key=lambda t: t.id):
        if t.id not in published:
            continue
        raw = grid.at(t.x_m, t.y_m)
        objs.append({"id": t.id, "label": t.display[t.name], "head": head_word(t.display[t.name]),
                     "x": round(t.x_m, 3), "y": round(t.y_m, 3), "sigma": round(t.sigma_m, 3),
                     "confidence": round(t.confidence, 3), "established": t.established, "hits": t.hits, "views": len(t.views), "rays": len(t.rays),
                     "triangulated": t.triangulated, "cell": raw,
                     "on_free": raw is not None and raw < 0, "on_occupied": raw is not None and raw >= 8,
                     "driven_over": distance_to_path(t.x_m, t.y_m, path) <= DRIVEN_M,
                     "names": {" ".join(k): n for k, n in t.names.items()}, "keyframes": sorted(t.kfs)})
    counts = collections.Counter(o["head"] for o in objs)
    near = {r: sum(1 for i, a in enumerate(objs) for b in objs[i + 1:]
                   if a["head"] == b["head"] and math.hypot(a["x"] - b["x"], a["y"] - b["y"]) <= r)
            for r in (0.4, 0.7, 1.0)}      # pairs of one kind this near: duplicates, or neighbours
    return {"published": len(objs), "established": sum(o["established"] for o in objs),
            "tentative": sum(not o["established"] for o in objs), "tracks_total": len(store.tracks), "per_name": dict(counts.most_common()),
            "on_free": sum(o["on_free"] for o in objs), "driven_over": sum(o["driven_over"] for o in objs),
            "on_occupied": sum(o["on_occupied"] for o in objs), "same_kind_pairs_within_m": near,
            "triangulated": sum(o["triangulated"] for o in objs),
            "high_confidence": sum(1 for o in objs if o["confidence"] >= 0.64), "objects": objs}


# -- contact sheets --------------------------------------------------------------------------------------------
def _put(img, text, x, y, scale=0.45, colour=(255, 255, 255)):
    import cv2
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, colour, 1, cv2.LINE_AA)


def row_image(store: merge.Store, t: merge.Track, h: int = 110, per: int = 6):
    import cv2
    head = f"#{t.id} {t.display[t.name]}  hits {t.hits}  views {len(t.views)}  at ({t.x_m:.2f}, {t.y_m:.2f})"
    names = ", ".join(f"{' '.join(k)} x{n}" for k, n in sorted(t.names.items(), key=lambda kv: -kv[1]))
    tiles = []
    for v in sorted(t.views, key=lambda v: v.kf):
        im = v.decode()
        s = h / im.shape[0]
        im = cv2.resize(im, (max(8, int(im.shape[1] * s)), h))
        im = np.ascontiguousarray(np.pad(im, ((0, 14), (2, 2), (0, 0)), constant_values=40))
        _put(im, f"kf {v.kf}", 3, h + 11, 0.38)
        tiles.append(im)
    width = max(sum(i.shape[1] for i in tiles), 520)
    out = np.full((h + 14 + 34, width, 3), 20, np.uint8)
    _put(out, head, 4, 14, 0.5, (120, 220, 255))
    _put(out, "names: " + names, 4, 30, 0.42, (200, 200, 120))
    x = 0
    for im in tiles:
        out[34:34 + im.shape[0], x:x + im.shape[1]] = im
        x += im.shape[1]
    return out


NEAR_M = 0.6      # the near-duplicates sheet: published objects of one kind this near each other
NEAR_PER_PAGE = 7


def write_sheets(store: merge.Store, out_dir: Path, per_page: int = 12) -> dict:
    import cv2
    pub = [t for t in sorted(store.tracks.values(), key=lambda t: t.id) if t.confidence >= merge.PUBLISH_MIN]
    merged = [t for t in pub if t.hits >= 2 and len(t.views) >= 2]
    pages = 0
    for i in range(0, len(merged), per_page):
        rows = [row_image(store, t, 84) for t in merged[i:i + per_page]]
        w = max(r.shape[1] for r in rows)
        sheet = np.full((sum(r.shape[0] + 4 for r in rows), w, 3), 0, np.uint8)
        y = 0
        for r in rows:
            sheet[y:y + r.shape[0], :r.shape[1]] = r
            y += r.shape[0] + 4
        pages += 1
        cv2.imwrite(str(out_dir / f"contact-{pages:02d}.png"), sheet)
    near = []
    for i, a in enumerate(pub):
        for b in pub[i + 1:]:
            if head_word(a.display[a.name]) == head_word(b.display[b.name]) and math.hypot(a.x_m - b.x_m, a.y_m - b.y_m) <= NEAR_M:
                near.append((a, b))
    npages = 0
    for i in range(0, len(near), NEAR_PER_PAGE):
        rows = []
        for a, b in near[i:i + NEAR_PER_PAGE]:
            rows += [row_image(store, a, 64), row_image(store, b, 64)]
        w = max(r.shape[1] for r in rows)
        sheet = np.full((sum(r.shape[0] + (10 if k % 2 else 2) for k, r in enumerate(rows)), w, 3), 0, np.uint8)
        y = 0
        for k, r in enumerate(rows):
            sheet[y:y + r.shape[0], :r.shape[1]] = r
            y += r.shape[0] + (10 if k % 2 else 2)
        npages += 1
        cv2.imwrite(str(out_dir / f"near-duplicates-{npages:02d}.png"), sheet)
    return {"merged_objects": len(merged), "contact_pages": pages, "near_pairs": len(near), "near_pages": npages}


# -- one map, one rule -----------------------------------------------------------------------------------------
def replay(src: Source, rule: str, model: CachedModel, out: Path, pair_per_min: int) -> dict:
    map_id, grid, kfs = src.map_id, src.grid, src.keyframes
    settings = Settings(appearance=(rule == "new"), pair_check_per_min=0, unload_on_stop=False)
    lab = Labeller(NullBus(), settings, model=model)
    rid = "rover"
    rb = lab._robot(rid)
    rb.mirror.map_id = map_id
    rb.mirror.revision = 1
    occ_view = placement.OccupancyView(grid.raw.astype(np.float32) * 0.1 >= placement.OCCUPIED_LOGODDS,
                                       grid.cx0, grid.cy0, grid.cell_m)
    rb.occupancy = lambda: occ_view
    if rule == "new" and pair_per_min:
        from robo.labeller.service import PairChecker
        lab._pair_check = PairChecker(model, pair_per_min)
    times = []
    path = []
    for n, (kf, data) in enumerate(kfs, start=1):
        path.append((kf.pose.x_m, kf.pose.y_m))
        lab._fetch = lambda url, d=data: d
        t0 = time.monotonic()
        asked_before = model.asked
        lab.label(rid, kf)
        if model.asked == asked_before:
            times.append((time.monotonic() - t0) * 1000.0)       # the keyframe's own work: the model's reply was cached
        if rule == "new" and n % CONSOLIDATE_EVERY == 0:
            lab.consolidate()
    if rule == "new":
        lab.consolidate()
    ev =evaluate(lab, rid, grid, path)
    status = lab.status()
    ev.update({"map_id": map_id, "rule": rule, "keyframes": len(kfs), "status": status, "source": src.origin,
               "keyframes_without_picture": src.missing,
               "label_ms_median_without_model": round(sorted(times)[len(times) // 2], 1) if times else None,
               "label_ms_p90_without_model": round(sorted(times)[int(0.9 * len(times))], 1) if times else None,
               "retired": lab._robots[rid].store.retired})
    d = out / map_id
    d.mkdir(parents=True, exist_ok=True)
    if rule == "new":
        ev["sheets"] = write_sheets(lab._robots[rid].store, d)
    (d / f"{rule}.json").write_text(json.dumps(ev, indent=1, sort_keys=True, default=str))
    return ev


def main(argv=None) -> int:
    env = os.environ.get
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("maps", nargs="*", metavar="MAP",
                    help="a map of the lab's map archive (the default source): its id, a unique prefix, robot/id, "
                         "MAP@N for snapshot N's grid")
    ap.add_argument("--archive-map", action="append", default=[], metavar="MAP", help="the same as a MAP argument")
    ap.add_argument("--map", action="append", default=[], type=Path,
                    help="a copy of the rover's map store (pull-maps' directory), not the lab's: the fallback until "
                         "rover-bot#163 step 10 retires pull-maps; the output says so")
    ap.add_argument("--archive", type=Path, default=Path(env("ROBO_MAPS_DIR") or Path.home() / "rover-data/map-archive"))
    ap.add_argument("--mirror", type=Path, default=Path(env("ROBO_KEYFRAME_STORE") or Path.home() / "rover-data/keyframe-mirror"),
                    help="the keyframe mirror's store (the pictures of an archive map)")
    ap.add_argument("--pulled", type=Path, default=None,
                    help="pulled maps (e.g. ~/rover-data/maps) to take an archive map's pictures from when the mirror "
                         "lacks them; none by default, and those taken are counted in the output")
    ap.add_argument("--out", type=Path, default=Path.home() / "rover-data/labeller-replay/results")
    ap.add_argument("--cache", type=Path, default=Path.home() / "rover-data/labeller-replay/cache")
    ap.add_argument("--rules", default="old,new")
    ap.add_argument("--host", default=ollama.DEFAULT_HOST)
    ap.add_argument("--model", default=ollama.DEFAULT_MODEL)
    ap.add_argument("--num-ctx", type=int, default=ollama.DEFAULT_NUM_CTX)
    ap.add_argument("--quiet-from", default="21:45")
    ap.add_argument("--quiet-to", default="07:00")
    ap.add_argument("--pair-check-per-min", type=int, default=0)
    ap.add_argument("--limit", type=int, default=None, help="only the first N keyframes of each map")
    args = ap.parse_args(argv)
    refs = [*args.maps, *args.archive_map]
    if not args.map and not refs:
        ap.error("name a map of the archive (MAP), or --map DIR for a copy of the rover's map store")
    try:
        sources = ([from_rover_map(m, args.limit) for m in args.map] +
                   [from_archive(ref, args.archive, args.mirror, args.pulled, args.limit) for ref in refs])
    except LookupError as e:
        ap.error(str(e))
    for src in sources:                      # what is not the lab's says so (robo-control#137)
        if src.rover_copy:
            print(f"{src.map_id}: from {src.origin}, a copy of the rover's map store (pull-maps), not the lab's map "
                  f"archive: {ROVER_COPY_NOTE}", flush=True)
        elif src.pulled:
            print(f"{src.map_id}: {src.pulled} of its {len(src.keyframes)} pictures from the pulled maps in {args.pulled}, "
                  f"a copy of the rover's map store, not the lab's keyframe mirror: {ROVER_COPY_NOTE}", flush=True)
    model = CachedModel(args.cache, (args.quiet_from, args.quiet_to), host=args.host, model=args.model,
                        num_ctx=args.num_ctx, keep_alive="2m")
    try:
        for rule in args.rules.split(","):
            for src in sources:
                ev = replay(src, rule, model, args.out, args.pair_check_per_min)
                print(f"{src.map_id} {rule}: {ev['keyframes']} keyframes ({src.missing} without a picture), {ev['published']} published, "
                      f"driven_over {ev['driven_over']}, on_free {ev['on_free']}, names {ev['per_name']}", flush=True)
    except StopForGpu as e:
        print(f"stopped: {e}; {model.asked} frames asked this run, {model.hits} from the cache", file=sys.stderr)
        return 3
    print(f"model asked {model.asked} times ({sum(model.model_seconds):.0f} s), {model.hits} replies from the cache")
    return 0


if __name__ == "__main__":
    sys.exit(main())
