"""Staged decisions for the explore director, from the maps the rover saved (docs/director.md, "Evidence").

The rover does not publish candidates yet, so this stands in for its explorer: it reads a saved map revision, finds the frontiers
(free floor next to unknown) with a simple finder over the tiles, plans a way to each over the floor kept clear of the
body, and builds the `ExploreCandidates` the mapper would offer. The way is the finder's own (a Dijkstra over the
cleared cells), not the rover's planner; the rover's "own choice" is taken as the nearest by way, which is what its
explorer does (rover-bot docs/slam.md, "Exploring").

What is real: the tiles, the stations (the path driven) and the rover's last pose of each revision. What is made up,
and labelled so in `Scenario.made_up`: the tries and stops of the earlier legs, and the objects (the saved maps hold no
labelled objects).

Where a revision is read (robo-control#137, "Streams, not file copies"): from the lab's map archive by default
(`$ROBO_MAPS_DIR`, else `~/rover-data/map-archive`), the `imported` snapshot of the rover's `rev-N`
(`robo.maps.importer.revision_snapshots`; `python -m robo.maps import <maps>/<map id> --revisions` puts every revision
there). The archive's own `saved` snapshots are not used: they carry the grid's revision, not the rover's `rev-N`, and are
thinned. A revision the archive lacks is read from a copy of the rover's map store (`pull-maps`' `~/rover-data/maps`,
`<maps>/<map id>/rev-N/{manifest,tiles.rvmap}`, rover-bot pi/slam/map_dir.hpp and map_store.hpp), and a line on stderr
says so; so does a copy named (`root=`). The two give the same staging: the snapshot's grid is put back on the tile grid
the rover's file had, the stations and last pose are the manifest's.
"""
from __future__ import annotations

import heapq
import math
import os
import struct
import sys
import zipfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

import robo_v1_pb2 as pb
from robo.director.brief import Obj, Past

MAPS = Path.home() / "rover-data" / "maps"          # a copy of the rover's map store (pull-maps): the fallback
ARCHIVE = Path(os.environ.get("ROBO_MAPS_DIR") or Path.home() / "rover-data" / "map-archive")   # the lab's map archive
ROBOT = "rover"
SOURCE_ARCHIVE, SOURCE_PULLED = "archive", "pulled-map"
ROVER_COPY_NOTE = "the fallback until rover-bot#163 step 10 retires pull-maps (robo-control#137)"
FREE_RAW, OCC_RAW = -8, 24
BODY_CLEAR_M = 0.15            # a cell the way may use is at least this far from an occupied cell (rover: 0.10 + 0.08)
MIN_FRONTIER_CELLS = 6         # a frontier shorter than this (0.3 m) is noise
HEADER = struct.Struct("<8sIfIIQ")
RECORD = struct.Struct("<iiQ")


@dataclass
class SavedMap:
    map_id: str
    rev: int
    cell_m: float
    occ: np.ndarray            # raw int8 [cell y - y0, cell x - x0]
    x0: int                    # the cell coordinates of occ[0, 0]
    y0: int
    stations: list[tuple[int, float, float, float]]      # id, x, y, heading
    last_pose: tuple[float, float, float]
    source: str = SOURCE_PULLED                          # SOURCE_ARCHIVE or SOURCE_PULLED
    origin: str = ""                                     # rover/<map>@<snapshot>, or the revision's directory


_said: set[tuple] = set()


def note(text: str) -> None:
    """Say once (per process) on stderr where a revision came from when it is not the lab's map archive."""
    if text not in _said:
        _said.add(text)
        print(f"director staging: {text}", file=sys.stderr, flush=True)


def load(map_id: str, rev: int, root: Path | None = None, archive: Path | None = None) -> SavedMap:
    """Saved revision `rev` of `map_id`: from the lab's map archive (`archive`, default ARCHIVE), else from the pulled
    maps (MAPS), saying so. `root` names a copy of the rover's map store to read instead of the archive (said too)."""
    if root is not None:
        m = load_pulled(map_id, rev, Path(root))
        note(f"{map_id} rev-{rev}: from {m.origin}, a copy of the rover's map store (pull-maps) named, not the lab's "
             f"map archive: {ROVER_COPY_NOTE}")
        return m
    archive = Path(archive) if archive is not None else ARCHIVE
    m, why = _from_archive(map_id, rev, archive)
    if m is not None:
        return m
    m = load_pulled(map_id, rev, MAPS)
    note(f"{map_id} rev-{rev}: {why}; read from {m.origin}, a copy of the rover's map store (pull-maps): {ROVER_COPY_NOTE}")
    note(f"{map_id}: to put its revisions in the archive: python -m robo.maps --archive {archive} import "
         f"{MAPS / map_id} --revisions")
    return m


def load_archive(map_id: str, rev: int, archive: Path | None = None, robot: str = ROBOT) -> SavedMap | None:
    """Revision `rev` as the lab's map archive keeps it (the `imported` snapshot of the rover's `rev-N`), or None when
    the archive has no snapshot of that revision, or one it cannot read."""
    return _from_archive(map_id, rev, Path(archive) if archive is not None else ARCHIVE, robot)[0]


def _from_archive(map_id: str, rev: int, archive: Path, robot: str = ROBOT) -> tuple[SavedMap | None, str]:
    """(the revision from the archive, or None and why not)."""
    from robo.maps.importer import TILE, revision_snapshots
    from robo.maps.store import Archive, valid_name

    missing = f"not in the lab's map archive ({archive})"
    arch = Archive(archive)
    if not valid_name(map_id) or not arch.map_dir(robot, map_id).is_dir():
        return None, missing
    seq = revision_snapshots(arch, robot, map_id).get(rev)
    if seq is None:
        return None, missing
    try:
        meta, layers = arch.read_snapshot(robot, map_id, seq)
        occ = layers["occupancy"]
        # the archive keeps the grid cut to its known cells; put it back on the tiles the rover's file had, so the
        # finder (a cell past the array's edge counts as neither free nor unknown) sees what it saw there. A tile with
        # nothing known in it is not kept, so not put back; the picture draws known cells only and is the same either way
        side = int(meta.get("tile_cells") or TILE)
        h, w = occ.arr.shape
        x0, y0 = (occ.x0 // side) * side, (occ.y0 // side) * side
        x1, y1 = -(-(occ.x0 + w) // side) * side, -(-(occ.y0 + h) // side) * side
        cells = np.zeros((y1 - y0, x1 - x0), dtype=np.int8)
        cells[occ.y0 - y0:occ.y0 - y0 + h, occ.x0 - x0:occ.x0 - x0 + w] = occ.arr.astype(np.int8)
        pose = meta.get("pose") or {}
        stations = [(int(s["id"]), float(s["x"]), float(s["y"]), float(s["yaw"])) for s in meta.get("stations", [])]
        last = (float(pose.get("x", 0.0)), float(pose.get("y", 0.0)), float(pose.get("yaw", 0.0)))
        cell_m = float(meta["cell_m"])
    except (OSError, ValueError, KeyError, TypeError, EOFError, zipfile.BadZipFile) as e:
        return None, (f"the lab's map archive has it ({robot}/{map_id}@{seq}) but it cannot be read "
                      f"({type(e).__name__}: {e})")
    return SavedMap(map_id, rev, cell_m, cells, x0, y0, stations, last, SOURCE_ARCHIVE, f"{robot}/{map_id}@{seq}"), ""


def archive_revisions(map_id: str, archive: Path | None = None, robot: str = ROBOT) -> list[int]:
    """The rover's revisions of `map_id` the archive holds (`rev-N`), in order."""
    from robo.maps.importer import revision_snapshots
    from robo.maps.store import Archive, valid_name

    arch = Archive(Path(archive) if archive is not None else ARCHIVE)
    if not valid_name(map_id) or not arch.map_dir(robot, map_id).is_dir():
        return []
    return sorted(revision_snapshots(arch, robot, map_id))


def saved_revisions(map_id: str, archive: Path | None = None, root: Path | None = None) -> list[int]:
    """The revisions of `map_id` to stage: the archive's and, for any it lacks, the pulled maps' (`root` alone when
    named); load() says where each one is read from."""
    pulled = sorted(int(p.name[4:]) for p in ((root or MAPS) / map_id).glob("rev-*") if p.name[4:].isdigit())
    if root is not None:
        return pulled
    return sorted(set(archive_revisions(map_id, archive)) | set(pulled))


def load_pulled(map_id: str, rev: int, root: Path = MAPS) -> SavedMap:
    """Revision `rev` from a copy of the rover's map store (`<root>/<map id>/rev-N`)."""
    d = root / map_id / f"rev-{rev:09d}"
    raw = (d / "tiles.rvmap").read_bytes()
    magic, version, cell_m, side, count, _saved = HEADER.unpack_from(raw, 0)
    if magic != b"RVMAP\0\0\1" or version != 1 or side != 64:
        raise ValueError(f"{d}: not a version 1 map store file")
    tiles, at = {}, HEADER.size
    for _ in range(count):
        tx, ty, _r = RECORD.unpack_from(raw, at)
        tiles[(tx, ty)] = np.frombuffer(raw, dtype=np.int8, count=side * side, offset=at + RECORD.size).reshape(side, side)
        at += RECORD.size + side * side + 4
    txs, tys = [k[0] for k in tiles], [k[1] for k in tiles]
    occ = np.zeros(((max(tys) - min(tys) + 1) * side, (max(txs) - min(txs) + 1) * side), dtype=np.int8)
    for (tx, ty), cells in tiles.items():
        occ[(ty - min(tys)) * side:(ty - min(tys) + 1) * side, (tx - min(txs)) * side:(tx - min(txs) + 1) * side] = cells
    stations, last = [], (0.0, 0.0, 0.0)
    for line in (d / "manifest").read_text().splitlines():
        p = line.split()
        if p and p[0] == "station":
            stations.append((int(p[1]), float(p[2]), float(p[3]), float(p[4])))
        elif p and p[0] == "last_pose":
            last = (float(p[1]), float(p[2]), float(p[3]))
    return SavedMap(map_id, rev, float(cell_m), occ, min(txs) * side, min(tys) * side, stations, last, SOURCE_PULLED, str(d))


def _dilate(mask: np.ndarray, r: int) -> np.ndarray:
    out = np.zeros_like(mask)
    h, w = mask.shape
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy > r * r:
                continue
            ys, ye = max(0, dy), min(h, h + dy)
            xs, xe = max(0, dx), min(w, w + dx)
            out[ys:ye, xs:xe] |= mask[ys - dy:ye - dy, xs - dx:xe - dx]
    return out


@dataclass
class Frontier:
    x_m: float
    y_m: float
    size_m: float
    path_m: float
    reachable: bool


def frontiers(m: SavedMap, from_xy: tuple[float, float] | None = None) -> list[Frontier]:
    """The frontiers of the saved map and the way to each from the rover's last pose (or `from_xy`), over cells kept
    BODY_CLEAR_M from every occupied cell."""
    A = m.occ
    # "Unknown" for a frontier is a cell nobody has seen (0) or one the camera has not certified either way (between the
    # free and occupied thresholds): the rover's own explorer treats open floor it could not certify as left to see.
    free, occ, unknown = A <= FREE_RAW, A >= OCC_RAW, (A > FREE_RAW) & (A < OCC_RAW)
    h, w = A.shape
    near_unknown = np.zeros_like(unknown)
    near_unknown[1:, :] |= unknown[:-1, :]
    near_unknown[:-1, :] |= unknown[1:, :]
    near_unknown[:, 1:] |= unknown[:, :-1]
    near_unknown[:, :-1] |= unknown[:, 1:]
    rcells = max(1, round(BODY_CLEAR_M / m.cell_m))
    clear = free & ~_dilate(occ, rcells)
    fcell = free & near_unknown & ~_dilate(occ, max(1, rcells - 1))
    # cluster the frontier cells (8-connected)
    label = np.zeros((h, w), dtype=np.int32)
    clusters: list[list[tuple[int, int]]] = []
    for sy, sx in zip(*np.nonzero(fcell)):
        if label[sy, sx]:
            continue
        clusters.append([])
        label[sy, sx] = len(clusters)
        stack = [(sy, sx)]
        while stack:
            y, x = stack.pop()
            clusters[-1].append((y, x))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < h and 0 <= xx < w and fcell[yy, xx] and not label[yy, xx]:
                        label[yy, xx] = len(clusters)
                        stack.append((yy, xx))
    # the way: Dijkstra over cleared cells from the cell nearest the start
    sx_m, sy_m = from_xy if from_xy else (m.last_pose[0], m.last_pose[1])
    start = (round(sy_m / m.cell_m) - m.y0, round(sx_m / m.cell_m) - m.x0)
    dist = np.full((h, w), np.inf)
    ys, xs = np.nonzero(clear)
    if len(ys):
        k = int(np.argmin((ys - start[0]) ** 2 + (xs - start[1]) ** 2))
        seed = (int(ys[k]), int(xs[k]))
        dist[seed] = 0.0
        pq = [(0.0, seed)]
        while pq:
            dd, (y, x) = heapq.heappop(pq)
            if dd > dist[y, x]:
                continue
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    yy, xx = y + dy, x + dx
                    if (dy or dx) and 0 <= yy < h and 0 <= xx < w and (clear[yy, xx] or fcell[yy, xx]):
                        nd = dd + (1.4142 if dy and dx else 1.0)
                        if nd < dist[yy, xx]:
                            dist[yy, xx] = nd
                            heapq.heappush(pq, (nd, (yy, xx)))
    out = []
    for cells in clusters:
        if len(cells) < MIN_FRONTIER_CELLS:
            continue
        cy, cx = np.mean([c[0] for c in cells]), np.mean([c[1] for c in cells])
        y, x = min(cells, key=lambda c: (c[0] - cy) ** 2 + (c[1] - cx) ** 2)
        d = float(dist[y, x])
        ext = max(max(c[0] for c in cells) - min(c[0] for c in cells), max(c[1] for c in cells) - min(c[1] for c in cells)) + 1
        out.append(Frontier(round((x + m.x0 + 0.5) * m.cell_m, 3), round((y + m.y0 + 0.5) * m.cell_m, 3),
                            round(ext * m.cell_m, 2), round(d * m.cell_m, 2) if math.isfinite(d) else 0.0, math.isfinite(d)))
    # a stable order: by position (x south, then y east), so the ids do not follow the distance
    out.sort(key=lambda f: (round(f.x_m / 0.5), f.y_m))
    return out


@dataclass
class Scenario:
    name: str
    map_id: str
    rev: int
    msg: pb.ExploreCandidates
    trail: list[tuple[float, float]]
    objects: list[Obj] = field(default_factory=list)
    past: list[Past] = field(default_factory=list)
    saved: SavedMap | None = None
    made_up: str = ""                       # what in this scenario is not from the rover's data
    nearest: int = 0                        # the id of the nearest-by-way reachable candidate (the on-board rule)


def scenario(map_id: str, rev: int, *, name: str = "", wait_s: float = 8.0, time_limit_s: float = 600.0,
             tries: dict[int, tuple[int, int]] | None = None, objects: list[Obj] | None = None,
             past: list[Past] | None = None, made_up: str = "", elapsed_s: float | None = None,
             root: Path | None = None, archive: Path | None = None) -> Scenario:
    m = load(map_id, rev, root, archive)
    fr = frontiers(m)
    reach = [i for i, f in enumerate(fr, 1) if f.reachable]
    nearest = min(reach, key=lambda i: fr[i - 1].path_m) if reach else 0
    cands = [pb.ExploreCandidate(id=i, x_m=f.x_m, y_m=f.y_m, size_m=f.size_m, path_m=f.path_m if f.reachable else 0.0,
                                 reachable=f.reachable, tries=(tries or {}).get(i, (0, 0))[0],
                                 stops=(tries or {}).get(i, (0, 0))[1], own_choice=i == nearest)
             for i, f in enumerate(fr, 1)]
    path = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(m.stations, m.stations[1:]))
    msg = pb.ExploreCandidates(map_id=map_id, decision_id=len(past or []) + 1, wait_s=wait_s,
                               pose=pb.Pose2D(x_m=m.last_pose[0], y_m=m.last_pose[1], yaw_rad=m.last_pose[2]),
                               explore_time_s=round(path / 0.12 + 8.0 * len(m.stations), 1), path_m=round(path, 2),
                               limits=pb.ExploreLimits(time_limit_s=time_limit_s, speed_cap_mps=0.15,
                                                       director=pb.DIRECTOR_EXTERNAL), candidates=cands)
    if elapsed_s is not None:
        msg.explore_time_s = elapsed_s
    return Scenario(name or f"{map_id[4:]}/rev{rev}", map_id, rev, msg, [(s[1], s[2]) for s in m.stations],
                    objects or [], past or [], m, made_up, nearest)


MAP_A, MAP_B, MAP_C = "map-20261209-204438", "map-20261209-233059", "map-20261210-001119"
MADE_UP_HISTORY = "the tries and stops of earlier legs, and the earlier decisions, are made up"


def _past(*rows: tuple[int, float, int, str, str, str]) -> list[Past]:
    return [Past(i, ago, chosen, by, reason, outcome) for i, (ago, chosen, by, reason, outcome) in
            enumerate(((r[1], r[2], r[3], r[4], r[5]) for r in rows), 1)]


STAGED = ((MAP_A, range(34, 39)), (MAP_B, range(28, 33)), (MAP_C, range(23, 28)))     # the revisions staged


def all_scenarios(root: Path | None = None, archive: Path | None = None) -> list[Scenario]:
    """The staged decisions: every saved revision of three maps as the rover left it (real tiles, stations and pose;
    nothing made up beyond the stand-in finder), then variants of three of them with a made-up history or objects.
    Read from the lab's map archive (`archive`), else the pulled maps, saying so; `root`: a copy named (load())."""
    where = {"root": root, "archive": archive}
    out = [scenario(mid, rev, **where) for mid, revs in STAGED for rev in revs]
    # The nearest candidate has stopped the rover three times: does the model leave it alone?
    for mid, rev in ((MAP_B, 28), (MAP_A, 35), (MAP_C, 23)):
        near = scenario(mid, rev, **where).nearest
        out.append(scenario(mid, rev, name=f"{mid[4:]}/rev{rev} #{near} stopped 3x", tries={near: (3, 3)},
                            past=_past((1, 140.0, near, "on-board because late", "", "tried 1 -> 2, stopped 1 -> 2: stopped short"),
                                       (2, 95.0, near, "director", "closest and wide", "tried 2 -> 3, stopped 2 -> 3: stopped short"),
                                       (3, 40.0, near, "director", "closest", "tried 3, stopped 3: stopped short")),
                            made_up=MADE_UP_HISTORY, **where))
    # Objects the labeller might have found (made up: the saved maps hold none): one beside the nearest frontier, one
    # beside a far one.
    for mid, rev in ((MAP_B, 28), (MAP_C, 23), (MAP_A, 35)):
        base = scenario(mid, rev, **where)
        reach = [c for c in base.msg.candidates if c.reachable]
        if len(reach) < 2:
            continue
        near = next(c for c in reach if c.id == base.nearest)
        far = max(reach, key=lambda c: c.path_m)
        out.append(scenario(mid, rev, name=f"{mid[4:]}/rev{rev} objects",
                            objects=[Obj("office chair", near.x_m + 0.25, near.y_m + 0.1, 0.9),
                                     Obj("rolled-up rug", near.x_m - 0.2, near.y_m + 0.3, 0.7),
                                     Obj("open doorway", far.x_m + 0.2, far.y_m, 0.8)],
                            made_up="the three labelled objects are made up", **where))
    # Late in the run.
    out.append(scenario(MAP_B, 28, name=f"{MAP_B[4:]}/rev28 40 s left", elapsed_s=560.0, made_up="the time used is made up",
                        **where))
    return out


def sources(scenarios: list[Scenario]) -> dict[str, list[str]]:
    """Where the staged revisions were read from: {source: ["<map>/rev-N", ...]} (SOURCE_ARCHIVE, SOURCE_PULLED)."""
    out: dict[str, list[str]] = {}
    for sc in scenarios:
        key = f"{sc.map_id}/rev-{sc.rev}"
        if sc.saved is not None and key not in out.get(sc.saved.source, []):
            out.setdefault(sc.saved.source, []).append(key)
    return out


def available(archive: Path | None = None) -> bool:
    """Whether the staged revisions can be read here at all (the archive or the pulled maps)."""
    return all(rev in set(archive_revisions(mid, archive)) or (MAPS / mid / f"rev-{rev:09d}").is_dir()
               for mid, revs in STAGED for rev in revs)
