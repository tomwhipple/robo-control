"""Staged decisions for the explore director, from the maps the rover saved (docs/director.md, "Evidence").

The rover does not publish candidates yet, so this stands in for its explorer: it reads a saved map revision
(`<maps>/<map id>/rev-N/{manifest,tiles.rvmap}`, rover-bot pi/slam/map_dir.hpp and map_store.hpp), finds the frontiers
(free floor next to unknown) with a simple finder over the tiles, plans a way to each over the floor kept clear of the
body, and builds the `ExploreCandidates` the mapper would offer. The way is the finder's own (a Dijkstra over the
cleared cells), not the rover's planner; the rover's "own choice" is taken as the nearest by way, which is what its
explorer does (rover-bot docs/slam.md, "Exploring").

What is real: the tiles, the stations (the path driven) and the rover's last pose of each revision. What is made up,
and labelled so in `Scenario.made_up`: the tries and stops of the earlier legs, and the objects (the saved maps hold no
labelled objects).
"""
from __future__ import annotations

import heapq
import math
import struct
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

import robo_v1_pb2 as pb
from robo.director.brief import Obj, Past

MAPS = Path.home() / "rover-data" / "maps"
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


def load(map_id: str, rev: int, root: Path = MAPS) -> SavedMap:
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
    return SavedMap(map_id, rev, float(cell_m), occ, min(txs) * side, min(tys) * side, stations, last)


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
             root: Path = MAPS) -> Scenario:
    m = load(map_id, rev, root)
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


def all_scenarios(root: Path = MAPS) -> list[Scenario]:
    """The staged decisions: every saved revision of three maps as the rover left it (real tiles, stations and pose;
    nothing made up beyond the stand-in finder), then variants of three of them with a made-up history or objects."""
    out = [scenario(mid, rev, root=root) for mid, revs in ((MAP_A, range(34, 39)), (MAP_B, range(28, 33)),
                                                           (MAP_C, range(23, 28))) for rev in revs]
    # The nearest candidate has stopped the rover three times: does the model leave it alone?
    for mid, rev in ((MAP_B, 28), (MAP_A, 35), (MAP_C, 23)):
        near = scenario(mid, rev, root=root).nearest
        out.append(scenario(mid, rev, name=f"{mid[4:]}/rev{rev} #{near} stopped 3x", tries={near: (3, 3)},
                            past=_past((1, 140.0, near, "on-board because late", "", "tried 1 -> 2, stopped 1 -> 2: stopped short"),
                                       (2, 95.0, near, "director", "closest and wide", "tried 2 -> 3, stopped 2 -> 3: stopped short"),
                                       (3, 40.0, near, "director", "closest", "tried 3, stopped 3: stopped short")),
                            made_up=MADE_UP_HISTORY, root=root))
    # Objects the labeller might have found (made up: the saved maps hold none): one beside the nearest frontier, one
    # beside a far one.
    for mid, rev in ((MAP_B, 28), (MAP_C, 23), (MAP_A, 35)):
        base = scenario(mid, rev, root=root)
        reach = [c for c in base.msg.candidates if c.reachable]
        if len(reach) < 2:
            continue
        near = next(c for c in reach if c.id == base.nearest)
        far = max(reach, key=lambda c: c.path_m)
        out.append(scenario(mid, rev, name=f"{mid[4:]}/rev{rev} objects",
                            objects=[Obj("office chair", near.x_m + 0.25, near.y_m + 0.1, 0.9),
                                     Obj("rolled-up rug", near.x_m - 0.2, near.y_m + 0.3, 0.7),
                                     Obj("open doorway", far.x_m + 0.2, far.y_m, 0.8)],
                            made_up="the three labelled objects are made up", root=root))
    # Late in the run.
    out.append(scenario(MAP_B, 28, name=f"{MAP_B[4:]}/rev28 40 s left", elapsed_s=560.0, made_up="the time used is made up", root=root))
    return out
