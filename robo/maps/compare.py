"""Comparing two archived maps: alignment, agreement of walls, objects, area and path, and a side-by-side picture.

**Alignment** maps map A's frame onto map B's, a rigid transform p_B = R(theta) p_A + t.

- `home`: both maps began on the home marker (`began_at_home`), whose centre is the origin of each and whose centre
  line is +x, so the frames already agree: the identity. Nothing is searched.
- `search`: otherwise, and when asked. Walls (occupancy >= 1.0 log-odds) of A are rotated in 2 degree steps and
  correlated with a blurred raster of B's walls (cv2.matchTemplate, 10 cm cells, any overlap); the five best poses are
  refined at the map's own cell size by hill-climbing the mean distance from A's wall cells to B's nearest wall cell
  (distance transform); the best refined pose wins. The score and how close the runner-up came are reported.
- `none`: the identity, for two maps the caller knows share a frame.

Limits: a rigid 2-D fit of walls only. A map that drifted (bent) will agree well only in part. Two rooms that are
alike (a square, a corridor) can fit in several ways; `ambiguity` near 1.0 says a second pose was almost as good, and
`confidence` is "low" when the fit is poor or ambiguous. Floor and unknown cells play no part in the fit, so two maps of
different parts of the same place give a weak, possibly false fit; "low" says so. No scale, no non-rigid warp.

**Agreement.** For each wall cell of A (inside B's known area) the distance, in cells, to the nearest wall cell of B
after alignment, and the share within 1, 2 and 5 cells; the same from B to A. Wall cells outside the other map's known
area are counted separately (they are not disagreement: the other map never looked there).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np
from PIL import Image, ImageDraw

from robo.maps import grid, render
from robo.maps.grid import Layer
from robo.maps.store import Archive

COARSE_M = 0.10
ANGLE_STEP_DEG = 2.0
CAP_CELLS = 6.0
OBJECT_LINES = 12      # objects listed per group in the table
MATCH_M = 0.6         # objects of the same label closer than this (after alignment) are the same object


@dataclass
class Loaded:
    robot: str
    map_id: str
    meta: dict
    layers: dict[str, Layer]
    runs: list[dict]
    cell_m: float
    walls_m: np.ndarray = field(default=None)       # (n, 2) cell centres in metres

    @property
    def label(self) -> str:
        return f"{self.robot}/{self.map_id}#{self.meta.get('seq')}"


@dataclass
class Transform:
    theta: float = 0.0
    tx: float = 0.0
    ty: float = 0.0
    method: str = "none"
    score: float | None = None          # mean distance, in cells, from A's wall cells to B's nearest wall, capped
    ambiguity: float | None = None      # runner-up's score over the best's (a mean distance: nearer 1 = less sure)
    confidence: str = ""
    note: str = ""

    def apply(self, pts: np.ndarray) -> np.ndarray:
        c, s = math.cos(self.theta), math.sin(self.theta)
        return np.stack([c * pts[:, 0] - s * pts[:, 1] + self.tx, s * pts[:, 0] + c * pts[:, 1] + self.ty], axis=1)

    def inverse(self) -> "Transform":
        c, s = math.cos(-self.theta), math.sin(-self.theta)
        return Transform(-self.theta, -(c * self.tx - s * self.ty), -(s * self.tx + c * self.ty), self.method,
                         self.score, self.ambiguity, self.confidence, self.note)


# ---------------------------------------------------------------------------------------------------- loading
def resolve(archive: Archive, ref: str) -> tuple[str, str, int | None]:
    """`[robot/]map[@snapshot]` to (robot, map_id, snapshot or None); a map id may be given by a unique prefix, or a
    unique piece of it."""
    snap = None
    if "@" in ref:
        ref, _, n = ref.partition("@")
        snap = int(n)
    robot = None
    if "/" in ref:
        robot, _, ref = ref.partition("/")
    cands = [(r, m) for r, m in archive.all_maps() if (robot is None or r == robot)]
    exact = [c for c in cands if c[1] == ref]
    pick = exact or [c for c in cands if c[1].startswith(ref)] or [c for c in cands if ref in c[1]]
    if len(pick) != 1:
        raise LookupError(f"{ref!r}: " + ("no such map in the archive" if not pick else
                                          "more than one map matches: " + ", ".join(f"{r}/{m}" for r, m in pick[:6])))
    return pick[0][0], pick[0][1], snap


def load(archive: Archive, ref: str, snapshot: int | None = None) -> Loaded:
    robot, map_id, snap = resolve(archive, ref)
    snap = snapshot if snapshot is not None else snap
    if snap is None:
        snap = archive.latest_seq(robot, map_id)
    if snap is None:
        raise LookupError(f"{robot}/{map_id} has no snapshot")
    meta, layers = archive.read_snapshot(robot, map_id, snap)
    mm = archive.map_meta(robot, map_id)
    meta = {**meta, "home": {**(meta.get("home") or {}),
                             **({"began_at_home": mm["began_at_home"]} if mm.get("began_at_home") is not None else {})}}
    return load_from(robot, map_id, meta, layers, archive.runs(robot, map_id))


def load_from(robot: str, map_id: str, meta: dict, layers: dict[str, Layer], runs: list[dict]) -> Loaded:
    cell = meta.get("cell_m") or 0.05
    w = grid.wall_cells(layers)
    return Loaded(robot, map_id, meta, layers, runs, cell, (w.astype(np.float64) + 0.5) * cell)


# ---------------------------------------------------------------------------------------------------- distance fields
class WallField:
    """Distance (in cells) to the nearest wall cell of a map, and which cells it knows."""

    def __init__(self, layers: dict[str, Layer], cell_m: float, pad: int = 12) -> None:
        self.cell_m = cell_m
        occ = grid.occupancy(layers)
        self.ok = occ is not None and occ.arr.size > 0
        if not self.ok:
            return
        self.x0, self.y0 = occ.x0 - pad, occ.y0 - pad
        h, w = occ.arr.shape
        self.nx, self.ny = w + 2 * pad, h + 2 * pad
        walls = np.zeros((self.nx, self.ny), np.uint8)
        known = np.zeros((self.nx, self.ny), bool)
        walls[pad:pad + w, pad:pad + h] = (occ.arr >= grid.WALL_RAW).T
        known[pad:pad + w, pad:pad + h] = (occ.arr != occ.unknown).T
        self.known = known
        self.dt = cv2.distanceTransform(np.where(walls > 0, 0, 255).astype(np.uint8), cv2.DIST_L2, 3) \
            if walls.any() else np.full((self.nx, self.ny), 99.0, np.float32)

    def lookup(self, pts_m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """(distance in cells, known) at each point, 99 and False outside the field."""
        ix = np.floor(pts_m[:, 0] / self.cell_m).astype(int) - self.x0
        iy = np.floor(pts_m[:, 1] / self.cell_m).astype(int) - self.y0
        inside = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        d = np.full(len(pts_m), 99.0)
        k = np.zeros(len(pts_m), bool)
        d[inside] = self.dt[ix[inside], iy[inside]]
        k[inside] = self.known[ix[inside], iy[inside]]
        return d, k


# ---------------------------------------------------------------------------------------------------- alignment
def _raster(pts: np.ndarray, origin: np.ndarray, shape: tuple[int, int], res: float, blur: float) -> np.ndarray:
    img = np.zeros(shape, np.float32)
    ij = np.floor((pts - origin) / res).astype(int)
    ok = (ij[:, 0] >= 0) & (ij[:, 0] < shape[0]) & (ij[:, 1] >= 0) & (ij[:, 1] < shape[1])
    img[ij[ok, 0], ij[ok, 1]] = 1.0
    return cv2.GaussianBlur(img, (0, 0), blur) if blur > 0 else img


def _refine(a_pts: np.ndarray, field_b: WallField, start: Transform, cell_m: float) -> tuple[Transform, float]:
    def cost(th: float, tx: float, ty: float) -> float:
        d, _ = field_b.lookup(Transform(th, tx, ty).apply(a_pts))
        return float(np.minimum(d, CAP_CELLS).mean())

    best = (cost(start.theta, start.tx, start.ty), start.theta, start.tx, start.ty)
    step_t, step_a = 4 * cell_m, math.radians(2.0)
    while step_t >= cell_m / 2:
        improved = True
        while improved:
            improved = False
            c0, th, tx, ty = best
            for dth, dx, dy in ((step_a, 0, 0), (-step_a, 0, 0), (0, step_t, 0), (0, -step_t, 0), (0, 0, step_t),
                                (0, 0, -step_t)):
                c = cost(th + dth, tx + dx, ty + dy)
                if c < best[0] - 1e-6:
                    best, improved = (c, th + dth, tx + dx, ty + dy), True
        step_t, step_a = step_t / 2, step_a / 2
    return Transform(best[1], best[2], best[3]), best[0]


def search_alignment(a: Loaded, b: Loaded, max_points: int = 4000) -> Transform:
    t = Transform(method="search")
    if len(a.walls_m) < 20 or len(b.walls_m) < 20:
        t.confidence, t.note = "low", "too few wall cells in one of the maps to align them"
        t.method = "none"
        return t
    rng = np.random.default_rng(0)
    a_pts = a.walls_m if len(a.walls_m) <= max_points else a.walls_m[rng.choice(len(a.walls_m), max_points, replace=False)]
    field_b = WallField(b.layers, b.cell_m)
    # coarse: correlate blurred rasters over all rotations and every overlap
    res = COARSE_M
    bmin, bmax = b.walls_m.min(axis=0), b.walls_m.max(axis=0)
    ext_a = float(np.linalg.norm(np.ptp(a_pts, axis=0))) + 1.0
    fmin = bmin - ext_a
    fshape = tuple(int(math.ceil((bmax[i] + ext_a - fmin[i]) / res)) + 1 for i in (0, 1))
    if fshape[0] * fshape[1] > 4_000_000:
        t.confidence, t.note = "low", "the maps are too large to search at this resolution"
        t.method = "none"
        return t
    fb = _raster(b.walls_m, fmin, fshape, res, 1.0)
    cands: list[tuple[float, float, float, float]] = []   # (normalised correlation, theta, tx, ty)
    for k in range(int(360 / ANGLE_STEP_DEG)):
        th = math.radians(k * ANGLE_STEP_DEG)
        c, s = math.cos(th), math.sin(th)
        q = np.stack([c * a_pts[:, 0] - s * a_pts[:, 1], s * a_pts[:, 0] + c * a_pts[:, 1]], axis=1)
        qmin = q.min(axis=0)
        tshape = tuple(int(math.ceil((q.max(axis=0)[i] - qmin[i]) / res)) + 1 for i in (0, 1))
        if tshape[0] >= fshape[0] or tshape[1] >= fshape[1]:
            continue
        ta = _raster(q, qmin, tshape, res, 0.0)
        r = cv2.matchTemplate(fb, ta, cv2.TM_CCORR) / max(1.0, float(ta.sum()))
        for _ in range(2):
            u, v = np.unravel_index(int(np.argmax(r)), r.shape)
            cands.append((float(r[u, v]), th, float(fmin[0] + u * res - qmin[0]), float(fmin[1] + v * res - qmin[1])))
            r[max(0, u - 6):u + 7, max(0, v - 6):v + 7] = -1
    cands.sort(reverse=True)
    picked: list[tuple[float, float, float, float]] = []
    for c in cands:
        if all(abs(c[2] - p[2]) + abs(c[3] - p[3]) > 0.6 or abs(math.degrees(c[1] - p[1])) > 6 for p in picked):
            picked.append(c)
        if len(picked) == 5:
            break
    refined = []
    for _, th, tx, ty in picked:
        tr, cost = _refine(a_pts, field_b, Transform(th, tx, ty), a.cell_m)
        refined.append((cost, tr))
    refined.sort(key=lambda x: x[0])
    best_cost, best = refined[0]
    best.method, best.score = "search", round(best_cost, 3)
    # a runner-up is only a rival when it is a different pose
    rivals = [c for c, tr in refined[1:] if abs(tr.tx - best.tx) + abs(tr.ty - best.ty) > 0.5
              or abs(math.degrees(tr.theta - best.theta)) > 8]
    eps = 0.05                      # cells: two perfect fits are as ambiguous as two equal ones
    best.ambiguity = round((best_cost + eps) / (rivals[0] + eps), 3) if rivals else None
    best.confidence = "ok"
    if best_cost > 2.5:
        best.confidence, best.note = "low", "the best fit is poor: the maps may show different places, or one drifted"
    elif best.ambiguity is not None and best.ambiguity > 0.85:
        best.confidence, best.note = "low", "another pose fits almost as well: the place may be symmetric"
    return best


def align(a: Loaded, b: Loaded, mode: str = "auto") -> Transform:
    if mode == "none":
        return Transform(method="none", confidence="given", note="the identity, as asked")
    home_a = (a.meta.get("home") or {}).get("began_at_home")
    home_b = (b.meta.get("home") or {}).get("began_at_home")
    if mode == "home" or (mode == "auto" and home_a and home_b):
        note = "" if (home_a and home_b) else "forced: at least one map is not known to have begun at home"
        return Transform(method="home", confidence="ok" if not note else "low", note=note)
    return search_alignment(a, b)


# ---------------------------------------------------------------------------------------------------- agreement
def agreement(a: Loaded, b: Loaded, tr: Transform) -> dict:
    """Wall cells of `a` against the walls of `b` under `tr` (A's frame to B's): counts and shares within 1, 2, 5 cells."""
    fb = WallField(b.layers, b.cell_m)
    out = {"walls": int(len(a.walls_m)), "in_known": 0, "outside_known": 0, "within": {}}
    if not fb.ok or not len(a.walls_m):
        out["within"] = {str(k): None for k in (1, 2, 5)}
        return out
    d, known = fb.lookup(tr.apply(a.walls_m))
    out["in_known"], out["outside_known"] = int(known.sum()), int((~known).sum())
    dk = d[known]
    for k in (1, 2, 5):
        out["within"][str(k)] = round(float((dk <= k).mean()), 3) if len(dk) else None
    return out


def match_objects(a: Loaded, b: Loaded, tr: Transform) -> dict:
    ao, bo = a.meta.get("objects", []), b.meta.get("objects", [])
    pa = tr.apply(np.array([[o["x_m"], o["y_m"]] for o in ao]).reshape(-1, 2))
    both, used, used_a = [], set(), set()
    for i, o in enumerate(ao):
        best = None
        for j, p in enumerate(bo):
            if j in used or p["label"].strip().lower() != o["label"].strip().lower():
                continue
            dist = math.hypot(pa[i][0] - p["x_m"], pa[i][1] - p["y_m"])
            if dist <= MATCH_M and (best is None or dist < best[0]):
                best = (dist, j)
        if best:
            used.add(best[1])
            used_a.add(i)
            both.append({"label": o["label"], "a": (o["x_m"], o["y_m"]), "b": (bo[best[1]]["x_m"], bo[best[1]]["y_m"]),
                         "dist_m": round(best[0], 2)})
    only_a = [o for i, o in enumerate(ao) if i not in used_a]
    only_b = [p for j, p in enumerate(bo) if j not in used]
    return {"both": both, "only_a": [{"label": o["label"], "x_m": o["x_m"], "y_m": o["y_m"]} for o in only_a],
            "only_b": [{"label": o["label"], "x_m": o["x_m"], "y_m": o["y_m"]} for o in only_b]}


def path_length(m: Loaded) -> dict:
    runs = [r for r in m.runs if r.get("path_m") is not None]
    sts = sorted(m.meta.get("stations", []), key=lambda s: s["id"])
    poly = sum(math.hypot(q["x"] - p["x"], q["y"] - p["y"]) for p, q in zip(sts, sts[1:]))
    return {"runs": len(m.runs), "driven_m": round(sum(r["path_m"] for r in runs), 1) if runs else None,
            "station_polyline_m": round(poly, 1)}


def known_overlap_m2(a: Loaded, b: Loaded, tr: Transform) -> float:
    fb = WallField(b.layers, b.cell_m)
    ka = grid.known_cells(a.layers)
    if not fb.ok or not len(ka):
        return 0.0
    _, known = fb.lookup(tr.apply((ka.astype(np.float64) + 0.5) * a.cell_m))
    return round(float(known.sum()) * a.cell_m ** 2, 2)


def compare(a: Loaded, b: Loaded, mode: str = "auto") -> dict:
    tr = align(a, b, mode)
    sa, sb = grid.stats(a.layers, a.cell_m), grid.stats(b.layers, b.cell_m)
    return {
        "a": {"label": a.label, "time_utc": a.meta.get("time_utc"), "revision": a.meta.get("revision"),
              "kind": a.meta.get("kind"), "stats": sa, "path": path_length(a), "objects": len(a.meta.get("objects", [])),
              "stations": len(a.meta.get("stations", [])), "began_at_home": (a.meta.get("home") or {}).get("began_at_home")},
        "b": {"label": b.label, "time_utc": b.meta.get("time_utc"), "revision": b.meta.get("revision"),
              "kind": b.meta.get("kind"), "stats": sb, "path": path_length(b), "objects": len(b.meta.get("objects", [])),
              "stations": len(b.meta.get("stations", [])), "began_at_home": (b.meta.get("home") or {}).get("began_at_home")},
        "alignment": {"method": tr.method, "theta_deg": round(math.degrees(tr.theta), 2), "tx_m": round(tr.tx, 3),
                      "ty_m": round(tr.ty, 3), "score_cells": tr.score, "ambiguity": tr.ambiguity,
                      "confidence": tr.confidence, "note": tr.note},
        "known_overlap_m2": known_overlap_m2(a, b, tr),
        "walls_a_in_b": agreement(a, b, tr), "walls_b_in_a": agreement(b, a, tr.inverse()),
        "objects_match": match_objects(a, b, tr),
        "_transform": tr,
    }


def format_table(res: dict) -> str:
    a, b, al = res["a"], res["b"], res["alignment"]
    rows = [("", a["label"], b["label"]),
            ("snapshot time", (a["time_utc"] or "")[:19], (b["time_utc"] or "")[:19]),
            ("revision", a["revision"], b["revision"]),
            ("known area m2", a["stats"]["known_m2"], b["stats"]["known_m2"]),
            ("free area m2", a["stats"]["free_m2"], b["stats"]["free_m2"]),
            ("occupied area m2", a["stats"]["occupied_m2"], b["stats"]["occupied_m2"]),
            ("free next to unknown m2", a["stats"]["unknown_border_m2"], b["stats"]["unknown_border_m2"]),
            ("stations", a["stations"], b["stations"]),
            ("runs", a["path"]["runs"], b["path"]["runs"]),
            ("path driven m", a["path"]["driven_m"], b["path"]["driven_m"]),
            ("path through stations m", a["path"]["station_polyline_m"], b["path"]["station_polyline_m"]),
            ("objects", a["objects"], b["objects"]),
            ("began at home", a["began_at_home"], b["began_at_home"])]
    w0 = max(len(str(r[0])) for r in rows)
    w1 = max(len(str(r[1])) for r in rows)
    lines = [f"{str(r[0]):<{w0}}  {str(r[1]):>{w1}}  {str(r[2])}" for r in rows]
    lines.append("")
    lines.append(f"alignment: {al['method']} (A to B: turn {al['theta_deg']} deg, shift {al['tx_m']}, {al['ty_m']} m)"
                 + (f", fit {al['score_cells']} cells mean, ambiguity {al['ambiguity']}" if al["score_cells"] is not None else "")
                 + f", confidence {al['confidence'] or 'n/a'}" + (f": {al['note']}" if al["note"] else ""))
    lines.append(f"known area in both: {res['known_overlap_m2']} m2")
    for name, key in (("A walls against B", "walls_a_in_b"), ("B walls against A", "walls_b_in_a")):
        g = res[key]
        w = g["within"]
        pct = lambda k: "n/a" if w.get(k) is None else f"{100 * w[k]:.0f}%"
        lines.append(f"{name}: {g['walls']} wall cells, {g['in_known']} where the other map knows the floor; "
                     f"within 1 cell {pct('1')}, 2 cells {pct('2')}, 5 cells {pct('5')}; "
                     f"{g['outside_known']} in places the other map never saw")
    om = res["objects_match"]
    lines.append(f"objects: {len(om['both'])} in both, {len(om['only_a'])} only in A, {len(om['only_b'])} only in B")
    for tag, items, fmt in (("both  ", om["both"], lambda o: f"{o['label']}  (moved {o['dist_m']} m)"),
                            ("only A", om["only_a"], lambda o: f"{o['label']} at ({o['x_m']:.2f}, {o['y_m']:.2f})"),
                            ("only B", om["only_b"], lambda o: f"{o['label']} at ({o['x_m']:.2f}, {o['y_m']:.2f})")):
        lines += [f"  {tag} {fmt(o)}" for o in items[:OBJECT_LINES]]
        if len(items) > OBJECT_LINES:
            lines.append(f"  {tag} ... and {len(items) - OBJECT_LINES} more (--json has them all)")
    return "\n".join(lines)


# ---------------------------------------------------------------------------------------------------- picture
def overlay_image(a: Loaded, b: Loaded, tr: Transform) -> Image.Image:
    """B's frame: B's walls orange, A's (moved onto B) blue, both dark green; the stations' paths in the same colours."""
    cell = b.cell_m
    a_walls = tr.apply(a.walls_m) if len(a.walls_m) else np.zeros((0, 2))
    pts = [np.array([[0.0, 0.0]])]
    for w in (a_walls, b.walls_m):
        if len(w):
            pts.append(w)
    a_st = tr.apply(np.array([[s["x"], s["y"]] for s in a.meta.get("stations", [])]).reshape(-1, 2))
    for s in (a_st, np.array([[s["x"], s["y"]] for s in b.meta.get("stations", [])]).reshape(-1, 2)):
        if len(s):
            pts.append(s)
    allp = np.concatenate(pts)
    view = render.View.fit((allp[:, 0].min(), allp[:, 1].min(), allp[:, 0].max(), allp[:, 1].max()), cell)
    arr = np.full((view.nx, view.ny, 3), 255, np.uint8)

    def mark(w: np.ndarray) -> np.ndarray:
        m = np.zeros((view.nx, view.ny), bool)
        if len(w):
            ix = np.floor((w[:, 0] - view.xmin) / cell).astype(int)
            iy = np.floor((w[:, 1] - view.ymin) / cell).astype(int)
            ok = (ix >= 0) & (ix < view.nx) & (iy >= 0) & (iy < view.ny)
            m[ix[ok], iy[ok]] = True
        return cv2.dilate(m.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool) if view.f == 1 else m
    ma, mb = mark(a_walls), mark(b.walls_m)
    arr[mb] = (230, 120, 20)
    arr[ma] = (30, 90, 220)
    arr[ma & mb] = (20, 120, 60)
    pic = Image.fromarray(arr, "RGB")
    if view.f > 1:
        pic = pic.resize(view.size, Image.NEAREST)
    d = ImageDraw.Draw(pic, "RGBA")
    fnt = render.font(13)
    for loaded, pts_m, col in ((b, None, (230, 120, 20)), (a, tr, (30, 90, 220))):
        sts = sorted(loaded.meta.get("stations", []), key=lambda s: s["id"])
        xy = np.array([[s["x"], s["y"]] for s in sts]).reshape(-1, 2)
        if pts_m is not None and len(xy):
            xy = pts_m.apply(xy)
        px = [view.px(x, y) for x, y in xy]
        if len(px) > 1:
            d.line(px, fill=col + (200,), width=2)
    render.draw_origin(d, view, (a.meta.get("home") or {}).get("began_at_home") and (b.meta.get("home") or {}).get("began_at_home"))
    render.draw_scale_bar(d, view, fnt)
    head = Image.new("RGB", (pic.width, pic.height + 24), (255, 255, 255))
    head.paste(pic, (0, 24))
    ImageDraw.Draw(head).text((6, 4), "overlay in B's frame: B orange, A blue, both green", font=render.font(14), fill=render.TEXT_RGB)
    return head


def side_by_side(a: Loaded, b: Loaded, res: dict) -> Image.Image:
    panels = [render.render(a.meta | {"robot": a.robot, "map_id": a.map_id}, a.layers),
              render.render(b.meta | {"robot": b.robot, "map_id": b.map_id}, b.layers),
              overlay_image(a, b, res["_transform"])]
    h = max(p.height for p in panels)
    panels = [p if p.height == h else p.resize((round(p.width * h / p.height), h), Image.LANCZOS) for p in panels]
    al = res["alignment"]
    foot = 38
    out = Image.new("RGB", (sum(p.width for p in panels) + 8 * (len(panels) - 1), h + foot), (255, 255, 255))
    x = 0
    for p in panels:
        out.paste(p, (x, 0))
        x += p.width + 8
    g1, g2 = res["walls_a_in_b"]["within"], res["walls_b_in_a"]["within"]
    f = lambda v: "n/a" if v is None else f"{100 * v:.0f}%"
    ImageDraw.Draw(out).text((6, h + 4), (
        f"alignment {al['method']} ({al['confidence'] or 'n/a'}), A to B turn {al['theta_deg']} deg shift "
        f"({al['tx_m']}, {al['ty_m']}) m   walls within 1/2/5 cells: A in B {f(g1['1'])}/{f(g1['2'])}/{f(g1['5'])}, "
        f"B in A {f(g2['1'])}/{f(g2['2'])}/{f(g2['5'])}"), font=render.font(14), fill=render.TEXT_RGB)
    ImageDraw.Draw(out).text((6, h + 20), (
        f"known area A {res['a']['stats']['known_m2']} m2, B {res['b']['stats']['known_m2']} m2, both {res['known_overlap_m2']} m2   "
        f"objects in both {len(res['objects_match']['both'])}, only A {len(res['objects_match']['only_a'])}, "
        f"only B {len(res['objects_match']['only_b'])}"), font=render.font(14), fill=render.TEXT_RGB)
    return out
