"""Scores for "are these two objects one thing?" and the calibrator that turns them into one probability
(docs/labeller.md, "Seeing the same thing twice" and "Consolidation").

A **scorer** is a small named function of a pair of objects: it returns a float, or None when it has nothing to say
(no crop, no crossing rays, a model that was not asked). Scorers are registered by name (`register`); each has a
*cost class* (`cheap`: arithmetic on what the objects hold; `cached`: image features, computed once per pair of
views; `model`: a request to the vision model, budgeted). The calibrator is a logistic regression over the scorers'
values (`FEATURES` below makes each value into a number of order one): a missing score contributes nothing and
raises its own `missing` indicator, so a pair can be judged on whatever scores it has.

The weights are fitted offline on the hand-checked pairs (`tools/consolidation_fit.py`; `fit` here) and live in
`pair_weights.json` beside this file; `DEFAULT_WEIGHTS` below is the fallback so that a missing file never stops the
labeller. A later scorer (an embedding cosine, a decision model's P(yes)) is added with `register` and one
`FEATURES` entry, and a refit; the rules in merge.py do not change.

What the scorers see is `PairEvidence`: the two objects (merge.Track), the appearance verdict for them, the
calibrated geometry, and the model's answer if it was asked.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np

from robo.labeller import appearance, geometry

WEIGHTS_PATH = Path(__file__).with_name("pair_weights.json")
STITCH_OVERLAP = 0.6          # of the narrower box's bearing span
STITCH_ROWS = 0.5             # of the shorter box's rows
STITCH_SIZE = (0.6, 1.67)     # width ratio
STITCH_CAMERA_M = 0.4         # the camera hardly moved between the two keyframes
UNION_MAX_CHI2 = 10.0


@dataclass
class PairEvidence:
    a: object                     # merge.Track
    b: object
    verdict: appearance.Verdict
    names_ok: bool
    d2: float = float("inf")      # calibrated squared distance in sigmas (with the objects' size slack)
    dist: float = 0.0
    union_chi2: float | None = None
    stitch: int = 0
    coseen: float = 0.0
    vlm: float | None = None      # the model's log-odds that the crops show one thing, when it was asked
    extra: dict = field(default_factory=dict)


# -- the scorers ---------------------------------------------------------------------------------------------
CHEAP, CACHED, MODEL = "cheap", "cached", "model"
SCORERS: dict[str, tuple[Callable[[PairEvidence], float | None], str]] = {}


def register(name: str, cost: str = CHEAP):
    def deco(fn):
        SCORERS[name] = (fn, cost)
        return fn
    return deco


@register("inliers", CACHED)
def _inliers(e: PairEvidence) -> float | None:
    return None if e.verdict.kind == appearance.NO_CROP else float(e.verdict.inliers)


@register("colour", CACHED)
def _colour(e: PairEvidence) -> float | None:
    return None if e.verdict.kind == appearance.NO_CROP else float(e.verdict.colour)


@register("features_different", CACHED)
def _fdiff(e: PairEvidence) -> float | None:
    return 1.0 if e.verdict.kind == appearance.FEATURES_DIFFERENT else 0.0


@register("colour_agreement", CACHED)
def _colour_frac(e: PairEvidence) -> float | None:
    """The share of the two objects' views that find a view of the other with a similar colour signature (so an
    object that holds two different things does not match on one of them)."""
    va, vb = e.a.views, e.b.views
    if not va or not vb:
        return None
    ok = 0
    for x, ys in [(v, vb) for v in va] + [(v, va) for v in vb]:
        if min(appearance.colour_distance(x.colour, y.colour) for y in ys) <= appearance.COLOUR_SAME:
            ok += 1
    return ok / (len(va) + len(vb))


@register("size_ratio")
def _size_ratio(e: PairEvidence) -> float | None:
    """|log| of the ratio of the two objects' larger footprints (0: the same size)."""
    sa, sb = max(e.a.width_m, e.a.depth_m, 0.05), max(e.b.width_m, e.b.depth_m, 0.05)
    return abs(math.log(sa / sb))


@register("names_exact")
def _names_exact(e: PairEvidence) -> float | None:
    return 1.0 if e.a.name == e.b.name else 0.0


@register("distance_sigmas")
def _d2(e: PairEvidence) -> float | None:
    return None if math.isinf(e.d2) else float(e.d2)


@register("distance_m")
def _dist(e: PairEvidence) -> float | None:
    return float(e.dist)


@register("distance_in_sizes")
def _dist_rel(e: PairEvidence) -> float | None:
    size = max(0.25, e.a.width_m, e.b.width_m, e.a.depth_m, e.b.depth_m)
    return float(e.dist) / size


@register("union_rays")
def _union(e: PairEvidence) -> float | None:
    return e.union_chi2


@register("same_station_overlap")
def _stitch(e: PairEvidence) -> float | None:
    return float(e.stitch)


@register("coseen")
def _coseen(e: PairEvidence) -> float | None:
    return float(e.coseen)


@register("names")
def _names(e: PairEvidence) -> float | None:
    return 1.0 if e.names_ok else 0.0


@register("vlm", MODEL)
def _vlm(e: PairEvidence) -> float | None:
    return e.vlm


# -- numbers of order one for the calibrator ----------------------------------------------------------------
def _clip(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


# name -> (scorer, transform). A scorer that returns None gives 0 and sets the `<name>_missing` input.
FEATURES: dict[str, tuple[str, Callable[[float], float]]] = {
    "inliers": ("inliers", lambda v: _clip(v, 0, 30) / 10.0),
    "colour": ("colour", lambda v: v),
    "features_different": ("features_different", lambda v: v),
    "log_d2": ("distance_sigmas", lambda v: math.log1p(v) / 3.0),
    "distance_m": ("distance_m", lambda v: v),
    "dist_rel": ("distance_in_sizes", lambda v: _clip(v, 0, 6) / 3.0),
    "union": ("union_rays", lambda v: _clip(v, 0, UNION_MAX_CHI2) / 5.0),
    "stitch": ("same_station_overlap", lambda v: _clip(v, 0, 5) / 5.0),
    "coseen": ("coseen", lambda v: v),
    "names": ("names", lambda v: v),
    "names_exact": ("names_exact", lambda v: v),
    "colour_agreement": ("colour_agreement", lambda v: v),
    "size_ratio": ("size_ratio", lambda v: _clip(v, 0, 2.0)),
    "vlm": ("vlm", lambda v: _clip(v, -4.0, 4.0) / 2.0),
}
OPTIONAL = ("inliers", "colour", "union", "vlm", "log_d2", "colour_agreement")


def add_scorer(name: str, fn: Callable[[PairEvidence], float | None], cost: str = CACHED,
               transform: Callable[[float], float] = lambda v: v, optional: bool = True) -> None:
    """Make a new scorer a drop-in: register it and give the calibrator an input for it (`transform` makes its value a
    number of order one; `optional`: None is allowed and sets the input `<name>_missing`). An embedding cosine reads
    `e.a.views` / `e.b.views` (appearance.View: `crop_jpeg`, `kf`, `bearing`); tools/score_pairs.py --scorer NAME
    --module PKG.MODULE imports a module that calls this and scores it on the hand-checked pairs."""
    global OPTIONAL
    SCORERS[name] = (fn, cost)
    FEATURES[name] = (name, transform)
    if optional and name not in OPTIONAL:
        OPTIONAL = OPTIONAL + (name,)


def scores(e: PairEvidence, skip: tuple[str, ...] = ()) -> dict[str, float | None]:
    out = {}
    for name, (fn, cost) in SCORERS.items():
        out[name] = None if name in skip else fn(e)
    return out


def vector(sc: dict[str, float | None]) -> dict[str, float]:
    """The calibrator's inputs from the scorers' values."""
    x: dict[str, float] = {}
    for feat, (scorer, tf) in FEATURES.items():
        v = sc.get(scorer)
        x[feat] = 0.0 if v is None else tf(v)
        if feat in OPTIONAL:
            x[feat + "_missing"] = 1.0 if v is None else 0.0
    return x


DEFAULT_WEIGHTS = {"bias": -1.0, "w": {}}


class Calibrator:
    def __init__(self, weights: dict | None = None) -> None:
        w = weights if weights is not None else load_weights()
        self.bias = float(w.get("bias", 0.0))
        self.w = {k: float(v) for k, v in w.get("w", {}).items()}

    def logit(self, sc: dict[str, float | None]) -> float:
        x = vector(sc)
        return self.bias + sum(self.w.get(k, 0.0) * v for k, v in x.items())

    def probability(self, sc: dict[str, float | None]) -> float:
        z = self.logit(sc)
        return 1.0 / (1.0 + math.exp(-_clip(z, -30, 30)))


def load_weights(path: Path = WEIGHTS_PATH) -> dict:
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return DEFAULT_WEIGHTS


FIXED_WEIGHTS = {"coseen": -2.5}
"""Weights set by hand, not fitted: two objects that were named together in the same keyframes are very probably two
things (an object never takes two sightings of one keyframe). The hand-checked pairs say the opposite for a few pairs,
but those are objects that an earlier merge had already made impure (two things in one), not evidence about the
things. `fit` takes them as offsets."""


def fit(rows: list[dict[str, float | None]], labels: list[int], l2: float = 1.0, iters: int = 60,
        sample_weight: list[float] | None = None, fixed: dict[str, float] | None = None) -> dict:
    """Logistic regression by Newton steps (ridge `l2` on the weights, not on the bias) over the scorers' values.
    Returns {"bias", "w": {input: weight}}. Inputs that are constant in the rows get weight 0; inputs in `fixed`
    (default FIXED_WEIGHTS) are not fitted: their weights are copied to the result and used as offsets."""
    fixed = FIXED_WEIGHTS if fixed is None else fixed
    xs = [vector(r) for r in rows]
    names = sorted({k for x in xs for k in x} - set(fixed))
    X = np.array([[1.0] + [x.get(k, 0.0) for k in names] for x in xs])
    offset = np.array([sum(wt * x.get(k, 0.0) for k, wt in fixed.items()) for x in xs])
    y = np.array(labels, float)
    sw = np.ones(len(y)) if sample_weight is None else np.array(sample_weight, float)
    keep = [True] + [bool(np.ptp(X[:, i + 1]) > 1e-9) for i in range(len(names))]
    idx = [i for i, k in enumerate(keep) if k]
    Xk = X[:, idx]
    beta = np.zeros(len(idx))
    pen = np.full(len(idx), l2)
    pen[0] = 0.0
    for _ in range(iters):
        z = Xk @ beta + offset
        p = 1.0 / (1.0 + np.exp(-np.clip(z, -30, 30)))
        grad = Xk.T @ (sw * (p - y)) + pen * beta
        hess = (Xk * (sw * p * (1 - p))[:, None]).T @ Xk + np.diag(pen) + 1e-9 * np.eye(len(idx))
        step = np.linalg.solve(hess, grad)
        beta -= step
        if float(np.max(np.abs(step))) < 1e-7:
            break
    w = {k: wt for k, wt in fixed.items() if k in FEATURES}
    for j, i in enumerate(idx):
        if i > 0:
            w[names[i - 1]] = round(float(beta[j]), 4)
    return {"bias": round(float(beta[0]), 4), "w": w}


# -- evidence from two objects (merge.Track) -----------------------------------------------------------------
def best_estimate(t) -> tuple[np.ndarray, np.ndarray]:
    """Where the object is and how sure we are, with the measured range sigma: the intersection of its rays when they
    pin it down, else the calibrated average of its single-view points."""
    if t.triangulated:
        return np.array([t.x_m, t.y_m]), t.cov + geometry.PAIR_DRIFT_M ** 2 * np.eye(2)
    fused = geometry.calibrated_fuse(t.rays)
    if fused is None:
        return np.array([t.x_m, t.y_m]), t.cov
    return fused


def geometry_of(a, b, max_sep: float) -> tuple[float, float, float | None]:
    """(calibrated squared distance in sigmas, plain distance, union-ray chi2 or None)."""
    pa, ca = best_estimate(a)
    pb, cb = best_estimate(b)
    dist = float(math.hypot(pa[0] - pb[0], pa[1] - pb[1]))
    if dist > max_sep:
        return float("inf"), dist, None
    slack = geometry.extent_slack(a.width_m, b.width_m)
    d2 = geometry.mahalanobis2(pa[0] - pb[0], pa[1] - pb[1], ca + cb + slack ** 2 * np.eye(2))
    rays = list(a.rays) + list(b.rays)
    chi2 = None
    if len(rays) >= 2 and len({(round(r.ox, 2), round(r.oy, 2)) for r in rays}) >= 2:
        mid = ((pa + pb) / 2.0)
        fix = geometry.triangulate(rays, float(mid[0]), float(mid[1]), 1.0)
        if fix is not None:
            chi2 = geometry.residual_chi2(rays, fix[0], fix[1])
    return d2, dist, chi2


def stitch_count(a, b) -> int:
    """Pairs of sightings (one of each object) taken at one station, in different keyframes, that overlap as boxes: in
    bearing (the head only turned between them), in rows, and in size. No range is involved."""
    n = 0
    for oa in a.obs:
        for ob in b.obs:
            if oa[0] != ob[0] or oa[1] == ob[1] or oa[0] < 0:
                continue
            if math.hypot(oa[7] - ob[7], oa[8] - ob[8]) > STITCH_CAMERA_M:
                continue
            lo, hi = max(oa[2], ob[2]), min(oa[3], ob[3])
            if max(0.0, hi - lo) < STITCH_OVERLAP * max(1e-9, min(oa[3] - oa[2], ob[3] - ob[2])):
                continue
            rows = max(0.0, min(oa[5], ob[5]) - max(oa[4], ob[4]))
            if rows < STITCH_ROWS * max(1e-9, min(oa[5] - oa[4], ob[5] - ob[4])):
                continue
            if not (STITCH_SIZE[0] <= oa[6] / max(1e-9, ob[6]) <= STITCH_SIZE[1]):
                continue
            n += 1
    return n
