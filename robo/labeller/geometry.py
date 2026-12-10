"""Rays and their intersection on the floor plane (docs/labeller.md, "Seeing the same thing twice").

A sighting is a *bearing ray* from the camera's map position through the box's centre column, and a weak single-view
position along it (placement.py). The bearing is good to a degree or two; the distance is not (its sigma grows as r
squared). So everything here keeps the two apart:

* `Ray`: the origin (the camera's map position), the bearing phi, and the sigma of the single-view range along it.
* The covariance of one placement is anisotropic: `sigma_a` along the ray, `perp_sigma(r)` across it
  (`BEARING_SIGMA_RAD` of the range, plus `POSE_SIGMA_M` for the pose; both a little more than the placement's own
  0.01 rad because the box's centre column and the pose heading both wander).
* Two estimates of one object combine in information form (the matrix form of the inverse-variance average).
* With two or more rays that cross at an angle of at least `MIN_CROSSING_RAD`, the position is the weighted
  least-squares intersection of the rays (weights 1 / perp_sigma(range)^2), with its covariance; the single-view
  ranges are then not used at all (they are the weak part). The fit is refused when the covariance is wider than
  `TRI_MAX_SIGMA_M`, when the point is not ahead of every camera, or when it is farther than
  `TRI_CONSISTENCY_M` (or three sigma of the single-view average) from the single-view average.
* `mahalanobis2`: the squared distance of two estimates in units of their combined covariance, with a slack for the
  size of the object (different views see different faces: their centres differ by a fraction of the width).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

BEARING_SIGMA_RAD = 0.03
POSE_SIGMA_M = 0.05
POSE_DRIFT_M = 0.08           # added to every sighting's covariance, both axes: the pose drifts between keyframes
EXTENT_SLACK = 0.25           # of the larger width, as one sigma, capped at EXTENT_SLACK_MAX_M
EXTENT_SLACK_MAX_M = 0.15
MAX_RAYS = 12
MIN_CROSSING_RAD = math.radians(8.0)
TRI_MAX_SIGMA_M = 0.35
TRI_CONSISTENCY_M = 1.0
MIN_AHEAD_M = 0.15
MIN_RANGE_FOR_WEIGHT_M = 0.3


@dataclass(frozen=True)
class Ray:
    ox: float
    oy: float
    phi: float
    sigma_a: float            # sigma of the single-view range along the ray
    kf: int = 0


def perp_sigma(r: float) -> float:
    return math.hypot(max(r, MIN_RANGE_FOR_WEIGHT_M) * BEARING_SIGMA_RAD, POSE_SIGMA_M)


def anisotropic_cov(phi: float, sigma_a: float, sigma_p: float) -> np.ndarray:
    c, s = math.cos(phi), math.sin(phi)
    d = np.array([c, s])
    n = np.array([-s, c])
    return sigma_a ** 2 * np.outer(d, d) + sigma_p ** 2 * np.outer(n, n)


def isotropic_cov(sigma: float) -> np.ndarray:
    return sigma ** 2 * np.eye(2)


def fuse(p1: np.ndarray, c1: np.ndarray, p2: np.ndarray, c2: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Information-form fusion of two estimates of one point."""
    i1, i2 = np.linalg.inv(c1), np.linalg.inv(c2)
    c = np.linalg.inv(i1 + i2)
    return c @ (i1 @ p1 + i2 @ p2), c


def sigma_of(cov: np.ndarray) -> float:
    """The largest one-sigma extent of a covariance."""
    return float(math.sqrt(max(0.0, float(np.linalg.eigvalsh(cov)[-1]))))


def extent_slack(width_a: float, width_b: float) -> float:
    return min(EXTENT_SLACK_MAX_M, EXTENT_SLACK * max(width_a, width_b))


def mahalanobis2(dx: float, dy: float, cov: np.ndarray) -> float:
    d = np.array([dx, dy])
    try:
        return float(d @ np.linalg.solve(cov, d))
    except np.linalg.LinAlgError:
        return float("inf")


def crossing_ok(rays: list[Ray]) -> bool:
    best = 0.0
    for i in range(len(rays)):
        for j in range(i + 1, len(rays)):
            best = max(best, abs(math.sin(rays[i].phi - rays[j].phi)))
    return best >= math.sin(MIN_CROSSING_RAD)


def triangulate(rays: list[Ray], x0: float, y0: float,
                sigma0: float = 0.0) -> tuple[float, float, np.ndarray] | None:
    """The weighted least-squares intersection of rays (module docstring): (x, y, covariance), or None when the rays
    do not pin the point down well enough."""
    if len(rays) < 2 or not crossing_ok(rays):
        return None
    p = np.array([x0, y0], dtype=float)
    a = np.zeros((2, 2))
    for _ in range(3):
        a = np.zeros((2, 2))
        b = np.zeros(2)
        for r in rays:
            n = np.array([-math.sin(r.phi), math.cos(r.phi)])
            w = 1.0 / perp_sigma(math.hypot(p[0] - r.ox, p[1] - r.oy)) ** 2
            a += w * np.outer(n, n)
            b += w * n * (n @ np.array([r.ox, r.oy]))
        if abs(np.linalg.det(a)) < 1e-9:
            return None
        p = np.linalg.solve(a, b)
    cov = np.linalg.inv(a)
    if sigma_of(cov) > TRI_MAX_SIGMA_M:
        return None
    for r in rays:
        if (p[0] - r.ox) * math.cos(r.phi) + (p[1] - r.oy) * math.sin(r.phi) < MIN_AHEAD_M:
            return None
    if math.hypot(p[0] - x0, p[1] - y0) > max(TRI_CONSISTENCY_M, 3.0 * sigma0):
        return None
    return float(p[0]), float(p[1]), cov


def thin_rays(rays: list[Ray], keep: int = MAX_RAYS) -> list[Ray]:
    """At most `keep` rays: repeatedly drop the one closest (in origin and bearing) to another, so the ones kept differ
    in viewpoint."""
    rays = list(rays)
    while len(rays) > keep:
        worst, worst_i = float("inf"), 0
        for i, a in enumerate(rays):
            near = min(math.hypot(a.ox - b.ox, a.oy - b.oy) + abs(math.sin(a.phi - b.phi))
                       for j, b in enumerate(rays) if j != i)
            if near < worst:
                worst, worst_i = near, i
        del rays[worst_i]
    return rays
