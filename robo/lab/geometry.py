"""Frames and poses for the lab tags (numpy only).

A pose is a 4x4 homogeneous transform `T_a_b` taking points in frame b to frame a; lengths in metres.
A tag's frame: origin at its centre, x to the right of its printed arrow, y along the arrow, z out of its face.
Its corners in detector order (top-left, top-right, bottom-right, bottom-left as printed) are
(-s/2, s/2), (s/2, s/2), (s/2, -s/2), (-s/2, -s/2), which is OpenCV's SOLVEPNP_IPPE_SQUARE order.
"""
from __future__ import annotations

import math
from typing import Any, Sequence

import numpy as np

MM = 1e-3


def unit(v: Sequence[float]) -> np.ndarray:
    a = np.asarray(v, dtype=float)
    n = np.linalg.norm(a)
    if n == 0:
        raise ValueError("zero vector")
    return a / n


def tag_pose(center_mm: Sequence[float], normal: Sequence[float], up: Sequence[float]) -> np.ndarray:
    """T_parent_tag for a tag whose centre (mm), face normal and arrow are given in the parent frame."""
    z = unit(normal)
    y = np.asarray(up, dtype=float)
    y = unit(y - z * float(y @ z))   # the arrow, made exactly perpendicular to the normal
    x = np.cross(y, z)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2] = x, y, z
    T[:3, 3] = np.asarray(center_mm, dtype=float) * MM
    return T


def tag_entry_pose(entry: dict[str, Any]) -> np.ndarray:
    return tag_pose(entry.get("center", [0, 0, 0]), entry.get("normal", [0, 0, 1]), entry.get("up", [0, 1, 0]))


def square_corners(size_m: float) -> np.ndarray:
    """4x3, the tag's corners in its own frame, detector order."""
    h = size_m / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=float)


def transform(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    return pts @ T[:3, :3].T + T[:3, 3]


def inv(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def from_rt(R: np.ndarray, t: Sequence[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t, dtype=float).ravel()
    return T


def rot_z(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_x(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def look_at(eye: Sequence[float], target: Sequence[float], world_up: Sequence[float] = (0, 0, 1)) -> np.ndarray:
    """T_world_cam for an OpenCV camera (x right, y down, z forward) at `eye` looking at `target`."""
    z = unit(np.asarray(target, float) - np.asarray(eye, float))
    x = np.cross(z, np.asarray(world_up, float))
    if np.linalg.norm(x) < 1e-9:
        x = np.array([1.0, 0, 0])
    x = unit(x)
    y = np.cross(z, x)
    return from_rt(np.column_stack([x, y, z]), eye)


def quaternion(R: np.ndarray) -> tuple[float, float, float, float]:
    """(w, x, y, z), w >= 0."""
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = (0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s)
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = ((m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s)
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = ((m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s)
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = ((m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s)
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    sign = -1.0 if w < 0 else 1.0
    return (sign * w / n, sign * x / n, sign * y / n, sign * z / n)


def yaw_deg(R: np.ndarray) -> float:
    """Heading of a frame's x axis on the lab floor: from lab x, counter-clockwise seen from above."""
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


def tilt_deg(R: np.ndarray) -> float:
    """Angle between a frame's z axis and lab z (0 = upright)."""
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def angle_deg(a: float, b: float) -> float:
    """Smallest difference between two headings."""
    return abs((a - b + 180.0) % 360.0 - 180.0)
