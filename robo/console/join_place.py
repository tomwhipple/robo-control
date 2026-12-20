"""Placing map B over map A by hand in the join preview (rover-bot#164): the geometry, and what the robot's answer to a placement means.

A pose here is (x, y, heading): B's origin in A's frame in metres and B's turn in radians, counterclockwise; the convention of
`mapcontrol.join_transform`, of `mapcontrol.b_to_a` and of the alignment a join carries. B's origin is where the robot began map B, which may be
metres from anything on the screen, so B is turned about a point of the picture and its origin computed. A rectangle is (x0, y0, x1, y1). No Qt.
"""
from __future__ import annotations

import math

import numpy as np

import robo_v1_pb2 as pb
from robo.mapcontrol import b_to_a

Pose = tuple[float, float, float]
Point = tuple[float, float]
Rect = tuple[float, float, float, float]

NUDGE_M = 0.02                      # one key step of a move ...
NUDGE_RAD = math.radians(0.5)       # ... and of a turn


def wrapped(angle: float) -> float:
    """The angle within half a turn."""
    return math.remainder(angle, 2 * math.pi)


def moved(t: Pose, dx: float, dy: float) -> Pose:
    """B moved by (dx, dy) metres along A's axes."""
    return t[0] + dx, t[1] + dy, t[2]


def turned_about(t: Pose, pivot: Point, angle: float) -> Pose:
    """B turned by `angle` (counterclockwise) about a point of A's frame: what of B lies on the pivot stays there."""
    c, s = math.cos(angle), math.sin(angle)
    rx, ry = t[0] - pivot[0], t[1] - pivot[1]
    return pivot[0] + c * rx - s * ry, pivot[1] + s * rx + c * ry, wrapped(t[2] + angle)


def a_to_b(t: Pose, x: float, y: float) -> Point:
    """A point of A's frame in B's: the way back of `mapcontrol.b_to_a`."""
    c, s = math.cos(t[2]), math.sin(t[2])
    dx, dy = x - t[0], y - t[1]
    return c * dx + s * dy, -s * dx + c * dy


def middle(r: Rect) -> Point:
    return (r[0] + r[2]) / 2, (r[1] + r[3]) / 2


def middle_on_middle(a: Rect, b: Rect) -> Pose:
    """B not turned, its middle on A's: where a placement starts when the robot has no answer to start from."""
    (ax, ay), (bx, by) = middle(a), middle(b)
    return ax - bx, ay - by, 0.0


def corners(r: Rect, t: Pose = (0.0, 0.0, 0.0)) -> list[Point]:
    """The rectangle's corners (of B's frame) in A's, in order round it."""
    return [b_to_a(t, x, y) for x, y in ((r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3]))]


def overlap_middle(a: Rect, b: Rect, t: Pose) -> Point | None:
    """The middle (in A's frame) of where B's rectangle, placed by t, lies over A's; None when they do not overlap."""
    poly = corners(b, t)
    for axis, limit, sign in ((0, a[0], 1.0), (0, a[2], -1.0), (1, a[1], 1.0), (1, a[3], -1.0)):    # (cut by each side of A in turn)
        cut: list[Point] = []
        for i, p in enumerate(poly):
            q = poly[(i + 1) % len(poly)]
            dp, dq = sign * (p[axis] - limit), sign * (q[axis] - limit)
            if dp >= 0:
                cut.append(p)
            if (dp > 0 > dq) or (dp < 0 < dq):
                k = dp / (dp - dq)
                cut.append((p[0] + k * (q[0] - p[0]), p[1] + k * (q[1] - p[1])))
        poly = cut
        if not poly:
            return None
    area = mx = my = 0.0
    ox, oy = poly[0]                     # (about its first corner: the frame's origin may be far off)
    for i, p in enumerate(poly):
        q = poly[(i + 1) % len(poly)]
        w = (p[0] - ox) * (q[1] - oy) - (q[0] - ox) * (p[1] - oy)
        area += w
        mx += w * (p[0] + q[0] - 2 * ox)
        my += w * (p[1] + q[1] - 2 * oy)
    if abs(area) < 1e-9:
        return None
    return ox + mx / (3 * area), oy + my / (3 * area)


def known_rect(rgba: np.ndarray, cx: int, cy: int, cell_m: float) -> Rect:
    """The rectangle round what is known (not transparent) in a map's picture, in metres of its own frame: the tiles reach metres further.
    (cx, cy) is the map cell of the picture's bottom-left pixel and row 0 its top, as `join_preview.occupancy_rgba` makes it."""
    h, w = rgba.shape[:2]
    known = rgba[..., 3] > 0
    cols, rows = np.flatnonzero(known.any(axis=0)), np.flatnonzero(known.any(axis=1))
    if not len(cols):
        return cx * cell_m, cy * cell_m, (cx + w) * cell_m, (cy + h) * cell_m
    return ((cx + int(cols[0])) * cell_m, (cy + h - 1 - int(rows[-1])) * cell_m,
            (cx + int(cols[-1]) + 1) * cell_m, (cy + h - int(rows[0])) * cell_m)


def pose_text(t: Pose) -> str:
    return f"x {t[0]:+.2f} m, y {t[1]:+.2f} m, {math.degrees(t[2]):+.1f} deg"


# What became of a placement: the kind, for the preview's drawing and for whether Join is offered.
AGREED, DECIDED, CONTRADICTED, NOT_JUDGED, UNUSABLE, IGNORED, REFUSED = \
    "agreed", "decided", "contradicted", "not judged", "unusable", "ignored", "refused"
WOULD_JOIN = (AGREED, DECIDED)


def outcome(report: pb.MapJoinReport | None, refusal: int, words: str, own_words: str) -> tuple[str, str]:
    """What the robot's answer to a join sent WITH a placement says about that placement: (kind, what to tell the operator).
    `report` is the finished report, None when the join was refused at once; `refusal` (MapRefusal) and `words` (reply_text) are the reply's,
    and `own_words` the robot's words when it refused the same pair without a placement ("": it did not, or was not asked)."""
    if refusal == pb.REFUSAL_BAD_ALIGNMENT:
        return UNUSABLE, "the robot could not use the placement's numbers: a fault of this console, not of where B was put"
    if report is None:
        return NOT_JUDGED, "the placement was not checked: the robot refused the join before computing it"
    if not report.has_align:
        what = "joins A and B by the matches alone" if report.joined else "refused A and B by the matches alone"
        return IGNORED, (f"this mapper is from before placements and ignored yours: it {what}. "
                         "Update roverslam, or press No placement to go on without one")
    if report.joined:
        ended = (f"B's origin ended {report.align_off_m:.2f} m and {math.degrees(report.align_off_heading_rad):+.1f} deg from where you put it"
                 if report.has_align_off else "B is drawn where the robot puts it")
        if report.align_decided:
            return DECIDED, ("your placement decided: the matches alone were not enough. LOOK AT THE WALLS "
                             f"{'before Join' if report.dry_run else 'of the joined map'}: a wrong placement near a wrong match can pass. {ended}")
        return AGREED, f"the matches place B without your placement and agree with it. {ended}"
    if own_words and words.strip() == own_words.strip():
        return NOT_JUDGED, ("the same refusal as without a placement: the matches contradict each other, and where you put B was never judged. "
                            "Placing B again does not help")
    if "NOT checked" in words:
        return NOT_JUDGED, "too few matches to check a placement with: placing B better does not help"
    if "place B more closely" in words:
        return REFUSED, "two answers fit this placement: line the walls up more closely and check again"
    if report.has_transform and ("contradicted" in words or report.has_align_off):
        return CONTRADICTED, "the evidence puts B elsewhere (dashed): press Robot's answer to take that as the placement, or place B again"
    if "contradicted" in words:
        return CONTRADICTED, "the evidence contradicts this placement, and places B nowhere by itself: place B again"
    return REFUSED, "refused with this placement"
