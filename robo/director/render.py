"""A small north-up picture of the known map for the model: free, occupied and unknown cells, the rover with its heading,
the path it has driven, the labelled objects and each candidate drawn with its id.

North is up and east is right, which is how the lab's frame reads (map +x is south, +y is east: x grows DOWN the picture,
y grows to the RIGHT). Pillow and numpy only.
"""
from __future__ import annotations

import io
import math
from typing import Sequence

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import robo_v1_pb2 as pb
from robo.director.brief import Obj

OCCUPIED_RAW = 24          # the rover's own thresholds (rover-bot map_encode.hpp): +24 is drawn as occupied, -8 as free
FREE_RAW = -8
UNKNOWN, FREE, OCCUPIED = (58, 60, 72), (238, 238, 232), (18, 18, 18)
GRID, TRAIL, ROVER = (200, 208, 220), (60, 120, 230), (30, 90, 220)
CAND, CAND_OFF, OBJ = (255, 140, 0), (150, 150, 150), (30, 160, 70)
MAX_PX = 512
MARGIN_M = 0.5


def _font(size: int) -> ImageFont.ImageFont:
    try:
        return ImageFont.load_default(size=size)
    except TypeError:                                  # an old Pillow: the fixed bitmap font
        return ImageFont.load_default()


def render_png(occupancy: tuple[np.ndarray, int, int] | None, cell_m: float, pose: pb.Pose2D | None,
               candidates: Sequence[pb.ExploreCandidate], trail: Sequence[tuple[float, float]] = (),
               objects: Sequence[Obj] = (), max_px: int = MAX_PX) -> bytes:
    """The picture as PNG bytes. `occupancy` is MapMirror.array("occupancy"): raw int8 cells [row = cell y, col = cell x]
    and the cell coordinates of [0, 0]; None draws no known floor (only the rover and the candidates). `pose` None (not known) draws
    no rover."""
    pts = [(c.x_m, c.y_m) for c in candidates] + list(trail)
    if pose is not None:
        pts.append((pose.x_m, pose.y_m))
    if occupancy is not None:
        raw, cx0, cy0 = occupancy
        known = np.argwhere(raw != 0)
        if len(known):
            (r0, c0), (r1, c1) = known.min(axis=0), known.max(axis=0)
            pts += [((c0 + cx0) * cell_m, (r0 + cy0) * cell_m), ((c1 + 1 + cx0) * cell_m, (r1 + 1 + cy0) * cell_m)]
    pts = pts or [(0.0, 0.0)]                                    # nothing to show: the ground round the home
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    x0, x1 = min(xs) - MARGIN_M, max(xs) + MARGIN_M              # x grows down the picture (south)
    y0, y1 = min(ys) - MARGIN_M, max(ys) + MARGIN_M              # y grows to the right (east)
    px_per_m = min(max_px / max(x1 - x0, y1 - y0, 1.0), 8.0 / cell_m)
    w, h = max(1, round((y1 - y0) * px_per_m)), max(1, round((x1 - x0) * px_per_m))

    def at(x: float, y: float) -> tuple[float, float]:
        return (y - y0) * px_per_m, (x - x0) * px_per_m

    # The cells: one pixel per cell in a [row = x, col = y] array covering the picture, then scaled up.
    nx, ny = max(1, math.ceil((x1 - x0) / cell_m)), max(1, math.ceil((y1 - y0) / cell_m))
    img = np.empty((nx, ny, 3), dtype=np.uint8)
    img[:] = UNKNOWN
    if occupancy is not None:
        raw, cx0, cy0 = occupancy
        ox, oy = round(x0 / cell_m), round(y0 / cell_m)         # the cell the picture starts at
        grid = raw.T                                            # [cell x, cell y]
        gx0, gy0 = cx0 - ox, cy0 - oy                           # where grid[0, 0] lands in img
        sx0, sy0 = max(0, -gx0), max(0, -gy0)
        dx0, dy0 = max(0, gx0), max(0, gy0)
        n, m = min(grid.shape[0] - sx0, nx - dx0), min(grid.shape[1] - sy0, ny - dy0)
        if n > 0 and m > 0:
            part = grid[sx0:sx0 + n, sy0:sy0 + m]
            view = img[dx0:dx0 + n, dy0:dy0 + m]
            view[part <= FREE_RAW] = FREE
            view[part >= OCCUPIED_RAW] = OCCUPIED
            view[(part > FREE_RAW) & (part < OCCUPIED_RAW) & (part != 0)] = (205, 205, 200)     # seen, undecided
    pic = Image.fromarray(img, "RGB").resize((w, h), Image.NEAREST)
    d = ImageDraw.Draw(pic)

    for m in range(math.ceil(y0), math.floor(y1) + 1):                    # 1 m grid
        d.line([at(x0, m), at(x1, m)], fill=GRID, width=1)
    for m in range(math.ceil(x0), math.floor(x1) + 1):
        d.line([at(m, y0), at(m, y1)], fill=GRID, width=1)
    if len(trail) > 1:
        d.line([at(x, y) for x, y in trail], fill=TRAIL, width=2)
    f, fs = _font(15), _font(12)
    for o in objects:
        cx, cy = at(o.x_m, o.y_m)
        d.rectangle([cx - 5, cy - 5, cx + 5, cy + 5], outline=OBJ, width=2)
        d.text((cx + 7, cy - 6), o.label[:14], fill=OBJ, font=fs)
    for c in candidates:
        cx, cy = at(c.x_m, c.y_m)
        col = CAND if c.reachable else CAND_OFF
        d.ellipse([cx - 10, cy - 10, cx + 10, cy + 10], fill=col, outline=(0, 0, 0))
        d.text((cx, cy), str(c.id), fill=(0, 0, 0), font=f, anchor="mm")
    if pose is not None:
        rx, ry = at(pose.x_m, pose.y_m)                                   # heading: yaw 0 faces +x, which is DOWN
        hx, hy = math.sin(pose.yaw_rad), math.cos(pose.yaw_rad)           # picture (right, down) of the heading
        nxn, nyn = -hy, hx
        r = 9
        d.polygon([(rx + hx * r * 1.6, ry + hy * r * 1.6), (rx - hx * r + nxn * r * 0.9, ry - hy * r + nyn * r * 0.9),
                   (rx - hx * r - nxn * r * 0.9, ry - hy * r - nyn * r * 0.9)], fill=ROVER, outline=(255, 255, 255))
        d.line([(rx, ry), (rx + hx * r * 2.8, ry + hy * r * 2.8)], fill=(255, 255, 255), width=2)  # the way it faces
    hx_, hy_ = at(0.0, 0.0)
    if 0 <= hx_ < w and 0 <= hy_ < h:
        d.text((hx_, hy_), "H", fill=(160, 40, 160), font=f, anchor="mm")
    d.text((6, 4), "N", fill=(255, 255, 255), font=f)                    # the compass: north is up, east is right
    d.line([(10, 36), (10, 22)], fill=(255, 255, 255), width=2)
    d.polygon([(10, 19), (6, 26), (14, 26)], fill=(255, 255, 255))
    d.text((w - 6, h - 4), "E >    1 m grid", fill=(255, 255, 255), font=fs, anchor="rb")
    out = io.BytesIO()
    pic.save(out, "PNG", optimize=True)
    return out.getvalue()
