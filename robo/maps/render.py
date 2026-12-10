"""A snapshot as a picture, so maps can be compared by eye without the console.

The orientation is the Map tab's default (`robo.console.tabs.map`, "down"): map +x points DOWN the picture and +y to
the RIGHT, which is north up for a map begun at the home marker facing south, and never a mirror image. A scale bar
(and a note of the axes) is drawn, the path goes through the stations in their order, matches between stations are thin
lines, objects are their footprints with their labels, and the origin (home when the map began there) is marked.
Pillow and numpy only; no Qt.
"""
from __future__ import annotations

import io
import math
from dataclasses import dataclass

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from robo.maps import grid
from robo.maps.grid import Layer

UNKNOWN_RGB = (196, 200, 206)
FREE_RGB = (250, 250, 252)
OCC_RGB = (28, 32, 40)
STUCK_RGB = (214, 64, 64)
OFF_RGB = (230, 120, 120)
PATH_RGB = (34, 100, 220)
MATCH_RGB = (20, 150, 140)
OBJ_RGB = (230, 120, 20)
HOME_RGB = (20, 150, 60)
TEXT_RGB = (20, 24, 30)
MAX_PX = 900
MARGIN_M = 0.5


def font(size: int = 13) -> ImageFont.ImageFont:
    return ImageFont.load_default(size=size)


@dataclass
class View:
    """World (x, y) in metres to picture pixels: row = (x - xmin) * s, column = (y - ymin) * s (+x down, +y right)."""
    xmin: float
    ymin: float
    nx: int            # cells down
    ny: int            # cells across
    cell_m: float
    f: int             # picture pixels a cell edge

    @property
    def s(self) -> float:
        return self.f / self.cell_m

    @property
    def size(self) -> tuple[int, int]:
        return self.ny * self.f, self.nx * self.f      # (width, height)

    def px(self, x: float, y: float) -> tuple[float, float]:
        """(column, row) of a map point."""
        return (y - self.ymin) * self.s, (x - self.xmin) * self.s

    @staticmethod
    def fit(bbox: tuple[float, float, float, float], cell_m: float, max_px: int = MAX_PX, f: int | None = None) -> "View":
        xmin, ymin, xmax, ymax = bbox
        xmin, ymin = math.floor((xmin - MARGIN_M) / cell_m) * cell_m, math.floor((ymin - MARGIN_M) / cell_m) * cell_m
        nx = max(8, math.ceil((xmax + MARGIN_M - xmin) / cell_m))
        ny = max(8, math.ceil((ymax + MARGIN_M - ymin) / cell_m))
        if f is None:
            f = max(1, min(12, max_px // max(nx, ny)))
        return View(xmin, ymin, nx, ny, cell_m, f)


def snapshot_bbox(meta: dict, layers: dict[str, Layer]) -> tuple[float, float, float, float]:
    """The box (xmin, ymin, xmax, ymax) of what a snapshot holds: its known cells, stations, objects and the origin."""
    cell = meta.get("cell_m") or 0.05
    pts_x, pts_y = [0.0], [0.0]
    st = grid.stats(layers, cell)
    if st["bbox_m"]:
        b = st["bbox_m"]
        pts_x += [b[0], b[2]]
        pts_y += [b[1], b[3]]
    for s in meta.get("stations", []):
        pts_x.append(s["x"])
        pts_y.append(s["y"])
    if not st["bbox_m"]:                 # nothing known: the objects are all there is to show
        for o in meta.get("objects", []):
            r = max(o.get("size_x_m", 0), o.get("size_y_m", 0)) / 2
            pts_x += [o["x_m"] - r, o["x_m"] + r]
            pts_y += [o["y_m"] - r, o["y_m"] + r]
    return min(pts_x), min(pts_y), max(pts_x), max(pts_y)


def base_image(view: View, layers: dict[str, Layer]) -> Image.Image:
    """The cells on a picture of the view: unknown grey, free white, occupied dark (weak cells paler), stuck red."""
    img = np.empty((view.nx, view.ny, 3), dtype=np.uint8)
    img[:] = UNKNOWN_RGB
    occ = grid.occupancy(layers)
    if occ is not None and occ.arr.size:
        # cell (cx, cy) -> picture cell (row cx - cx_min, column cy - cy_min); arr[j, i] is cell (x0 + i, y0 + j)
        cx0, cy0 = round(view.xmin / view.cell_m), round(view.ymin / view.cell_m)
        h, w = occ.arr.shape
        r0, c0 = occ.x0 - cx0, occ.y0 - cy0
        sub = occ.arr.T                                   # [i, j]: row = x, column = y
        rs, cs = max(0, r0), max(0, c0)
        re, ce = min(view.nx, r0 + w), min(view.ny, c0 + h)
        if re > rs and ce > cs:
            v = sub[rs - r0:re - r0, cs - c0:ce - c0].astype(np.float32) / 10.0      # log-odds
            t = np.clip(np.abs(v) / 3.0, 0, 1)[..., None]
            tile = np.empty(v.shape + (3,), dtype=np.float32)
            free_c, occ_c, unk_c = (np.array(c, np.float32) for c in (FREE_RGB, OCC_RGB, UNKNOWN_RGB))
            tile[:] = unk_c
            fr, oc = (v < 0)[..., None], (v > 0)[..., None]
            tile = np.where(fr, unk_c + (free_c - unk_c) * np.clip(t * 3, 0, 1), tile)
            tile = np.where(oc, free_c + (occ_c - free_c) * np.clip(0.35 + t * 0.65, 0, 1), tile)
            img[rs:re, cs:ce] = tile.astype(np.uint8)
    for name, colour, alpha in (("stuck", STUCK_RGB, 0.8), ("off_limits", OFF_RGB, 0.45)):
        lay = layers.get(name)
        if lay is None or not lay.arr.size:
            continue
        cx0, cy0 = round(view.xmin / view.cell_m), round(view.ymin / view.cell_m)
        h, w = lay.arr.shape
        r0, c0 = lay.x0 - cx0, lay.y0 - cy0
        rs, cs = max(0, r0), max(0, c0)
        re, ce = min(view.nx, r0 + w), min(view.ny, c0 + h)
        if re > rs and ce > cs:
            m = lay.arr.T[rs - r0:re - r0, cs - c0:ce - c0] > 0
            region = img[rs:re, cs:ce].astype(np.float32)
            region[m] = region[m] * (1 - alpha) + np.array(colour, np.float32) * alpha
            img[rs:re, cs:ce] = region.astype(np.uint8)
    pic = Image.fromarray(img, "RGB")
    return pic.resize(view.size, Image.NEAREST) if view.f > 1 else pic


def _label(d: ImageDraw.ImageDraw, xy: tuple[float, float], text: str, fnt, fill=TEXT_RGB) -> None:
    x, y = xy
    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
        d.text((x + dx, y + dy), text, font=fnt, fill=(255, 255, 255))
    d.text((x, y), text, font=fnt, fill=fill)


def draw_path(d: ImageDraw.ImageDraw, view: View, meta: dict, colour=PATH_RGB, width: int = 2, dots: bool = True) -> None:
    sts = sorted(meta.get("stations", []), key=lambda s: s["id"])
    by_id = {s["id"]: s for s in sts}
    for e in meta.get("edges", []):
        a, b = by_id.get(e["from_id"]), by_id.get(e["to_id"])
        if a and b and e.get("kind") == "match":
            d.line([view.px(a["x"], a["y"]), view.px(b["x"], b["y"])], fill=MATCH_RGB, width=1)
    pts = [view.px(s["x"], s["y"]) for s in sts]
    if len(pts) > 1:
        d.line(pts, fill=colour, width=width)
    if dots:
        for (px, py) in pts:
            d.ellipse([px - 3, py - 3, px + 3, py + 3], fill=colour, outline=(255, 255, 255))


MAX_LABELS = 40         # the most confident objects are named; every object's footprint is drawn


def draw_objects(d: ImageDraw.ImageDraw, view: View, meta: dict, fnt, colour=OBJ_RGB, labels: bool = True) -> None:
    w, h = view.size
    objs = sorted(meta.get("objects", []), key=lambda o: -o.get("confidence", 0))
    named = 0
    for o in objs:
        cx, cy = view.px(o["x_m"], o["y_m"])
        if not (0 <= cx < w and 0 <= cy < h):           # off the map's picture: kept in the data, not drawn
            continue
        hx, hy = o.get("size_x_m", 0) / 2, o.get("size_y_m", 0) / 2
        c, s = math.cos(o.get("yaw_rad", 0)), math.sin(o.get("yaw_rad", 0))
        corners = [(o["x_m"] + c * ax - s * ay, o["y_m"] + s * ax + c * ay)
                   for ax, ay in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]
        d.polygon([view.px(*p) for p in corners], outline=colour, width=1)
        if labels and named < MAX_LABELS:
            named += 1
            _label(d, (cx + 4, cy - 6), f'{o["label"]} {o.get("confidence", 0):.1f}', fnt, colour)


def draw_origin(d: ImageDraw.ImageDraw, view: View, began_at_home) -> None:
    px, py = view.px(0, 0)
    if began_at_home:
        # the home marker's triangle: map +x along its centre line toward its point, so the point is below the centre
        d.polygon([(px - 7, py - 6), (px + 7, py - 6), (px, py + 8)], outline=HOME_RGB, width=2)
    else:
        d.line([(px - 6, py), (px + 6, py)], fill=HOME_RGB, width=2)
        d.line([(px, py - 6), (px, py + 6)], fill=HOME_RGB, width=2)


def draw_scale_bar(d: ImageDraw.ImageDraw, view: View, fnt) -> None:
    w, h = view.size
    metres = 1 if w / view.s >= 4 else 0.5
    if w / view.s >= 14:
        metres = 2
    L = metres * view.s
    x0, y0 = 12, h - 16
    d.line([(x0, y0), (x0 + L, y0)], fill=TEXT_RGB, width=3)
    d.line([(x0, y0 - 4), (x0, y0 + 4)], fill=TEXT_RGB, width=2)
    d.line([(x0 + L, y0 - 4), (x0 + L, y0 + 4)], fill=TEXT_RGB, width=2)
    _label(d, (x0, y0 - 20), f"{metres:g} m", fnt)
    _label(d, (w - 96, h - 22), "x down, y right", fnt)


def render(meta: dict, layers: dict[str, Layer], title: str | None = None, view: View | None = None) -> Image.Image:
    cell = meta.get("cell_m") or 0.05
    view = view or View.fit(snapshot_bbox(meta, layers), cell)
    pic = base_image(view, layers)
    d = ImageDraw.Draw(pic, "RGBA")
    fnt = font(13)
    draw_path(d, view, meta)
    draw_objects(d, view, meta, fnt)
    draw_origin(d, view, (meta.get("home") or {}).get("began_at_home"))
    draw_scale_bar(d, view, fnt)
    head = title if title is not None else title_of(meta)
    out = Image.new("RGB", (pic.width, pic.height + 24), (255, 255, 255))
    out.paste(pic, (0, 24))
    ImageDraw.Draw(out).text((6, 4), head, font=font(14), fill=TEXT_RGB)
    return out


def title_of(meta: dict) -> str:
    name = meta.get("map_name") or ""
    return (f'{meta.get("robot", "")} {meta.get("map_id", "")}{" (" + name + ")" if name else ""}  '
            f'#{meta.get("seq", "?")} {meta.get("kind", "")} rev {meta.get("revision", "?")}  '
            f'{meta.get("time_utc", "")[:19]}Z')


def png_bytes(img: Image.Image) -> bytes:
    buf = io.BytesIO()
    img.save(buf, "PNG", optimize=False)
    return buf.getvalue()


def render_png(meta: dict, layers: dict[str, Layer], title: str | None = None) -> bytes:
    return png_bytes(render(meta, layers, title))
