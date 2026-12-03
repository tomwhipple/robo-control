"""Print-ready sheets of the lab's tags and the camera calibration board (US Letter; print at 100 %).

    python -m robo.lab.sheet [-o build/lab-tags]          make lab-tags-sheet

Writes `lab-tags.pdf` (one page per tag in lab/tags.json's reference and rover sections, the ChArUco board, and the
placement guide) and a PNG per page. Each page has a 50 mm bar: measure it after printing; if it is not 50 mm the
printer scaled the page, and the tags' real sizes must go into the lab's measurements (docs/lab-tags.md).
Runs under the vision interpreter (re-executes itself there from robo-control's venv).
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

from robo.lab import REPO, reexec_with_cv2

if __name__ == "__main__":
    reexec_with_cv2("robo.lab.sheet")

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from PIL import JpegImagePlugin  # noqa: E402,F401  (the PDF writer embeds JPEG)

from robo.lab import load_layout  # noqa: E402
from robo.lab.synth import charuco_board  # noqa: E402
from robo.lab.vision import DICT  # noqa: E402

INCH = 25.4
LIMIT_MM = 2 * INCH      # the rover's tag, white border included, must fit a 2 in square
CUT_MM = 2.5             # each forward corner of the rover's piece is cut off by this much
DPI = 300
W, H = int(8.5 * DPI), int(11 * DPI)
MM = DPI / 25.4
FONTS = {False: "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
         True: "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"}
MONO = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"

GUIDE = """PLACEMENT (docs/lab-tags.md). Print at 100 % ("actual size"); check the 50 mm bar on every page.
Glue or tape each tag FLAT to stiff card; matte, no glare; keep the white border around the black square.

REFERENCE TAG 20 (the lab's origin), 150 mm: flat on the floor or the board where the bench camera
sees it whole and where no robot drives over it; tape it down, it must never move. Its arrow is the
lab's +y; +x is to the arrow's right; z is up. Every robot position is measured from its centre.
Optional 21 (150 mm), same way, flat, far from 20 (across the camera's view): measure the distance from
20's centre to 21's centre along 20's arrow (y) and across it (x), in mm, and enter them.

ROVER TAG 30, 40 mm black square, 50 mm with its white border (inside 2 in x 2 in): cut it out along the
grey line and stick it flat on top of the rover, face up, with the edge between the two cut corners
pointing the way the rover drives forward, as level and as high as possible, nothing above it. Measure
from the point on the floor midway between the two drive wheels: how far forward (x) and to the left (y)
the tag's centre is, and how high above the floor (z), in mm.

CAMERA CALIBRATION BOARD (last page): glue to flat stiff card. With `python -m robo.lab.calibrate`
running, move it slowly through the camera's whole picture, near and far, tilted each way.
"""


def font(size: int, bold: bool = False, mono: bool = False) -> ImageFont.ImageFont:
    path = MONO if mono else FONTS[bold]
    return ImageFont.truetype(path, size) if os.path.exists(path) else ImageFont.load_default(size)


def mm(v: float) -> int:
    return int(round(v * MM))


def scale_bar(d: ImageDraw.ImageDraw, x: int, y: int) -> None:
    d.line([(x, y), (x + mm(50), y)], fill=0, width=4)
    for k in range(6):
        d.line([(x + mm(10 * k), y - 12), (x + mm(10 * k), y + 12)], fill=0, width=3)
    d.text((x + mm(50) + 15, y - 14), "50 mm: must measure 50 mm", fill=0, font=font(28))


def page(title: str) -> tuple[Image.Image, ImageDraw.ImageDraw]:
    p = Image.new("L", (W, H), 255)
    d = ImageDraw.Draw(p)
    d.text((mm(12), mm(10)), title, fill=0, font=font(44, True))
    scale_bar(d, mm(20), H - mm(14))
    return p, d


def tag_page(tag_id: int, size_mm: float, title: str, role: str, limit_mm: float | None = None,
             forward_cut: bool = False) -> Image.Image:
    """`limit_mm`: the piece (black square plus one module of white around it) must fit this square.
    `forward_cut`: the piece's two corners on the arrow side are cut off, so the piece itself says which way is up."""
    overall = size_mm * 10 / 8
    if limit_mm is not None and overall > limit_mm:
        raise ValueError(f"tag {tag_id}: {size_mm:g} mm with its border is {overall:g} mm, over {limit_mm:g} mm")
    p, d = page(title)
    px = mm(size_mm)
    q = mm(size_mm / 8)
    cx, top = W // 2, mm(40)
    label = f"ID {tag_id}  ({size_mm:g} mm black square, {overall:g} mm with its border, tag36h11)"
    d.text((cx, top), label, fill=0, font=font(34, True), anchor="mt")
    d.text((cx, top + 55), role, fill=0, font=font(30), anchor="mt")
    ty = top + 130
    cell = (cx - px // 2 - q, ty, cx + px // 2 + q, ty + px + 2 * q)
    if limit_mm is not None:
        lim = mm(limit_mm)
        d.rectangle((cx - lim // 2, ty + (cell[3] - ty - lim) // 2, cx + lim // 2, ty + (cell[3] - ty + lim) // 2),
                    outline=200, width=1)
        d.text((cx, ty + (cell[3] - ty + lim) // 2 + 14), f"{limit_mm / INCH:g} in = {limit_mm:.1f} mm limit",
               fill=140, font=font(24), anchor="mt")
    if forward_cut:
        c = mm(CUT_MM)
        x0, y0, x1, y1 = cell
        d.polygon([(x0 + c, y0), (x1 - c, y0), (x1, y0 + c), (x1, y1), (x0, y1), (x0, y0 + c)], outline=170, width=2)
    else:
        d.rectangle(cell, outline=170, width=2)   # cut line, outside the white quiet zone
    p.paste(Image.fromarray(cv2.aruco.generateImageMarker(DICT, tag_id, px, borderBits=1)), (cx - px // 2, ty + q))
    ax = cell[2] + mm(6)                       # the arrow: the tag's up (+y)
    d.line([(ax, ty + q + px), (ax, ty + q)], fill=0, width=6)
    d.polygon([(ax - 16, ty + q + 34), (ax + 16, ty + q + 34), (ax, ty + q)], fill=0)
    d.text((ax, ty + q + px + 20), "arrow", fill=0, font=font(26), anchor="mt")
    if forward_cut:
        d.text((cx, cell[3] + mm(14)), "Forward (the arrow) is the edge between the two cut corners.", fill=0,
               font=font(28), anchor="mt")
    return p


def board_page(layout: dict) -> Image.Image:
    b = layout["calibration_board"]
    sx, sy = b["squares"]
    p, d = page("Camera calibration board (ChArUco)")
    board = charuco_board(b["squares"], b["square"] / 1000, b["marker"] / 1000, b["first_id"])
    img = board.generateImage((mm(sx * b["square"]), mm(sy * b["square"])), marginSize=0, borderBits=1)
    x0 = (W - img.shape[1]) // 2
    y0 = mm(28)
    p.paste(Image.fromarray(np.asarray(img)), (x0, y0))
    d.text((W // 2, y0 + img.shape[0] + 20),
           f"{sx} x {sy} squares of {b['square']:g} mm, markers {b['marker']:g} mm, ids {b['first_id']}+ "
           "(never use these ids as tags)", fill=0, font=font(26), anchor="mt")
    return p


def guide_page() -> Image.Image:
    p, d = page("Placement guide")
    y = mm(26)
    for line in GUIDE.splitlines():
        d.text((mm(12), y), line, fill=0, font=font(31, mono=True))
        y += 46
    return p


def build(outdir: Path) -> Path:
    layout = load_layout()
    pages = [guide_page()]
    for i, e in sorted(layout["reference"]["tags"].items(), key=lambda kv: int(kv[0])):
        pages.append(tag_page(int(i), float(e["size"]), "Lab reference tag", "flat on the floor, never moved"))
    spare = layout["reference"].get("spare_ids", [])
    if spare:
        size = float(next(iter(layout["reference"]["tags"].values()))["size"])
        pages.append(tag_page(int(spare[0]), size, "Lab reference tag (optional second)",
                              "flat on the floor, far from 20; measure its centre from 20's"))
    for i, e in sorted(layout["robots"]["rover"]["tags"].items(), key=lambda kv: int(kv[0])):
        pages.append(tag_page(int(i), float(e["size"]), "Rover tag", "flat on top of the rover, arrow forward",
                              limit_mm=LIMIT_MM, forward_cut=True))
    pages.append(board_page(layout))
    outdir.mkdir(parents=True, exist_ok=True)
    pdf = outdir / "lab-tags.pdf"
    rgb = [pg.convert("RGB") for pg in pages]
    rgb[0].save(pdf, save_all=True, resolution=DPI, quality=98, append_images=rgb[1:])
    for n, pg in enumerate(pages, 1):
        pg.save(outdir / f"lab-tags-p{n}.png", dpi=(DPI, DPI))
    return pdf


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.lab.sheet", description=__doc__.split("\n\n")[0])
    ap.add_argument("-o", "--outdir", type=Path, default=REPO / "build" / "lab-tags")
    args = ap.parse_args(argv)
    print(build(args.outdir))
    return 0


if __name__ == "__main__":
    sys.exit(main())
