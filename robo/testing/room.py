"""The rover twin's room read from its MuJoCo model: obstacles, clearance from a pose, a PNG of a path.

Used by the wander evidence tests (tests/test_wander_sim.py) to judge a run from the twin's pose file.
Only the standard library and PIL: no MuJoCo, no matplotlib.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Box:
    name: str
    cx: float
    cy: float
    hx: float
    hy: float
    yaw: float       # radians
    top: float       # height of its top above the floor, m

    def distance(self, x: float, y: float) -> float:
        """From a point to the box's footprint (0 inside)."""
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        dx, dy = x - self.cx, y - self.cy
        lx, ly = c * dx - s * dy, s * dx + c * dy
        ox, oy = max(abs(lx) - self.hx, 0.0), max(abs(ly) - self.hy, 0.0)
        return math.hypot(ox, oy)

    def ray(self, ox: float, oy: float, dx: float, dy: float) -> float | None:
        """Distance along the ray from (ox, oy) in direction (dx, dy) (a unit vector) to the box's
        footprint; None if it misses (0 if the origin is inside)."""
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        lo, hi = -math.inf, math.inf
        for o, d, h in ((c * (ox - self.cx) - s * (oy - self.cy), c * dx - s * dy, self.hx),
                        (s * (ox - self.cx) + c * (oy - self.cy), s * dx + c * dy, self.hy)):
            if abs(d) < 1e-12:
                if abs(o) > h:
                    return None
            else:
                t1, t2 = sorted(((-h - o) / d, (h - o) / d))
                lo, hi = max(lo, t1), min(hi, t2)
        return None if lo > hi or hi < 0 else max(lo, 0.0)

    def corners(self) -> list[tuple[float, float]]:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [(self.cx + c * px - s * py, self.cy + s * px + c * py)
                for px, py in ((-self.hx, -self.hy), (self.hx, -self.hy), (self.hx, self.hy), (-self.hx, self.hy))]


def _floats(text: str | None, n: int) -> list[float]:
    vals = [float(v) for v in (text or "").split()]
    return (vals + [0.0] * n)[:n]


@dataclass
class Room:
    obstacles: list[Box]
    half: float              # the floor's half extent, m
    sensor_z: float          # the range sensor's height, m
    body_radius: float = 0.10

    @classmethod
    def from_model(cls, xml: str | Path, body_radius: float = 0.10) -> "Room":
        root = ET.parse(xml).getroot()
        world = root.find("worldbody")
        assert world is not None
        boxes: list[Box] = []

        def add(geom: ET.Element, ox: float, oy: float, oz: float) -> None:
            if geom.get("type") != "box":
                return
            px, py, pz = _floats(geom.get("pos"), 3)
            hx, hy, hz = _floats(geom.get("size"), 3)
            yaw = math.radians(_floats(geom.get("euler"), 3)[2])
            boxes.append(Box(geom.get("name") or "box", ox + px, oy + py, hx, hy, yaw, oz + pz + hz))

        for geom in world.findall("geom"):
            add(geom, 0, 0, 0)
        sensor_z = 0.28
        for body in world.findall("body"):
            bx, by, bz = _floats(body.get("pos"), 3)
            if body.find("freejoint") is not None:      # the rover itself
                pan = body.find("body[@name='pan']")
                site = pan.find("site[@name='range']") if pan is not None else None
                if pan is not None and site is not None:
                    sensor_z = bz + _floats(pan.get("pos"), 3)[2] + _floats(site.get("pos"), 3)[2]
                continue
            for geom in body.findall("geom"):
                add(geom, bx, by, bz)
        floor = world.find("geom[@type='plane']")
        half = _floats(floor.get("size"), 3)[0] if floor is not None else 2.5
        return cls(boxes, half, sensor_z, body_radius)

    def visible(self, box: Box) -> bool:
        """The range sensor's beam passes over a box whose top is below it."""
        return box.top > self.sensor_z

    def clearances(self, x: float, y: float) -> dict[str, float]:
        """Gap between the rover's body and each obstacle, m (negative: overlapping)."""
        return {b.name: b.distance(x, y) - self.body_radius for b in self.obstacles}

    def ahead_m(self, x: float, y: float, yaw_deg: float, sensor_ahead: float = 0.135) -> float:
        """How far ahead of the sensor straight on, within the body's width, the nearest obstacle the
        sensor can see is, m (inf: none). The sensor sits `sensor_ahead` m ahead of the body's centre (the
        twin's: the pan axis 8 cm out and the sensor 5.5 cm beyond it). This is what the firmware's slow
        zone is there for, whatever the beam: the range's own value also counts what is beside the path."""
        yaw = math.radians(yaw_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        best = math.inf
        for lateral in (-self.body_radius, 0.0, self.body_radius):
            ox, oy = x + sensor_ahead * c - lateral * s, y + sensor_ahead * s + lateral * c
            for b in self.obstacles:
                if self.visible(b):
                    t = b.ray(ox, oy, c, s)
                    if t is not None:
                        best = min(best, t)
        return best

    def region(self, x: float, y: float, inside: float = 0.15) -> str:
        """The room as a 3 x 3 grid: "r<row>c<col>" (row 0 south, col 0 west); "" within `inside` m of a
        cell boundary, so a start on a boundary does not count twice."""
        cell = 2 * self.half / 3
        out = []
        for v in (y, x):
            u = (v + self.half) / cell
            k = min(2, max(0, int(u)))
            if min(u - k, k + 1 - u) * cell < inside and 0 < u < 3:
                return ""
            out.append(k)
        return f"r{out[0]}c{out[1]}"

    def quadrant(self, x: float, y: float, inside: float = 0.25) -> str:
        """NE, NW, SE or SW; "" within `inside` m of the centre lines."""
        if abs(x) < inside or abs(y) < inside:
            return ""
        return ("N" if y > 0 else "S") + ("E" if x > 0 else "W")


def path_length(path: list[tuple[float, float]]) -> float:
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def plot(room: Room, path: list[tuple[float, float, float]], out: str | Path, title: str,
         lines: list[str] = (), marks: list[tuple[float, float, str]] = ()) -> None:
    """A top view: obstacles (hatched: below the sensor), the path coloured by time (blue to red), start
    (circle with heading) and end (square), the closest approach. path: (x, y, yaw_deg)."""
    from PIL import Image, ImageDraw

    scale, margin, panel = 140, 30, 330
    size = int(2 * room.half * scale)
    img = Image.new("RGB", (size + 2 * margin + panel, size + 2 * margin), "white")
    d = ImageDraw.Draw(img)

    def px(x: float, y: float) -> tuple[float, float]:
        return margin + (x + room.half) * scale, margin + (room.half - y) * scale

    for i in range(-int(room.half), int(room.half) + 1):        # 1 m grid
        d.line([px(i, -room.half), px(i, room.half)], fill=(232, 232, 232))
        d.line([px(-room.half, i), px(room.half, i)], fill=(232, 232, 232))
    d.rectangle([px(-room.half, room.half), px(room.half, -room.half)], outline=(60, 60, 60), width=3)
    for b in room.obstacles:
        poly = [px(*c) for c in b.corners()]
        if b.name.startswith("wall"):
            continue
        if room.visible(b):
            d.polygon(poly, fill=(196, 150, 100), outline=(110, 70, 30))
        else:
            hatch = Image.new("RGB", img.size, (240, 225, 205))
            hd = ImageDraw.Draw(hatch)
            for k in range(-img.size[1], img.size[0], 8):
                hd.line([(k, img.size[1]), (k + img.size[1], 0)], fill=(180, 140, 100))
            mask = Image.new("L", img.size, 0)
            ImageDraw.Draw(mask).polygon(poly, fill=255)
            img.paste(hatch, (0, 0), mask)
            d.polygon(poly, outline=(110, 70, 30))
            cx, cy = px(b.cx, b.cy)
            d.text((cx - 36, cy + 26), "below sensor", fill=(110, 70, 30))
        if b.name.endswith("_head"):
            continue
        cx, cy = px(b.cx, b.cy)
        d.text((cx - 18, cy - 5), b.name, fill=(40, 20, 0))
    n = len(path)
    for i in range(n - 1):
        f = i / max(1, n - 2)
        color = (int(40 + 215 * f), 60, int(255 - 215 * f))
        d.line([px(path[i][0], path[i][1]), px(path[i + 1][0], path[i + 1][1])], fill=color, width=3)
    if path:
        x, y, yaw = path[0]
        r = room.body_radius * scale
        sx, sy = px(x, y)
        d.ellipse([sx - r, sy - r, sx + r, sy + r], outline=(0, 0, 200), width=2)
        hx, hy = px(x + 0.25 * math.cos(math.radians(yaw)), y + 0.25 * math.sin(math.radians(yaw)))
        d.line([(sx, sy), (hx, hy)], fill=(0, 0, 200), width=3)
        ex, ey = px(path[-1][0], path[-1][1])
        d.rectangle([ex - 6, ey - 6, ex + 6, ey + 6], outline=(200, 0, 0), width=3)
        worst = min(range(n), key=lambda i: min(room.clearances(path[i][0], path[i][1]).values()))
        wx, wy = px(path[worst][0], path[worst][1])
        d.ellipse([wx - r, wy - r, wx + r, wy + r], outline=(0, 150, 0), width=2)
    for x, y, label in marks:
        mx, my = px(x, y)
        d.ellipse([mx - 4, my - 4, mx + 4, my + 4], fill=(0, 0, 0))
        d.text((mx + 6, my - 6), label, fill=(0, 0, 0))
    tx = size + 2 * margin
    d.text((tx, margin), title, fill=(0, 0, 0))
    for i, line in enumerate(lines):
        d.text((tx, margin + 22 + 16 * i), line, fill=(0, 0, 0))
    ly = margin + 22 + 16 * len(lines) + 20
    for text, color in (("path: blue (start) to red (end)", (120, 60, 180)),
                        ("blue circle + bar: start pose and heading", (0, 0, 200)),
                        ("red square: end", (200, 0, 0)),
                        ("green circle: closest approach (body)", (0, 150, 0)),
                        ("hatched: obstacle below the range sensor", (110, 70, 30))):
        d.text((tx, ly), text, fill=color)
        ly += 16
    img.save(out)
