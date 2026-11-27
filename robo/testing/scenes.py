"""Generated camera pictures for the fake adapter's MJPEG streams: a crude mast view and a top-down view."""
from __future__ import annotations

import math
import time
from typing import TYPE_CHECKING

from PIL import ImageDraw

if TYPE_CHECKING:
    from robo.testing.fake_adapter import FakeAdapter


def mast_painter(adapter: "FakeAdapter"):
    def paint(d: ImageDraw.ImageDraw, w: int, h: int, n: int) -> None:
        rng = adapter.range_cm
        dist_m = 4.5 if rng is None else max(0.05, rng / 100)
        horizon = h // 2
        d.rectangle([0, 0, w, h], fill=(58, 62, 70))
        wall_h = min(h * 0.95, h * 0.18 / dist_m * 1.4)
        top, bottom = horizon - wall_h * 0.6, horizon + wall_h * 0.4
        d.rectangle([0, top, w, bottom], fill=(176, 160, 132))
        d.rectangle([0, bottom, w, h], fill=(92, 80, 66))
        for i in range(0, w, 64):
            x = (i - (adapter.pan_applied - 90) * 6) % (w + 64) - 32
            d.line([x, top, x, bottom], fill=(150, 136, 110), width=3)
        for k in range(1, 6):
            y = bottom + (h - bottom) * (k / 6) ** 1.6
            d.line([0, y, w, y], fill=(80, 70, 58), width=1)
        d.text((w - 190, h - 40), f"test scene  pan {adapter.pan_applied:5.1f} deg", fill=(240, 240, 240))
        d.text((w - 190, h - 24), time.strftime("%H:%M:%S") + f"  frame {n}", fill=(240, 240, 240))
    return paint


def overview_painter(adapter: "FakeAdapter"):
    def paint(d: ImageDraw.ImageDraw, w: int, h: int, n: int) -> None:
        d.rectangle([0, 0, w, h], fill=(36, 38, 44))
        world = adapter.world
        if world is None:
            d.text((20, 20), "no world", fill=(200, 200, 200))
            return
        m = 24
        s = min((w - 2 * m) / world.w, (h - 2 * m) / world.d)
        ox, oy = (w - world.w * s) / 2, (h - world.d * s) / 2

        def px(x: float, y: float) -> tuple[float, float]:
            return ox + x * s, oy + (world.d - y) * s

        d.rectangle([*px(0, world.d), *px(world.w, 0)], fill=(70, 74, 82), outline=(200, 200, 200), width=3)
        for gx in range(1, int(world.w)):
            d.line([px(gx, 0), px(gx, world.d)], fill=(84, 88, 96))
        for gy in range(1, int(world.d)):
            d.line([px(0, gy), px(world.w, gy)], fill=(84, 88, 96))
        cx, cy = px(world.x, world.y)
        r = 0.1 * s
        c, sn = math.cos(world.heading), math.sin(world.heading)
        if adapter.range_cm is not None:
            ex, ey = px(world.x + c * (0.1 + adapter.range_cm / 100), world.y + sn * (0.1 + adapter.range_cm / 100))
            d.line([cx, cy, ex, ey], fill=(255, 196, 64), width=1)
        d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(90, 170, 255), outline=(230, 230, 230), width=2)
        d.line([cx, cy, cx + c * r * 1.4, cy - sn * r * 1.4], fill=(255, 255, 255), width=3)
        d.text((w - 220, h - 18), f"x {world.x:.2f} m  y {world.y:.2f} m", fill=(230, 230, 230))
    return paint
