"""Shared reading code for the floor second-opinion experiment (robo-control#99, docs/2026-12-10-floor-second-opinion.md).

Reads rover recordings (read only) with rover-bot's own reader (tools/board_truth.py, copied by path: the worktree is not modified), the odometry
(odom.csv) and the explore trace, and draws the corridor the body would sweep into a copy of a frame.
"""
import math
import os
import sys

import cv2
import numpy as np

ROVER_TOOLS = "/home/claw/code/rover-bot/.claude/worktrees/floor-model/tools"
REC_ROOT = os.path.expanduser("~/rover-data/recordings")
if ROVER_TOOLS not in sys.path:
    sys.path.insert(0, ROVER_TOOLS)
from board_truth import Recording  # noqa: E402

FOCAL, CX, CY = 631.85, 324.0, 243.0
CAM_H = 0.165                 # lens height above the floor
PITCH_UP = math.radians(4.7)  # looks up at pan 0
ROLL = math.radians(2.1)
LENS_AHEAD = 0.13             # lens ahead of the axle (slam_cam_ahead_mm); the front is 0.10 ahead of the axle (3 cm behind the lens)
FRONT = 0.10
HALF_W = 0.13                 # half width swept by the body
SWEEP = 0.40                  # the corridor: from the front to 0.4 m beyond it
VIS0, VIS1 = 0.73, 1.33       # the strip drawn: first visible floor (0.60 m from the lens) to 0.6 m further, axle-relative


def load_csv(path):
    lines = open(path).read().splitlines()
    cols = lines[0].split(",")
    rows = [ln.split(",") for ln in lines[1:] if ln]
    out = {}
    for i, c in enumerate(cols):
        try:
            out[c] = np.array([float(r[i]) if i < len(r) and r[i] != "" else math.nan for r in rows])
        except ValueError:
            out[c] = np.array([r[i] if i < len(r) else "" for r in rows])
    return out


def project(points_body, pan_deg):
    """Body-frame ground points (N, 2: X forward from the axle, Y left) -> pixel (N, 2), with a depth > 0 mask. Pan positive to the left."""
    th = math.radians(pan_deg)
    f = np.array([math.cos(th) * math.cos(PITCH_UP), math.sin(th) * math.cos(PITCH_UP), math.sin(PITCH_UP)])
    r = np.array([math.sin(th), -math.cos(th), 0.0])
    u = np.cross(r, f)
    # roll: positive with the right side down, about the optical axis
    c, s = math.cos(ROLL), math.sin(ROLL)
    r, u = c * r - s * u, s * r + c * u
    p = np.asarray(points_body, float)
    d = np.stack([p[:, 0] - LENS_AHEAD, p[:, 1], np.full(len(p), -CAM_H)], axis=1)
    z = d @ f
    xr = d @ r
    yu = d @ u
    with np.errstate(divide="ignore", invalid="ignore"):
        px = CX + FOCAL * xr / z
        py = CY - FOCAL * yu / z
    return np.stack([px, py], axis=1), z > 0.02


def corridor_polygon(x0=FRONT, x1=FRONT + SWEEP, n=12):
    xs = np.linspace(x0, x1, n)
    left = [(x, HALF_W) for x in xs]
    right = [(x, -HALF_W) for x in xs[::-1]]
    return np.array(left + right)


def draw_corridor(img_bgr, pan_deg, far=0.0):
    """A copy of the picture with the corridor outlined. far > 0 also outlines the corridor's continuation out to FRONT + far metres (thinner, other colour).
    Returns (copy, fraction of the 0.4 m corridor's area inside the picture, polygon pixel points)."""
    # The 0.4 m sweep (axle +0.10 .. +0.50 m) lies below the picture (floor is first seen 0.57 m from the lens = 0.70 m from the axle), so the outline
    # drawn is the strip the body would sweep NEXT: from the first visible floor (VIS0) to VIS1, same width.
    out = img_bgr.copy()
    h, w = out.shape[:2]
    poly = corridor_polygon(VIS0, VIS1)
    px, ok = project(poly, pan_deg)
    inside = 0.0
    if ok.all():
        pts = np.round(px).astype(np.int32)
        cv2.polylines(out, [pts], True, (0, 255, 255), 1, cv2.LINE_AA)
        m = np.zeros((h, w), np.uint8)
        cv2.fillPoly(m, [np.clip(pts, -3000, 3000)], 1)
        m_full = np.zeros((h * 3, w * 3), np.uint8)
        cv2.fillPoly(m_full, [np.clip(pts + np.array([w, h]), -3000, 3000)], 1)
        tot = m_full.sum()
        inside = float(m.sum()) / tot if tot else 0.0
    return out, inside, px


def corridor_crop(img_bgr, pan_deg, far=0.9):
    """A zoomed crop of the picture around the corridor out to FRONT + far metres, scaled to 648 wide at most."""
    poly = corridor_polygon(VIS0, VIS1)
    px, ok = project(poly, pan_deg)
    h, w = img_bgr.shape[:2]
    px = px[ok] if ok.any() else np.array([[w / 2, h * 0.8]])
    x0 = int(max(0, px[:, 0].min() - 40))
    x1 = int(min(w, px[:, 0].max() + 40))
    y0 = int(max(0, px[:, 1].min() - 40))
    y1 = int(min(h, max(px[:, 1].max() + 10, h * 0.55)))
    y0 = min(y0, int(h * 0.45))
    if x1 - x0 < 160:
        c = (x0 + x1) // 2
        x0, x1 = max(0, c - 80), min(w, c + 80)
    if y1 - y0 < 120:
        y0 = max(0, y1 - 120)
    crop = img_bgr[y0:y1, x0:x1]
    sc = min(2.0, 648.0 / max(1, crop.shape[1]))
    return cv2.resize(crop, None, fx=sc, fy=sc, interpolation=cv2.INTER_CUBIC)


class Rec:
    def __init__(self, name):
        self.name = name
        self.dir = os.path.join(REC_ROOT, name)
        self.r = Recording(self.dir)
        self.tr = load_csv(self.dir + "/explore-trace.csv") if os.path.exists(self.dir + "/explore-trace.csv") else {}
        self.od = load_csv(self.dir + "/odom.csv")
        self.od_t = self.od["t_ns"] / 1e9
        self.ft = np.array([self.r.t(i) for i in range(len(self.r))])

    def nearest_frame(self, t):
        i = int(np.argmin(np.abs(self.ft - t)))
        return i

    def pose_at(self, t):
        x = np.interp(t, self.od_t, self.od["x_mm"]) / 1000.0
        y = np.interp(t, self.od_t, self.od["y_mm"]) / 1000.0
        h = math.radians(float(np.interp(t, self.od_t, np.unwrap(np.radians(self.od["heading_deg"])) * 180 / math.pi))) if False else None
        hs = np.unwrap(np.radians(self.od["heading_deg"]))
        h = float(np.interp(t, self.od_t, hs))
        return x, y, h

    def forward_move(self, t, dt):
        """Displacement of the body from t to t+dt expressed in the body frame at t: (forward, left, turn rad)."""
        x0, y0, h0 = self.pose_at(t)
        x1, y1, h1 = self.pose_at(t + dt)
        dx, dy = x1 - x0, y1 - y0
        return dx * math.cos(h0) + dy * math.sin(h0), -dx * math.sin(h0) + dy * math.cos(h0), h1 - h0

    def color(self, i):
        r = self.r
        _, _, off, size, _ = r.frames[i]
        r._bin.seek(off)
        buf = np.frombuffer(r._bin.read(size), np.uint8)
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)

    def pan(self, t):
        return self.r.pan_at(t)
