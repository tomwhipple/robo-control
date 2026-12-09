"""Keyframe pictures for the fake room (robo/testing/slam_fake.py), served over HTTP as a robot serves its keyframes.

Stateless: the URL carries the pose the picture is taken from,
`/keyframes/<id>.jpg?x=<m>&y=<m>&yaw=<rad>&pan=<rad>`, and the picture is the fake room's objects drawn through the
fake camera from there (`robo.console.mapmodel.project`: a pinhole, no distortion), so a keyframe shows the objects it
should, where it should. `FakeSlam(image_base=server.base)` gives its keyframes such URLs.
"""
from __future__ import annotations

import io
import math
import threading
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from PIL import Image, ImageDraw

import robo_v1_pb2 as pb
from robo.console.mapmodel import footprint_corners, project
from robo.testing.slam_fake import CAMERA, OBJECTS

COLOURS = {"crate": (196, 140, 72), "bin": (70, 120, 200), "rug": (150, 64, 60)}


def keyframe_url(base: str, kid: int, pose: pb.Pose2D, pan_rad: float) -> str:
    q = urllib.parse.urlencode({"x": f"{pose.x_m:.4f}", "y": f"{pose.y_m:.4f}", "yaw": f"{pose.yaw_rad:.5f}",
                                "pan": f"{pan_rad:.5f}"})
    return f"{base}/keyframes/{kid}.jpg?{q}"


def _hull(pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    pts = sorted(set(pts))
    if len(pts) < 3:
        return pts

    def cross(o, a, b) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list = []
    upper: list = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def render(kid: int, pose: pb.Pose2D, pan_rad: float) -> bytes:
    """The JPEG of keyframe `kid` taken from `pose` with the head at `pan_rad`."""
    kf = pb.Keyframe(id=kid, pose=pose, pan_rad=pan_rad, camera=CAMERA)
    w, h = CAMERA.width, CAMERA.height
    img = Image.new("RGB", (w, h), (58, 62, 70))
    d = ImageDraw.Draw(img)
    horizon = CAMERA.cy - CAMERA.fy * math.tan(CAMERA.mount_pitch_rad)
    d.rectangle([0, horizon, w, h], fill=(92, 80, 66))
    objects = []
    for i, (name, _conf, label, (cx, cy, sx, sy, yaw)) in enumerate(OBJECTS, 1):
        o = pb.MapObject(id=i, label=label, x_m=cx, y_m=cy, size_x_m=sx, size_y_m=sy, yaw_rad=yaw,
                         height_m=0.0 if name == "rug" else 0.25)
        objects.append((math.dist((pose.x_m, pose.y_m), (cx, cy)), name, o))
    for _, name, o in sorted(objects, key=lambda e: -e[0]):             # the far ones first
        pts = [project(kf, *c) for c in footprint_corners(o)]
        if any(p is None for p in pts):
            continue
        poly = _hull(pts)
        colour = COLOURS.get(name, (180, 180, 180))
        d.polygon(poly, fill=colour, outline=tuple(int(c * 0.6) for c in colour))
        if o.height_m > 0:
            top = [p for p, c in zip(pts, footprint_corners(o)) if c[2] > 0]
            d.polygon(_hull(top), fill=tuple(min(255, int(c * 1.25)) for c in colour))
        x0, y0 = min(p[0] for p in poly), min(p[1] for p in poly)
        d.text((max(x0, 0) + 4, max(y0, 0) + 4), name, fill=(250, 250, 250))
    d.text((8, h - 18), f"keyframe {kid}  pan {math.degrees(pan_rad):+.0f} deg", fill=(240, 240, 240))
    buf = io.BytesIO()
    img.save(buf, "JPEG", quality=85)
    return buf.getvalue()


class KeyframeServer:
    def __init__(self) -> None:
        server = self
        self.requests = 0

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args) -> None:
                pass

            def do_GET(self) -> None:
                server.requests += 1
                url = urllib.parse.urlparse(self.path)
                name = url.path.rsplit("/", 1)[-1]
                q = urllib.parse.parse_qs(url.query)
                try:
                    kid = int(name.removesuffix(".jpg"))
                    pose = pb.Pose2D(x_m=float(q["x"][0]), y_m=float(q["y"][0]), yaw_rad=float(q["yaw"][0]))
                    body = render(kid, pose, float(q["pan"][0]))
                except (KeyError, ValueError):
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.daemon_threads = True
        self.base = f"http://127.0.0.1:{self.server.server_address[1]}"
        self._thread = threading.Thread(target=self.server.serve_forever, name="keyframe-server", daemon=True)

    def start(self) -> "KeyframeServer":
        self._thread.start()
        return self

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()
