"""Build the candidate frame set (before eye checks): floor_opinion_build.py OUTDIR
Writes OUTDIR/<id>.jpg (the recording's own JPEG), <id>_o.jpg (copy with the strip outlined), <id>_z.jpg (zoomed crop of the strip),
OUTDIR/candidates.json (id, rec, t, class guess, source, note) and contact sheets OUTDIR/sheet_<class>_<n>.jpg (20 frames each, the outlined copy).
Read only on the recordings."""
import json
import math
import os
import random
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from floor_opinion_lib import Rec, corridor_crop, draw_corridor  # noqa: E402

out = sys.argv[1]
os.makedirs(out, exist_ok=True)
rng = random.Random(99)
recs = {}


def R(name):
    if name not in recs:
        recs[name] = Rec(name)
    return recs[name]


cands = []


def add(rec, t, cls, source, note=""):
    r = R(rec)
    i = r.nearest_frame(t)
    if abs(r.ft[i] - t) > 0.4:
        return
    for c in cands:
        if c["rec"] == rec and abs(c["t"] - r.ft[i]) < 0.12:
            return
    cands.append(dict(rec=rec, i=i, t=round(float(r.ft[i]), 3), cls=cls, source=source, note=note))


def stops(rec):
    tr = R(rec).tr
    res = []
    prev = 0
    for k in range(len(tr["stop_n"])):
        n = int(tr["stop_n"][k])
        if n > prev:
            res.append((float(tr["stop_frame_ms"][k]) / 1000.0, str(tr["stop_by"][k]), float(tr["stop_range_cm"][k])))
        prev = n
    return res


def stop_in(rec, a, b):
    return any(a <= s[0] <= b for s in stops(rec))


# ---- OBSTACLE
hallway = "20261210-214519"
right = [3076.232, 3094.761, 3109.158, 3118.090, 3122.356, 3160.748, 3330.179, 3333.779, 3348.576, 3373.770, 3376.436]
for t in right:
    for d in (0.0, 0.3, 0.6):
        add(hallway, t - d, "obstacle", "214519 stop judged right", "stop %.1f -%.1f" % (t, d))
for t, n in ((2954.924, "11 cm foot"), (3246.063, "bound at the tray")):
    for d in (0.0, 0.3):
        add(hallway, t - d, "obstacle", "214519 foot/bound stop", n)
for rec in ("20261210-210038", "20261210-211543"):
    for t, by, rg in stops(rec):
        if rg != 30:
            for d in (0.0, 0.3):
                add(rec, t - d, "obstacle", "%s foot/bound stop (%.0f cm)" % (rec, rg), "foot or bound")
for t in (1325.6, 1325.9, 1326.2, 1326.5):
    add("20261210-211543", t, "obstacle", "desk leg contact", "desk leg, white, thin")
for t in (233.9, 239.9, 241.9, 243.9, 245.9, 287.9, 299.9):
    add("20261210-210038", t, "obstacle", "dog frames of the faults doc", "dog")
old = ["20261209-233118", "20261209-234020", "20261210-001129", "20261210-001645", "20261210-002726", "20261210-003452", "20261210-004214"]
allold = []
for rec in old:
    for s in stops(rec):
        allold.append((rec, s))
for k, (rec, s) in enumerate(allold):
    if k % 4 == 0:
        add(rec, s[0], "obstacle", "%s foot stop at %.0f cm (12-09/10 early run)" % (rec, s[2]), "old foot stop")
for t in (5123.6, 5124.6, 5125.6, 5126.6, 5127.4):
    add("20261210-004214", t, "obstacle", "bins frames 466.6-470.4 s", "bins")

# ---- FLOOR: wrong and doubtful stops of 214519
for t, cls in ((3343.510, "floor_wrong"), (3384.168, "floor_wrong"), (3358.707, "floor_doubtful"), (3361.640, "floor_doubtful"), (3404.964, "floor_doubtful")):
    for d in (-0.3, 0.0, 0.3):
        add(hallway, t - d, cls, "214519 stop judged wrong/doubtful", "stop %.1f" % t)


# ---- FLOOR: hand drive: frames whose ground the body drove over 0.5-1.0 s later
def drives(r, t, dt=1.0, fmin=0.15, lat=0.08, turn=0.12):
    f, l, h = r.forward_move(t, dt)
    return f >= fmin and abs(l) <= lat and abs(h) <= turn


hd = R("20261210-230641")
tt = hd.ft[0] + 0.5
hand = []
while tt < hd.ft[-1] - 1.2:
    if drives(hd, tt, 2.0, 0.3, lat=0.15, turn=0.3) and drives(hd, tt, 1.0, 0.1, lat=0.1, turn=0.2):
        hand.append(tt)
    tt += 0.5
for t in hand:
    add("20261210-230641", t, "floor_hand", "hand drive, drove over it within 1 s", "hand drive")

# ---- FLOOR: free floor of exploring legs that ran 0.5 m or more without a stop
pool = []
for rec in ("20261210-210038", "20261210-211543", "20261210-212102", "20261210-212737", "20261210-213034", "20261210-213254", "20261210-213613",
            "20261210-213838", "20261210-214519", "20261210-215348", "20261210-215658", "20261210-223003", "20261210-224504", "20261210-225023"):
    r = R(rec)
    ss = [s[0] for s in stops(rec)] if r.tr and "stop_n" in r.tr else []
    t = r.ft[0] + 3
    while t < r.ft[-1] - 6:
        f, l, h = r.forward_move(t, 8.0)
        f1, l1, h1 = r.forward_move(t, 1.5)
        if f >= 0.6 and abs(l) <= 0.2 and abs(h) <= 0.3 and f1 >= 0.08 and abs(h1) <= 0.15 and not any(t - 0.2 <= s <= t + 8.5 for s in ss):
            pool.append((rec, t))
        t += 1.0
rng.shuffle(pool)
chosen = []
for rec, t in pool:
    if any(rc == rec and abs(tc - t) < 3 for rc, tc in chosen):
        continue
    chosen.append((rec, t))
hall = [c for c in chosen if c[0] == hallway][:30]
rest = [c for c in chosen if c[0] != hallway]
byrec = {}
for c in rest:
    byrec.setdefault(c[0], []).append(c)
rest2 = []
for k in range(10):
    for rec in byrec:
        if k < len(byrec[rec]):
            rest2.append(byrec[rec][k])
for rec, t in hall + rest2[:60]:
    add(rec, t, "floor_free", "exploring leg that ran 0.5 m or more", "hallway" if rec == hallway else "lab")

# ---- extra hallway free floor (the hallway's legs were short): the body moved 0.3 m or more straight within 4 s, no stop around it
r = R(hallway)
ss = [s[0] for s in stops(hallway)]
t = r.ft[0] + 3
extra = []
while t < r.ft[-1] - 6:
    f, l, h = r.forward_move(t, 4.0)
    f1, l1, h1 = r.forward_move(t, 1.5)
    if f >= 0.3 and abs(l) <= 0.12 and abs(h) <= 0.2 and f1 >= 0.08 and abs(h1) <= 0.15 and not any(t - 0.2 <= s <= t + 4.5 for s in ss):
        extra.append(t)
    t += 1.0
last = -99.0
k = 0
for t in extra:
    if t - last >= 3.0 and k < 18:
        before = len(cands)
        add(hallway, t, "floor_free", "hallway: moved 0.3 m or more within 4 s, no stop", "hallway")
        if len(cands) > before:
            last = t
            k += 1

# ---- write
for n, c in enumerate(cands):
    c["id"] = "%s_%04d" % (c["cls"][:3], n)
    r = R(c["rec"])
    i = c["i"]
    _, _, off, size, _ = r.r.frames[i]
    r.r._bin.seek(off)
    raw = r.r._bin.read(size)
    open(os.path.join(out, c["id"] + ".jpg"), "wb").write(raw)
    img = r.color(i)
    pan = r.pan(r.ft[i])
    c["pan"] = round(float(pan), 1)
    o, frac, _ = draw_corridor(img, pan)
    c["strip_in_picture"] = round(frac, 2)
    cv2.imwrite(os.path.join(out, c["id"] + "_o.jpg"), o, [cv2.IMWRITE_JPEG_QUALITY, 92])
    cv2.imwrite(os.path.join(out, c["id"] + "_z.jpg"), corridor_crop(img, pan), [cv2.IMWRITE_JPEG_QUALITY, 92])
json.dump(cands, open(os.path.join(out, "candidates.json"), "w"), indent=1)
from collections import Counter  # noqa: E402
print(Counter(c["cls"] for c in cands), len(cands))
