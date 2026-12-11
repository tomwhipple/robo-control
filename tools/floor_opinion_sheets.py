"""Contact sheets of the set: floor_opinion_sheets.py SETDIR [labels.json]  -> SETDIR/sheet_<class>_<n>.jpg (12 frames each, 4 x 3, outlined copy, id on each).
Uses labels.json (id -> class) when given, else the candidates' class guess."""
import json
import os
import sys

import cv2
import numpy as np

d = sys.argv[1]
cands = json.load(open(os.path.join(d, "candidates.json")))
if len(sys.argv) > 2:
    lab = json.load(open(sys.argv[2]))
    cands = [c for c in cands if c["id"] in lab]
    for c in cands:
        c["cls"] = lab[c["id"]]["cls"]
W, H = 400, 300
for cls in sorted({c["cls"] for c in cands}):
    items = [c for c in cands if c["cls"] == cls]
    for s in range(0, len(items), 12):
        tiles = []
        for c in items[s:s + 12]:
            im = cv2.imread(os.path.join(d, c["id"] + "_o.jpg"))
            im = cv2.resize(im, (W, H))
            label = "%s %s %.1f" % (c["id"][4:], c["rec"][-6:], c["t"])
            cv2.putText(im, label, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(im, label, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
            tiles.append(im)
        while len(tiles) < 12:
            tiles.append(np.zeros((H, W, 3), np.uint8))
        rows = [np.hstack(tiles[k:k + 4]) for k in range(0, 12, 4)]
        cv2.imwrite(os.path.join(d, "sheet_%s_%02d.jpg" % (cls, s // 12)), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 85])
