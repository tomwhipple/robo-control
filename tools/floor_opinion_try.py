"""Try the corridor drawing: floor_opinion_try.py REC T OUT.jpg  (side by side: plain, outlined)."""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from floor_opinion_lib import Rec, draw_corridor, corridor_crop  # noqa: E402

R = Rec(sys.argv[1])
t = float(sys.argv[2])
i = R.nearest_frame(t)
img = R.color(i)
pan = R.pan(R.ft[i])
o, frac, px = draw_corridor(img, pan, far=1.0)
print("frame", i, "t", R.ft[i], "pan", pan, "corridor inside picture", round(frac, 3))
print(np.round(px[[0, 11, 12, 23]]))
cv2.imwrite(sys.argv[3], np.hstack([o, cv2.resize(corridor_crop(img, pan), (o.shape[1], o.shape[0]))]))
