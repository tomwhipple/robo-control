"""Debug: how many 1 s steps pass each test of the free-floor pool, per recording."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from floor_opinion_lib import Rec  # noqa: E402

for rec in sys.argv[1:]:
    r = Rec(rec)
    n = a = b = c = 0
    t = r.ft[0] + 3
    fs = []
    while t < r.ft[-1] - 6:
        f, l, h = r.forward_move(t, 4.0)
        n += 1
        fs.append(f)
        a += f >= 0.5
        b += f >= 0.5 and abs(l) <= 0.12
        c += f >= 0.5 and abs(l) <= 0.12 and abs(h) <= 0.2
        t += 1.0
    print(rec, "steps", n, "fwd>=0.5", a, "+lat", b, "+turn", c, "max fwd %.2f" % max(fs), "odom span", r.od_t[0], r.od_t[-1], "frames", r.ft[0], r.ft[-1])
