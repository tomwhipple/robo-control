"""Survey: for each recording, the frame time range and the camera stops of the explore trace. usage: floor_opinion_survey.py REC..."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from floor_opinion_lib import Rec, load_csv  # noqa: E402

for name in sys.argv[1:]:
    R = Rec(name)
    print("== %s frames %d t %.1f..%.1f  color shape %s" % (name, len(R.r), R.ft[0], R.ft[-1], R.color(0).shape if name == sys.argv[1] else ""))
    tr = R.tr
    if tr and "stop_n" in tr:
        prev = 0
        for i in range(len(tr["stop_n"])):
            n = int(tr["stop_n"][i])
            if n > prev:
                print("  stop %d t=%.1f frame_t=%.3f by=%s range=%.0f bearing=%.0f" % (n, tr["t_s"][i], tr["stop_frame_ms"][i] / 1000.0, tr["stop_by"][i], tr["stop_range_cm"][i], tr["stop_bearing"][i]))
            prev = n
    else:
        v = R.od["v_mps"]
        print("  no trace; odom max v %.2f, path m %.2f" % (np.nanmax(np.abs(v)), np.nansum(np.abs(v[1:]) * np.diff(R.od_t))))
