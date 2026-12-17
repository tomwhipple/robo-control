#!/usr/bin/env python3
"""Render the staged decisions of one saved map revision to a PNG and print its brief (no model is asked).

    PYTHONPATH=<worktree>:<worktree>/build/gen/py python tools/director_look.py MAP_ID REV OUT.png
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np  # noqa: E402

from robo import slam  # noqa: E402
from robo.director import brief, render  # noqa: E402
from robo.testing import director_stage as stage  # noqa: E402


def main(argv: list[str]) -> int:
    map_id, rev, out = argv[1], int(argv[2]), Path(argv[3])
    sc = stage.scenario(map_id, rev)
    m = sc.saved
    png = render.render_png((m.occ, m.x0, m.y0), m.cell_m, sc.msg.pose, sc.msg.candidates, sc.trail, sc.objects)
    out.write_bytes(png)
    print(brief.brief_text(sc.msg, sc.objects, sc.past))
    print(f"\n{len(png)} bytes; nearest by way: #{sc.nearest}; known cells {int(np.count_nonzero(m.occ))}; "
          f"{len(sc.msg.candidates)} candidates; {slam.CELL_M} m cells; read from {m.source} {m.origin}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
