#!/usr/bin/env python3
"""List, for each saved map revision, the frontiers the staging's finder sees (no model is asked).

    PYTHONPATH=<worktree>:<worktree>/build/gen/py python tools/director_survey.py

The revisions are the lab's map archive's ($ROBO_MAPS_DIR), and any it lacks from the pulled maps, each row saying which
(robo-control#137).
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from robo.testing import director_stage as stage  # noqa: E402

MAPS = [mid for mid, _ in stage.STAGED]


def main() -> int:
    for mid in MAPS:
        for rev in stage.saved_revisions(mid):
            sc = stage.scenario(mid, rev)
            c = sc.msg.candidates
            print(f"{mid} rev {rev} [{sc.saved.source} {sc.saved.origin}]: pose ({sc.msg.pose.x_m:.2f}, {sc.msg.pose.y_m:.2f}) "
                  f"stations {len(sc.trail)} "
                  f"{len(c)} frontiers, {sum(x.reachable for x in c)} reachable, nearest #{sc.nearest}: "
                  + "; ".join(f"#{x.id} ({x.x_m:.1f},{x.y_m:.1f}) e{x.size_m:.1f} w{x.path_m:.1f}" for x in c))
    return 0


if __name__ == "__main__":
    sys.exit(main())
