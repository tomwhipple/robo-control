#!/usr/bin/env python3
"""Print the system text, one staged brief and the answer schema exactly as the model gets them (no model is asked).

    PYTHONPATH=<worktree>:<worktree>/build/gen/py python tools/director_show.py [SUBSTRING OF A SCENARIO NAME]
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from robo.director import brief  # noqa: E402
from robo.testing import director_stage as stage  # noqa: E402


def main(argv: list[str]) -> int:
    want = argv[1] if len(argv) > 1 else "stopped 3x"
    sc = next(s for s in stage.all_scenarios() if want in s.name)
    print("SYSTEM:\n" + brief.system_text() + "\n")
    print(f"(read from {sc.saved.source} {sc.saved.origin})\n")
    print(f"USER ({sc.name}):\n" + brief.brief_text(sc.msg, sc.objects, sc.past, brief.Settings()) + "\n")
    print("FORMAT:\n" + json.dumps(brief.answer_schema([c.id for c in brief.offered(sc.msg)], False), indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
