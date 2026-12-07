"""The 2026-12-06 vision benchmark's recorded frames and replies, which the labeller's tests replay (robo-control#99).

They live on the lab server (~/rover-data/vision-bench/2026-12-06, or $ROBO_LABELLER_BENCH) and are never committed;
a test that needs them is skipped, with the reason, where they are not.
"""
import json
import os
from pathlib import Path

import pytest

BENCH = Path(os.environ.get("ROBO_LABELLER_BENCH", Path.home() / "rover-data" / "vision-bench" / "2026-12-06"))
needs_bench = pytest.mark.skipif(not (BENCH / "frames").is_dir(), reason=f"the benchmark's recordings are not at {BENCH}")
GOOD_MODEL = "qwen3.5_ctx96k"
LOOPING_MODEL = "qwen3-vl_8b-instruct"      # 12 of its 30 replies ran into the token cap repeating a box


def frames() -> list[Path]:
    return sorted((BENCH / "frames").glob("*.jpg"))


def raw(model: str, frame: Path | str, rep: int = 0) -> dict:
    stem = Path(frame).stem
    return json.loads((BENCH / "raw" / model / f"{stem}__r{rep}.json").read_text())


def reference() -> dict:
    return json.loads((BENCH / "reference.json").read_text())
