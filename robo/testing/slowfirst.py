"""The order of the tests under pytest-xdist: the slow ones first, longest first (docs/gate-cost.md).

xdist hands a worker its next test while the one before still runs and never takes it back, so a 20 s test queued
behind a 45 s one waits for it while other workers go idle. In the collection's order (alphabetical, with
test_video_from and test_wander last) one worker ended 35 s after the rest. With the slow tests first, what is
left for the end is short. tests/slow_tests.tsv holds their seconds, as `tools/slow_tests.py <junit.xml>` writes
them. It is a hint for the order only: a test missing from it, or gone since, runs all the same.
"""
from __future__ import annotations

from pathlib import Path
from typing import TypeVar

T = TypeVar("T")


def read(path: Path) -> dict[str, float]:
    """{`module::function`: seconds} of a slow_tests.tsv; {} when it is missing or cannot be read."""
    try:
        rows = [line.split("\t") for line in path.read_text().splitlines() if line.strip() and not line.startswith("#")]
        return {key.strip(): float(seconds) for seconds, key in rows}
    except (OSError, ValueError):
        return {}


def slow_first(units: list[tuple[list[str], list[T]]], seconds: dict[str, float]) -> list[T]:
    """The items of `units`, the slow units first. A unit is what xdist gives one worker whole (a group's tests,
    or one test): the keys of its tests in `seconds`, and the tests. A unit's time is the sum of its tests';
    units with none keep the collection's order, after the others."""
    weighed = [(sum(seconds.get(k, 0.0) for k in keys), n, items) for n, (keys, items) in enumerate(units)]
    weighed.sort(key=lambda u: (-u[0], u[1]))
    return [item for _, _, items in weighed for item in items]
