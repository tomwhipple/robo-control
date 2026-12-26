#!/usr/bin/env python3
"""Write tests/slow_tests.tsv, the seconds of the slow tests, from a pytest JUnit report (docs/gate-cost.md).

    make pytest PYTEST_ARGS="tests --junitxml=build/pytest-junit.xml"
    python3 tools/slow_tests.py build/pytest-junit.xml

tests/conftest.py runs the tests of that file first, longest first, under pytest-xdist. A row is
`<seconds>\\t<module>::<test function>`, the longest of a parametrized test's cases; tests under MIN_S are left
out. The file is a hint for the order only, so it needs writing again only when the slow tests have changed.
"""
from __future__ import annotations

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

MIN_S = 2.0
OUT = Path(__file__).resolve().parent.parent / "tests" / "slow_tests.tsv"
HEADER = ("# The slow tests and their seconds (setup, call and teardown), which pytest-xdist runs first: tests/conftest.py.\n"
          "# Written by tools/slow_tests.py from a JUnit report of `make pytest`; a hint for the order, nothing else.\n")


def slow_tests(junit: Path, min_s: float = MIN_S) -> dict[str, float]:
    """{`module::function`: seconds} of the test cases of a JUnit report that took at least min_s."""
    seconds: dict[str, float] = {}
    for case in ET.parse(junit).iter("testcase"):
        key = f"{case.get('classname', '').rsplit('.', 1)[-1]}::{case.get('name', '').split('[', 1)[0]}"
        seconds[key] = max(seconds.get(key, 0.0), float(case.get("time", 0)))
    return {k: s for k, s in seconds.items() if s >= min_s}


def main(argv: list[str]) -> int:
    if len(argv) != 1:
        print(__doc__, file=sys.stderr)
        return 2
    seconds = slow_tests(Path(argv[0]))
    rows = sorted(seconds.items(), key=lambda kv: (-kv[1], kv[0]))
    OUT.write_text(HEADER + "".join(f"{s:.0f}\t{k}\n" for k, s in rows))
    print(f"{OUT}: {len(rows)} tests of {MIN_S:.0f} s or more, {sum(seconds.values()):.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
