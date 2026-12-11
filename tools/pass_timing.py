"""Time of the consolidation passes while a fixture map is replayed (the service holds its lock for a pass).

    python tools/pass_timing.py [MAP]      # default: the largest, map-20261210-001119
"""
from __future__ import annotations

import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robo.labeller import fixture, merge  # noqa: E402


class Timed(fixture.ReplayStore):
    passes: list[dict]

    def consolidate(self, *a, **k):
        r = super().consolidate(*a, **k)
        if not hasattr(self, "passes"):
            self.passes = []
        self.passes.append(dict(self.last_pass, tracks=len(self.tracks)))
        return r


def main(argv: list[str]) -> int:
    name = argv[0] if argv else "map-20261210-001119"
    fm = fixture.load(name)
    st = fixture.replay(fm, rule="calibrated", store_cls=Timed)
    ps = st.passes
    ms = [p["ms"] for p in ps]
    print(f"{name}: {len(fm.kfs)} keyframes, {len(ps)} passes, {len(st.tracks)} objects at the end")
    print(f"  per pass (ms): median {statistics.median(ms):.0f}  mean {statistics.mean(ms):.0f}  max {max(ms):.0f}  total {sum(ms) / 1000:.1f} s")
    print(f"  candidates (pairs within {merge.MAX_SEPARATION_M} m, compatible names) per pass: max {max(p['candidates'] for p in ps)}; "
          f"newly scored per pass: max {max(p['scored'] for p in ps)} (budget {merge.CONSOLIDATE_NEW_PAIRS}); deferred max {max(p['deferred'] for p in ps)}")
    worst = max(ps, key=lambda p: p["ms"])
    print(f"  slowest pass: {worst}")
    # a pass over a store whose verdicts are all known (nothing changed): the cost of the check alone
    st.consolidate()
    print(f"  a pass with nothing changed: {st.last_pass['ms']} ms ({st.last_pass['candidates']} candidates, {st.last_pass['scored']} scored)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
