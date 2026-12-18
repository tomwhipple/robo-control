"""Which published objects the map draws in full and which as a faint mark (robo-control#99, docs/2026-12-18-object-marks.md):
what each candidate rule leaves on the four hand-checked maps.

    python tools/object_marks.py                       # every candidate rule over the four maps, and the chosen one per map
    python tools/object_marks.py --well-keyframes 6    # with another idea of "well observed"

Each map of tests/data/consolidation is replayed through the labeller's store as the service runs it (no model is asked, no
picture is shown) and each rule is asked of every object the store publishes. The columns:

  firm         the objects drawn in full (the others are faint)
  well         of the hand-checked things (purity.things: sides an S pair joins are one thing) that were well observed, those
               with a sighting in a firm object. Well observed: its hand-checked sightings come from at least --well-keyframes
               keyframes, two of them taken at least --well-apart metres from each other
  all          the same over every hand-checked thing
  each shown   firm objects holding a well observed thing's sightings, per such thing (1.0: each is shown once)

The hand checks say which real things a rule loses. They do not say which objects are nothing real, so no column counts those.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robo.labeller import fixture, merge, purity  # noqa: E402


def established(keyframes: int):
    """Track.established with this many keyframes asked of everything but clutter, which needs 3 at least."""
    def rule(t: merge.Track) -> bool:
        return (len(t.kfs) >= (max(keyframes, 3) if t.clutter else keyframes) and t.raw_confidence >= merge.ESTABLISHED_MIN_CONF
                and (not t.use_stations or len(t.stations) >= merge.ESTABLISH_STATIONS))
    return rule


CHOSEN = "the labeller's (Track.established)"
RULES = {
    "every published object": lambda t: True,
    **{f"{n}+ keyframes": (lambda t, n=n: len(t.kfs) >= n) for n in (2, 3, 4, 6)},
    "triangulated": lambda t: t.triangulated,
    **{f"established at {n} keyframes": established(n) for n in (2, 3, 4, 5, 6)},
    "established at 2, or triangulated": lambda t: established(2)(t) or t.triangulated,
    "established at 3, or triangulated": lambda t: established(3)(t) or t.triangulated,
    "established at 2, and triangulated": lambda t: established(2)(t) and t.triangulated,
    CHOSEN: lambda t: t.established,
}


def measure(name: str, well_keyframes: int, well_apart: float) -> dict[str, list[int]]:
    """rule -> [firm objects, well observed things kept, of, things kept, of, firm objects holding a well observed thing]"""
    fm = fixture.load(name)
    st = fixture.replay(fm, rule="calibrated")
    published = [st.tracks[o.id] for o in st.snapshot()]
    things, well = purity.well_observed(fm, well_keyframes, well_apart)
    out = {}
    for rule, is_firm in RULES.items():
        firm = [t for t in published if is_firm(t)]
        holding = [sum(1 for o in firm if refs & o.refs) for refs in well]
        out[rule] = [len(firm), sum(1 for n in holding if n), len(well),
                     sum(1 for refs in things if any(refs & o.refs for o in firm)), len(things), sum(holding)]
    return out


def row(name: str, v: list[int]) -> str:
    firm, well, n_well, kept, n, objects = v
    return f"| {name} | {firm} | {well} of {n_well} | {kept} of {n} | {objects / max(well, 1):.2f} |"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("--well-keyframes", type=int, default=4)
    ap.add_argument("--well-apart", type=float, default=0.5, metavar="M")
    ap.add_argument("--jobs", type=int, default=4, help="maps replayed at the same time")
    a = ap.parse_args()
    names = fixture.names()
    with concurrent.futures.ProcessPoolExecutor(a.jobs) as ex:
        got = list(ex.map(measure, names, [a.well_keyframes] * len(names), [a.well_apart] * len(names)))
    head = "| firm | well | all | each shown |\n|---|---|---|---|---|"
    print(f"well observed: {a.well_keyframes}+ keyframes, {a.well_apart} m apart\n\n| rule, four maps together {head}")
    for rule in RULES:
        print(row(rule, [sum(v) for v in zip(*(g[rule] for g in got))]))
    for rule in ("every published object", "established at 2 keyframes", "established at 3 keyframes"):
        print(f"\n| {rule}, per map {head}")
        for name, g in zip(names, got):
            print(row(name + (" (held out)" if name == fixture.HELD_OUT else ""), g[rule]))


if __name__ == "__main__":
    main()
