"""The hand-checked pairs (tests/data/consolidation/, robo/labeller/fixture.py) replayed through the legacy and the
calibrated consolidation rule: the numbers of 2026-12-11 are a floor (docs/2026-12-11-object-consolidation.md). A change
that merges more different things, or fewer of the same thing, or leaves more objects, fails here; a better scorer
lowers these numbers and the floor is moved down with it, in the same commit."""
import platform

import pytest

from robo import slam
from robo.labeller import fixture, merge, pairscore, purity

MAPS = ["map-20261209-204438", "map-20261209-233059", "map-20261210-001119", "map-20261211-163337"]

# The floors are stated per CPU architecture (robo-control#191). The replay is deterministic on one machine, but its
# numbers are not the same on every machine: OpenCV's SIFT and its BGR-to-HSV conversion are floating-point code built
# with other vector instructions on x86-64 (SSE/AVX, IPP) than on arm64 (NEON, KleidiCV), and they return other
# keypoints, descriptors and colours for the same decoded pixels (same opencv-python-headless 5.1.0.95, same numpy, same
# crops: of the fixture's 5125 crops every one decodes and turns grey to the same bytes on both, 5097 get other
# keypoints, 3594 other descriptors, 4362 another HSV picture; turning OpenCV's optimised paths off does not make them
# agree). A pair whose inlier count or colour distance lies at a threshold then falls on the other side, and a map's
# counts move by one. Each table below is what the replay of 72b8265 measures on that architecture: "x86_64" on the lab
# server (Linux), "arm64" on the Mac (macOS, measured twice). On an architecture nobody has measured the floor tests
# skip and say so.
MACHINE = platform.machine()

# map -> (missed same-thing pairs, merged different-thing pairs, objects published) of the calibrated rule at MERGE_P
# (with the same-keyframe veto of 2026-12-11, robo-control#99: it merges fewer things that are two: the objects are a few
# more than before, and one more of the hand-checked pairs is missed on the held-out map)
CALIBRATED = {
    "x86_64": {
        "map-20261209-204438": (7, 0, 79),
        "map-20261209-233059": (5, 0, 89),
        "map-20261210-001119": (8, 1, 84),
        "map-20261211-163337": (16, 0, 105),
    },
    "arm64": {
        "map-20261209-204438": (7, 0, 79),
        "map-20261209-233059": (6, 0, 89),
        "map-20261210-001119": (8, 0, 85),
        "map-20261211-163337": (16, 0, 105),
    },
}
# map -> (purity, completeness of the objects, objects that hold two things a hand check separates), measured by
# purity.measure on the same replay (docs/labeller.md, "Object purity"). The replay is deterministic on one machine
# (repeated runs give identical numbers), so the margin is not for noise but for a library that orders a tie differently
# or a scorer that is later improved; it is MARGIN below the measured values, chosen as about the weight of two sightings
# moving between objects on the smallest map (map-20261211-163337: 148 pairs of sightings checked as same or different:
# 2 / 148 = 0.014, doubled and rounded up): not tuned to pass.
MARGIN = 0.03
PURITY = {
    "x86_64": {
        "map-20261209-204438": (0.844, 0.338, 1),
        "map-20261209-233059": (0.788, 0.231, 3),
        "map-20261210-001119": (0.920, 0.496, 3),
        "map-20261211-163337": (0.920, 0.116, 2),
    },
    "arm64": {
        "map-20261209-204438": (0.837, 0.338, 1),
        "map-20261209-233059": (0.864, 0.204, 3),
        "map-20261210-001119": (0.922, 0.496, 2),
        "map-20261211-163337": (0.920, 0.116, 2),
    },
}
# and of the rule before 2026-12-11 (what the replay's 'before' column is)
LEGACY = {
    "x86_64": {
        "map-20261209-204438": (10, 0, 86),
        "map-20261209-233059": (9, 0, 94),
        "map-20261210-001119": (14, 0, 105),
        "map-20261211-163337": (17, 0, 109),
    },
    "arm64": {
        "map-20261209-204438": (9, 0, 85),
        "map-20261209-233059": (9, 0, 94),
        "map-20261210-001119": (14, 0, 104),
        "map-20261211-163337": (17, 0, 109),
    },
}


def floor(table: dict, name: str) -> tuple:
    """The map's measured numbers on this machine's architecture."""
    if MACHINE not in table:
        pytest.skip(f"no consolidation floors measured on {MACHINE} (measured: {', '.join(sorted(table))}); "
                    "OpenCV's features differ by architecture (robo-control#191)")
    return table[MACHINE][name]


# Loading a map decodes its crops, and a replay runs every keyframe through the rule: seconds of CPU each, and
# beside other gates the most expensive tests of the suite. Each is done once for a worker (a replay does not
# change its map: the sightings are copied), and the tests of a map share one worker (xdist_group), so that
# once is once for the run (robo-control#155).
_LOADED: dict[str, fixture.FixtureMap] = {}
_SUMMARIES: dict[tuple[str, str], dict] = {}
_STORES: dict[tuple[str, str], object] = {}


def loaded(name: str) -> fixture.FixtureMap:
    if name not in _LOADED:
        _LOADED[name] = fixture.load(name)
    return _LOADED[name]


def summary(fm: fixture.FixtureMap, rule: str) -> dict:
    """The summary of the map replayed through `rule` (a copy: a test may not change the others' numbers)."""
    key = (fm.name, rule)
    if key not in _SUMMARIES:
        _SUMMARIES[key] = fixture.summarise(fm, store(fm, rule))
    return dict(_SUMMARIES[key])


def store(fm: fixture.FixtureMap, rule: str):
    key = (fm.name, rule)
    if key not in _STORES:
        _STORES[key] = fixture.replay(fm, rule=rule)
    return _STORES[key]


def measure(fm: fixture.FixtureMap, st) -> purity.Measure:
    return purity.measure(purity.things(fm.pairs), purity.owner_of(st))


def test_the_fixture_is_whole():
    ms = [loaded(n) for n in fixture.names()]
    assert [m.name for m in ms] == MAPS
    assert sum(1 for m in ms for p in m.pairs if p.verdict == "S") == 57
    assert sum(1 for m in ms for p in m.pairs if p.verdict == "D") == 83
    assert any(p.verdict == "U" for m in ms for p in m.pairs)
    assert [m.name for m in ms if m.held_out] == [fixture.HELD_OUT]
    for m in ms:
        for p in m.pairs:
            assert p.crop_a and p.crop_b and p.keyframe_a and p.keyframe_b, p.key


@pytest.fixture(scope="module", params=[pytest.param(n, marks=pytest.mark.xdist_group(f"consolidation-{n}"))
                                        for n in MAPS])
def fm(request):
    return loaded(request.param)


def test_calibrated_rule_is_not_worse_than_the_floor(fm):
    missed, false, objects = floor(CALIBRATED, fm.name)
    s = summary(fm, "calibrated")
    assert s["false_merges"] <= false, s
    assert s["missed"] <= missed, s
    assert s["objects"] <= objects, s


def test_the_objects_are_as_pure_and_as_complete_as_measured(fm):
    pur, comp, impure = floor(PURITY, fm.name)
    m = measure(fm, store(fm, "calibrated"))
    assert m.purity >= pur - MARGIN, m.row()
    assert m.completeness >= comp - MARGIN, m.row()
    assert m.impure <= impure, m.row()
    assert m.dropped == 0 and m.things == len(set(purity.things(fm.pairs).thing_of_side.values())) and m.conflicts <= 1


# map -> (published objects that are established at most, well observed hand-checked things an established one holds at
# least, of how many): what the map draws in full (docs/2026-12-18-object-marks.md, tools/object_marks.py), on x86-64
ESTABLISHED = {
    "x86_64": {
        "map-20261209-204438": (61, 21, 21),
        "map-20261209-233059": (46, 12, 13),
        "map-20261210-001119": (53, 21, 21),
        "map-20261211-163337": (48, 20, 22),
    },
}


def test_the_established_objects_are_fewer_and_keep_the_well_observed_things(fm):
    most, least, of = floor(ESTABLISHED, fm.name)
    st = store(fm, "calibrated")
    firm = [st.tracks[o.id] for o in st.snapshot() if slam.established(o)]
    _, well = purity.well_observed(fm)
    kept = sum(1 for refs in well if any(refs & t.refs for t in firm))
    assert len(firm) <= most and kept >= least and len(well) == of, (len(firm), kept, len(well))


def test_the_veto_makes_the_objects_purer_than_without_it():
    """The veto and its measure: replayed without it, the held-out map's objects hold more different things (the split
    alone, which repairs after the fact, lies between: robo-control#99, docs/labeller.md)."""
    fm = loaded(fixture.HELD_OUT)
    off = purity.measure(purity.things(fm.pairs), purity.owner_of(fixture.replay(fm, rule="calibrated", coseen_veto=0, auto_split=False)))
    on = measure(fm, store(fm, "calibrated"))
    assert on.purity > off.purity and on.different < off.different


def test_the_split_alone_repairs_the_objects_the_veto_would_have_prevented():
    fm = loaded(fixture.HELD_OUT)
    st = fixture.replay(fm, rule="calibrated", coseen_veto=0, auto_split=True)
    off = purity.measure(purity.things(fm.pairs), purity.owner_of(fixture.replay(fm, rule="calibrated", coseen_veto=0, auto_split=False)))
    on = measure(fm, st)
    assert st.stats["tracks_split"] > 0 and st.auto_cannot, "the replay made splits and kept each as a constraint"
    assert on.purity > off.purity, (on.row(), off.row())
    assert not any(len({r[0] for r in t.refs}) < len(t.refs) for t in st.tracks.values()), "no object holds a keyframe twice"


def test_the_legacy_rule_is_the_baseline(fm):
    missed, false, objects = floor(LEGACY, fm.name)
    s = summary(fm, "legacy")
    assert (s["missed"], s["false_merges"]) == (missed, false), s
    assert abs(s["objects"] - objects) <= 2, s


def test_the_new_rule_beats_the_old_on_duplicates(fm):
    new = summary(fm, "calibrated")
    old = summary(fm, "legacy")
    assert new["missed"] < old["missed"]
    assert new["objects"] < old["objects"]


def test_the_registry_takes_a_new_scorer_in_one_call():
    try:
        pairscore.add_scorer("test_constant", lambda e: 1.0)
        fm = loaded(fixture.HELD_OUT)
        st = fixture.replay(fm, rule="legacy", consolidate=False)
        (p, e), = [(p, e) for p, e in fixture.legacy_evidence(fm, st) if e is not None][:1]
        sc = pairscore.scores(e)
        assert sc["test_constant"] == 1.0
        assert "test_constant_missing" in pairscore.vector(sc)
        assert 0.0 <= pairscore.Calibrator().probability(sc) <= 1.0
    finally:
        pairscore.SCORERS.pop("test_constant", None)
        pairscore.FEATURES.pop("test_constant", None)
        pairscore.OPTIONAL = tuple(n for n in pairscore.OPTIONAL if n != "test_constant")


def test_merge_p_default_is_the_conservative_end():
    assert merge.MERGE_P == 0.9
