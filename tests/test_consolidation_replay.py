"""The hand-checked pairs (tests/data/consolidation/, robo/labeller/fixture.py) replayed through the legacy and the
calibrated consolidation rule: the numbers of 2026-12-11 are a floor (docs/2026-12-11-object-consolidation.md). A change
that merges more different things, or fewer of the same thing, or leaves more objects, fails here; a better scorer
lowers these numbers and the floor is moved down with it, in the same commit."""
import pytest

from robo.labeller import fixture, merge, pairscore

# map -> (missed same-thing pairs, merged different-thing pairs, objects published) of the calibrated rule at MERGE_P
CALIBRATED = {
    "map-20261209-204438": (7, 0, 73),
    "map-20261209-233059": (5, 0, 90),
    "map-20261210-001119": (8, 1, 81),
    "map-20261211-163337": (15, 1, 99),
}
# and of the rule before 2026-12-11 (what the replay's 'before' column is)
LEGACY = {
    "map-20261209-204438": (10, 0, 86),
    "map-20261209-233059": (9, 0, 94),
    "map-20261210-001119": (14, 0, 105),
    "map-20261211-163337": (17, 0, 109),
}


# Loading a map decodes its crops, and a replay runs every keyframe through the rule: seconds of CPU each, and
# beside other gates the most expensive tests of the suite. Each is done once for a worker (a replay does not
# change its map: the sightings are copied), and the tests of a map share one worker (xdist_group), so that
# once is once for the run (robo-control#155).
_LOADED: dict[str, fixture.FixtureMap] = {}
_SUMMARIES: dict[tuple[str, str], dict] = {}


def loaded(name: str) -> fixture.FixtureMap:
    if name not in _LOADED:
        _LOADED[name] = fixture.load(name)
    return _LOADED[name]


def summary(fm: fixture.FixtureMap, rule: str) -> dict:
    """The summary of the map replayed through `rule` (a copy: a test may not change the others' numbers)."""
    key = (fm.name, rule)
    if key not in _SUMMARIES:
        _SUMMARIES[key] = fixture.summarise(fm, fixture.replay(fm, rule=rule))
    return dict(_SUMMARIES[key])


def test_the_fixture_is_whole():
    ms = [loaded(n) for n in fixture.names()]
    assert [m.name for m in ms] == sorted(CALIBRATED)
    assert sum(1 for m in ms for p in m.pairs if p.verdict == "S") == 57
    assert sum(1 for m in ms for p in m.pairs if p.verdict == "D") == 83
    assert any(p.verdict == "U" for m in ms for p in m.pairs)
    assert [m.name for m in ms if m.held_out] == [fixture.HELD_OUT]
    for m in ms:
        for p in m.pairs:
            assert p.crop_a and p.crop_b and p.keyframe_a and p.keyframe_b, p.key


@pytest.fixture(scope="module", params=[pytest.param(n, marks=pytest.mark.xdist_group(f"consolidation-{n}"))
                                        for n in sorted(CALIBRATED)])
def fm(request):
    return loaded(request.param)


def test_calibrated_rule_is_not_worse_than_the_floor(fm):
    s = summary(fm, "calibrated")
    missed, false, objects = CALIBRATED[fm.name]
    assert s["false_merges"] <= false, s
    assert s["missed"] <= missed, s
    assert s["objects"] <= objects, s


def test_the_legacy_rule_is_the_baseline(fm):
    s = summary(fm, "legacy")
    missed, false, objects = LEGACY[fm.name]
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
