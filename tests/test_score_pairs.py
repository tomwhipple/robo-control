"""tools/score_pairs.py and fixture.PairTable: a pair score computed beforehand, replayed in the calibrator's place, on made-up
crops (no picture, no model): robo-control#99, docs/2026-12-23-embedding-score.md."""
import hashlib
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from robo.labeller import appearance, fixture, merge, purity

spec = importlib.util.spec_from_file_location("score_pairs", Path(__file__).resolve().parents[1] / "tools" / "score_pairs.py")
sp = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sp)

CROPS = [b"crop 0", b"crop 1", b"crop 2"]


def view(n: int, kf: int = 1) -> appearance.View:
    """A view of nothing: no features, and a colour no other crop has, so the present cues keep the objects apart."""
    return appearance.View(kf, 0.0, 0.0, 0.0, CROPS[n] if n < len(CROPS) else b"unknown", 50, 50, np.zeros((0, 2), np.float32),
                           np.zeros((0, 128), np.uint8), (50, 50), np.eye(16, dtype=np.float32)[n])


def table(tmp_path, score, crops=CROPS, name="m") -> Path:
    f = tmp_path / "scores.npz"
    np.savez(f, **{name + "/sha1": np.array([hashlib.sha1(c).hexdigest() for c in crops]), name + "/score": np.array(score, np.float32)})
    return f


def evidence(a, b):
    return SimpleNamespace(a=SimpleNamespace(views=a), b=SimpleNamespace(views=b))


NAN = float("nan")
SCORE = [[1.0, 0.9, 0.2], [0.9, 1.0, NAN], [0.2, NAN, 1.0]]


def test_a_table_scores_two_objects_by_their_best_pair_of_views(tmp_path):
    t = fixture.PairTable(table(tmp_path, SCORE))
    assert t(evidence([view(0), view(2)], [view(1)])) == pytest.approx(0.9)
    assert t(evidence([view(0)], [view(2)])) == pytest.approx(0.2)
    assert t.unknown == 0


def test_a_table_has_no_answer_for_a_crop_it_does_not_hold(tmp_path):
    t = fixture.PairTable(table(tmp_path, SCORE))
    assert t(evidence([view(1)], [view(2)])) is None              # NaN
    assert t(evidence([view(0)], [])) is None
    unknown = view(3)
    assert t(evidence([view(0)], [unknown])) is None and t.unknown == 1
    t(evidence([view(0)], [unknown]))
    assert t.unknown == 1                                         # one crop, counted once
    with pytest.raises(ValueError):
        fixture.PairTable(table(tmp_path, [[1.0, 0.0]]))


def test_the_threshold_is_the_lowest_within_the_false_rate():
    rows = [dict(scores={"s": v}, same=s) for v, s in
            [(0.9, 1), (0.8, 0), (0.7, 1), (0.6, 0), (0.5, 1), (0.4, 0), (0.3, 0), (None, 0), (None, 1)]]
    a = sp.Alone("s")
    assert sp.threshold_for(rows, a, 0.0) == 0.9
    assert sp.threshold_for(rows, a, 0.2) == 0.7                  # one of the five different pairs, the 0.8
    assert sp.threshold_for(rows, a, 0.4) == 0.5
    low = [dict(scores={"s": None if r["scores"]["s"] is None else -r["scores"]["s"]}, same=r["same"]) for r in rows]
    assert sp.threshold_for(low, sp.Alone("s", lower_is_same=True), 0.2) == 0.7
    assert sp.threshold_for([dict(scores={"s": 0.5}, same=0)], a, 0.05) == math.inf     # nothing may merge


def test_the_held_out_map_is_in_no_fit_on_the_tuned_maps():
    rows = [dict(map=m) for m in ("a", "b", fixture.HELD_OUT)]
    for m in ("a", "b", fixture.HELD_OUT):
        assert sp.fit_rows(rows, SimpleNamespace(name=m), "tuned") == rows[:2]
    assert sp.fit_rows(rows, SimpleNamespace(name="a"), "loo") == rows[1:]
    assert sp.fit_rows(rows, SimpleNamespace(name=fixture.HELD_OUT), "loo") == rows[:2]


def boxes() -> fixture.FixtureMap:
    """Three boxes named once each, 0.9 m apart in a row; the first two are one thing by hand, the third another."""
    ss = {n + 1: [merge.Sighting("box", 2.0 + 0.9 * n, 0.0, 0.1, 0.3, 0.3, 0.3, 0.0, n + 1, n + 1, cam_x=0.0, cam_y=0.0,
                                 sigma_range_m=0.1, view=view(n, n + 1))] for n in range(3)}
    hand = [SimpleNamespace(refs_a=[(1, 0)], refs_b=[(n, 0)], verdict=v) for n, v in ((2, "S"), (3, "D"))]
    return fixture.FixtureMap("boxes", False, None, [dict(id=n, x=0.0, y=0.0, t_ns=n) for n in ss], ss, hand)


WRONG = [[1.0, 0.0, 0.9], [0.0, 1.0, 0.0], [0.9, 0.0, 1.0]]      # says the first and the third are one thing


@pytest.mark.parametrize("score, thr, objects, pure, complete", [
    (SCORE, 0.5, 2, 1.0, 1.0), (SCORE, 0.95, 3, 1.0, 0.0), (WRONG, 0.5, 2, 0.0, 0.0)])
def test_the_score_alone_decides_what_the_replay_merges(tmp_path, monkeypatch, score, thr, objects, pure, complete):
    monkeypatch.setitem(sp.pairscore.SCORERS, "table", (fixture.PairTable(table(tmp_path, score)), sp.pairscore.CACHED))
    out, = sp.replay_alone([boxes()], [], sp.Alone("table"), thr, 0.05)
    assert out["tracks"] == objects
    assert (out["measure"].purity, out["measure"].completeness) == (pure, complete)


def test_the_pooled_measure_adds_the_counts():
    a, b = purity.Measure(same=9, different=1, same_total=20, impure=1, impure_ids=[4]), purity.Measure(same=1, different=9, same_total=20)
    m = sp.pooled([a, b])
    assert (m.purity, m.completeness, m.impure, m.impure_ids) == (0.5, 0.25, 1, [4])
