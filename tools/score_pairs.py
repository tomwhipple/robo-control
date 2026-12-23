"""Score a pair scorer on the hand-checked pairs of tests/data/consolidation/ (docs/2026-12-11-object-consolidation.md).

    python tools/score_pairs.py                                  # the registered scorers, one table
    python tools/score_pairs.py --scorer inliers                 # one scorer alone and added to the calibrator
    python tools/score_pairs.py --module mypkg.embed --scorer dino_cosine
    python tools/score_pairs.py --pair-scores table.npz          # a score computed beforehand (fixture.PairTable)
    python tools/score_pairs.py --pair-scores table.npz --alone  # that score in place of the calibrator

A new scorer is a module that calls `pairscore.add_scorer(NAME, fn)` when imported (`fn(PairEvidence) -> float | None`;
`e.a.views` / `e.b.views` are the two objects' crops, appearance.View.crop_jpeg is a JPEG); `--module` imports it.
For the scorer named, the table shows: its AUC (same vs different pairs, over the pairs it has a value for), its
missed / false counts at `--scorer-threshold` alone (a value at or above the threshold means "same"; `--lower-is-same`
flips it). Then the calibrator, fitted leave-one-map-out (fitted on the other maps' pairs, replayed on this one), with
and without that scorer: the replay's missed / false merges per map at `--threshold` (the calibrated probability),
and the object count. The held-out map (map-20261211-163337) is reported apart from the three the rule was tuned on.

Each replay also reports the objects' purity and completeness (robo/labeller/purity.py), per map and pooled. `--fit tuned`
fits on the three tuned maps for every map, as the shipped weights are, instead of leaving one map out: the held-out map
is in no fit either way it is read, but the tuned maps are then judged on their own pairs. `--alone` merges a candidate
pair when the scorer's value reaches `--scorer-threshold`; without one, the lowest value that calls at most `--false-rate` of the
fitted maps' different pairs the same. The value enters the calibrator standardised over the tuned maps' pairs when it comes
from `--pair-scores`.

Unsure pairs (verdict U) are not scored; the replay reports how many of them the rule merged.
"""
from __future__ import annotations

import argparse
import dataclasses
import importlib
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robo.labeller import fixture, merge, pairscore, purity  # noqa: E402


def auc(pos: list[float], neg: list[float]) -> float:
    if not pos or not neg:
        return float("nan")
    n = sum(1.0 if a > b else 0.5 if a == b else 0.0 for a in pos for b in neg)
    return n / (len(pos) * len(neg))


def collect(fms) -> list[dict]:
    """One row per hand-checked S/D pair: its scores, from the objects the legacy replay made of its two sides."""
    rows = []
    for fm in fms:
        st = fixture.replay(fm, rule="legacy")
        for p, e in fixture.legacy_evidence(fm, st):
            if e is None or p.verdict not in "SD":
                continue
            rows.append(dict(map=fm.name, pair=p, scores=pairscore.scores(e), same=int(p.verdict == "S")))
    return rows


def fitted(rows: list[dict], skip: tuple[str, ...], l2: float) -> pairscore.Calibrator:
    def strip(sc):
        return {k: (None if k in skip else v) for k, v in sc.items()}
    w = pairscore.fit([strip(r["scores"]) for r in rows], [r["same"] for r in rows], l2=l2)
    return pairscore.Calibrator(w)


def fit_rows(rows: list[dict], fm, fit: str) -> list[dict]:
    """The rows a map's rule is fitted on: the other maps' ("loo"), or those of the tuned maps ("tuned")."""
    return [r for r in rows if (r["map"] != fixture.HELD_OUT if fit == "tuned" else r["map"] != fm.name)]


def summed(fm, st) -> dict:
    return dict(fixture.summarise(fm, st), measure=purity.measure(purity.things(fm.pairs), purity.owner_of(st)))


def replay_with(fms, rows, skip: tuple[str, ...], thr: float, l2: float, fit: str = "loo") -> list[dict]:
    out = []
    for fm in fms:
        cal = fitted(fit_rows(rows, fm, fit), skip, l2)
        orig = pairscore.scores
        pairscore.scores = lambda e, skip_=skip: orig(e, skip_)
        try:
            st = fixture.replay(fm, rule="calibrated", calibrator=cal, merge_p=thr)
        finally:
            pairscore.scores = orig
        out.append(summed(fm, st))
    return out


class Alone:
    """One scorer in the calibrator's place: its value is the "probability", compared with a threshold on its own scale.
    A pair it has no value for is not merged."""

    def __init__(self, name: str, lower_is_same: bool = False) -> None:
        self.name, self.sign = name, -1.0 if lower_is_same else 1.0

    def probability(self, sc: dict[str, float | None]) -> float:
        v = sc.get(self.name)
        return -math.inf if v is None else self.sign * v


def threshold_for(rows: list[dict], alone: Alone, false_rate: float) -> float:
    """The lowest value (on `alone`'s scale) seen in the rows that calls at most `false_rate` of the different pairs same."""
    vals = [(alone.probability(r["scores"]), r["same"]) for r in rows]
    different = [v for v, same in vals if not same]
    ok = [t for t, _ in vals if t > -math.inf and sum(v >= t for v in different) <= false_rate * len(different)]
    return min(ok, default=math.inf)


def replay_alone(fms, rows, alone: Alone, thr: float | None, false_rate: float, fit: str = "loo") -> list[dict]:
    """The replay with `alone` deciding; `thr` None: each map's threshold from the rows its rule is fitted on."""
    out = []
    for fm in fms:
        t = thr if thr is not None else threshold_for(fit_rows(rows, fm, fit), alone, false_rate)
        st = fixture.replay(fm, rule="calibrated", calibrator=alone, merge_p=t)
        out.append(dict(summed(fm, st), threshold=t * alone.sign))
    return out


def pooled(ms: list[purity.Measure]) -> purity.Measure:
    """The maps' measures as one: the counts added."""
    return purity.Measure(**{f.name: sum((getattr(m, f.name) for m in ms), [] if f.name == "impure_ids" else 0)
                             for f in dataclasses.fields(purity.Measure)})


def quality(part: list[dict]) -> str:
    m = pooled([s["measure"] for s in part])
    return f"purity {m.purity:.3f}  completeness {m.completeness:.3f}  impure {m.impure}"


def show(title: str, summaries: list[dict]) -> None:
    print(f"\n{title}")
    for held in (False, True):
        part = [s for s, fm in zip(summaries, FMS) if fm.held_out == held]
        if not part:
            continue
        print("  " + ("held-out" if held else "tuned on"))
        for s in part:
            print(f"    {s['map']}: missed {s['missed']}/{s['same']}  false {s['false_merges']}/{s['different']}  "
                  f"unsure merged {s['unsure_merged']}/{s['unsure']}  objects {s['objects']}  {quality([s])}"
                  + (f"  threshold {s['threshold']:.3f}" if "threshold" in s else ""))
        ms, ss = sum(s["missed"] for s in part), sum(s["same"] for s in part)
        fs, ds = sum(s["false_merges"] for s in part), sum(s["different"] for s in part)
        print(f"    total: missed {ms}/{ss} ({ms / max(1, ss):.0%})  false {fs}/{ds} ({fs / max(1, ds):.0%})  {quality(part)}")
    print(f"  all maps: objects {sum(s['objects'] for s in summaries)}  {quality(summaries)}")


def main(argv: list[str] | None = None) -> int:
    global FMS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scorer", help="a registered scorer's name (default: list all)")
    ap.add_argument("--module", action="append", default=[], help="import this module first (it registers scorers)")
    ap.add_argument("--threshold", type=float, default=merge.MERGE_P, help="calibrated probability that merges (%(default)s)")
    ap.add_argument("--scorer-threshold", type=float, default=None, help="the scorer alone: value at or above = same")
    ap.add_argument("--lower-is-same", action="store_true")
    ap.add_argument("--l2", type=float, default=1.0, help="ridge penalty of the calibrator fit")
    ap.add_argument("--pair-scores", metavar="NPZ", help="register this table (fixture.PairTable) as the scorer (default name: pair_table)")
    ap.add_argument("--alone", action="store_true", help="replay the scorer in the calibrator's place")
    ap.add_argument("--false-rate", type=float, default=0.05, help="--alone without --scorer-threshold: see above (%(default)s)")
    ap.add_argument("--fit", choices=("loo", "tuned"), default="loo", help="fit on the other maps, or on the tuned maps (%(default)s)")
    ap.add_argument("--no-replay", action="store_true", help="only the scorer's own AUC")
    args = ap.parse_args(argv)
    for m in args.module:
        importlib.import_module(m)
    table = None
    if args.pair_scores:
        args.scorer = args.scorer or "pair_table"
        table = fixture.PairTable(args.pair_scores)
        pairscore.add_scorer(args.scorer, table)
    if args.alone and not args.scorer:
        ap.error("--alone needs --scorer or --pair-scores")
    FMS = fixture.maps()
    rows = collect(FMS)
    if table is not None:
        print(f"{args.pair_scores}: {table.unknown} of the objects' crops are not in it")
        seen = [r["scores"][args.scorer] for r in rows if r["map"] != fixture.HELD_OUT and r["scores"][args.scorer] is not None]
        mean, sd = statistics.fmean(seen), statistics.pstdev(seen) or 1.0
        pairscore.FEATURES[args.scorer] = (args.scorer, lambda v: (v - mean) / sd)
    names = [args.scorer] if args.scorer else sorted(pairscore.SCORERS)
    if args.scorer and args.scorer not in pairscore.SCORERS:
        print(f"unknown scorer {args.scorer!r}; registered: {', '.join(sorted(pairscore.SCORERS))}", file=sys.stderr)
        return 2
    n_s = sum(r["same"] for r in rows)
    print(f"{len(rows)} hand-checked pairs scored ({n_s} same, {len(rows) - n_s} different) on {len(FMS)} maps")
    print(f"{'scorer':24s} {'n':>4s} {'AUC':>6s}" + ("   alone at threshold: missed  false" if args.scorer_threshold is not None else ""))
    for name in names:
        have = [r for r in rows if r["scores"].get(name) is not None]
        pos = [r["scores"][name] for r in have if r["same"]]
        neg = [r["scores"][name] for r in have if not r["same"]]
        a = auc(pos, neg)
        if args.lower_is_same:
            a = 1.0 - a
        line = f"{name:24s} {len(have):4d} {a:6.2f}"
        if args.scorer_threshold is not None:
            def same(v):
                return v <= args.scorer_threshold if args.lower_is_same else v >= args.scorer_threshold
            ms = sum(1 for r in have if r["same"] and not same(r["scores"][name]))
            fs = sum(1 for r in have if not r["same"] and same(r["scores"][name]))
            line += f"   {ms}/{len(pos)}  {fs}/{len(neg)}"
        print(line)
    if args.no_replay:
        return 0
    how = "leave-one-map-out" if args.fit == "loo" else "fitted on the tuned maps"
    if args.alone:
        alone = Alone(args.scorer, args.lower_is_same)
        thr = None if args.scorer_threshold is None else alone.sign * args.scorer_threshold
        show(f"replay, scorer {args.scorer} alone ({how if thr is None else 'threshold given'})",
             replay_alone(FMS, rows, alone, thr, args.false_rate, args.fit))
    elif args.scorer:
        show(f"replay, calibrated rule at {args.threshold}, scorer {args.scorer} left out ({how})",
             replay_with(FMS, rows, (args.scorer,), args.threshold, args.l2, args.fit))
        show(f"replay, calibrated rule at {args.threshold}, scorer {args.scorer} added ({how})",
             replay_with(FMS, rows, (), args.threshold, args.l2, args.fit))
    else:
        show(f"replay, calibrated rule at {args.threshold} ({how})",
             replay_with(FMS, rows, (), args.threshold, args.l2, args.fit))
    show("replay, the shipped weights (pair_weights.json)", [summed(fm, fixture.replay(fm, rule="calibrated", merge_p=args.threshold)) for fm in FMS])
    show("replay, the legacy rule (before 2026-12-11)", [summed(fm, fixture.replay(fm, rule="legacy")) for fm in FMS])
    return 0


FMS: list = []

if __name__ == "__main__":
    sys.exit(main())
