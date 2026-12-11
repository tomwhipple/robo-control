"""Score a pair scorer on the hand-checked pairs of tests/data/consolidation/ (docs/2026-12-11-object-consolidation.md).

    python tools/score_pairs.py                                  # the registered scorers, one table
    python tools/score_pairs.py --scorer inliers                 # one scorer alone and added to the calibrator
    python tools/score_pairs.py --module mypkg.embed --scorer dino_cosine

A new scorer is a module that calls `pairscore.add_scorer(NAME, fn)` when imported (`fn(PairEvidence) -> float | None`;
`e.a.views` / `e.b.views` are the two objects' crops, appearance.View.crop_jpeg is a JPEG); `--module` imports it.
For the scorer named, the table shows: its AUC (same vs different pairs, over the pairs it has a value for), its
missed / false counts at `--scorer-threshold` alone (a value at or above the threshold means "same"; `--lower-is-same`
flips it). Then the calibrator, fitted leave-one-map-out (fitted on the other maps' pairs, replayed on this one), with
and without that scorer: the replay's missed / false merges per map at `--threshold` (the calibrated probability),
and the object count. The held-out map (map-20261211-163337) is reported apart from the three the rule was tuned on.

Unsure pairs (verdict U) are not scored; the replay reports how many of them the rule merged.
"""
from __future__ import annotations

import argparse
import importlib
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robo.labeller import fixture, merge, pairscore  # noqa: E402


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


def replay_with(fms, rows, skip: tuple[str, ...], thr: float, l2: float) -> list[dict]:
    out = []
    for fm in fms:
        cal = fitted([r for r in rows if r["map"] != fm.name], skip, l2)
        orig = pairscore.scores
        pairscore.scores = lambda e, skip_=skip: orig(e, skip_)
        try:
            st = fixture.replay(fm, rule="calibrated", calibrator=cal, merge_p=thr)
        finally:
            pairscore.scores = orig
        out.append(fixture.summarise(fm, st))
    return out


def show(title: str, summaries: list[dict]) -> None:
    print(f"\n{title}")
    for held in (False, True):
        part = [s for s, fm in zip(summaries, FMS) if fm.held_out == held]
        if not part:
            continue
        print("  " + ("held-out" if held else "tuned on"))
        for s in part:
            print(f"    {s['map']}: missed {s['missed']}/{s['same']}  false {s['false_merges']}/{s['different']}  "
                  f"unsure merged {s['unsure_merged']}/{s['unsure']}  objects {s['objects']}")
        ms, ss = sum(s["missed"] for s in part), sum(s["same"] for s in part)
        fs, ds = sum(s["false_merges"] for s in part), sum(s["different"] for s in part)
        print(f"    total: missed {ms}/{ss} ({ms / max(1, ss):.0%})  false {fs}/{ds} ({fs / max(1, ds):.0%})")


def main(argv: list[str] | None = None) -> int:
    global FMS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scorer", help="a registered scorer's name (default: list all)")
    ap.add_argument("--module", action="append", default=[], help="import this module first (it registers scorers)")
    ap.add_argument("--threshold", type=float, default=merge.MERGE_P, help="calibrated probability that merges (%(default)s)")
    ap.add_argument("--scorer-threshold", type=float, default=None, help="the scorer alone: value at or above = same")
    ap.add_argument("--lower-is-same", action="store_true")
    ap.add_argument("--l2", type=float, default=1.0, help="ridge penalty of the calibrator fit")
    ap.add_argument("--no-replay", action="store_true", help="only the scorer's own AUC")
    args = ap.parse_args(argv)
    for m in args.module:
        importlib.import_module(m)
    FMS = fixture.maps()
    rows = collect(FMS)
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
    if args.scorer:
        show(f"replay, calibrated rule at {args.threshold}, scorer {args.scorer} left out (leave-one-map-out)",
             replay_with(FMS, rows, (args.scorer,), args.threshold, args.l2))
        show(f"replay, calibrated rule at {args.threshold}, scorer {args.scorer} added (leave-one-map-out)",
             replay_with(FMS, rows, (), args.threshold, args.l2))
    else:
        show(f"replay, calibrated rule at {args.threshold} (leave-one-map-out)",
             replay_with(FMS, rows, (), args.threshold, args.l2))
        show("replay, the shipped weights (pair_weights.json)", [fixture.summarise(fm, fixture.replay(fm, rule="calibrated", merge_p=args.threshold)) for fm in FMS])
    show("replay, the legacy rule (before 2026-12-11)", [fixture.summarise(fm, fixture.replay(fm, rule="legacy")) for fm in FMS])
    return 0


FMS: list = []

if __name__ == "__main__":
    sys.exit(main())
