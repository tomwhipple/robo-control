#!/usr/bin/env python3
"""Summarise the JSON of tools/director_stage_run.py as the tables of docs/director.md.

    python tools/director_stage_report.py RESULT.json [more.json ...]

Per file and mode (picture / text): how many requests, the latency distribution (as the caller waited, so including
building the brief and the picture), how many answers were valid JSON naming an offered candidate, tokens; then, per
scenario, what the model chose against the on-board nearest-by-way rule, over the repeats.
"""
from __future__ import annotations

import collections
import json
import statistics
import sys


def pct(xs: list[float], p: float) -> float:
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(p * (len(xs) - 1))))]


def main(argv: list[str]) -> int:
    for path in argv[1:]:
        data = json.load(open(path))
        rows = data["rows"]
        print(f"## {path}: {data['model']} @ {data['host']}, think {data['think']}, {len(rows)} requests ({data['date']})\n")
        srcs = collections.Counter(r.get("source", "pulled-map (before robo-control#137)") for r in rows)
        print("Maps read from: " + ", ".join(f"{k} ({v} requests)" for k, v in srcs.items()) + "\n")
        print("| mode | n | valid | min | median | p90 | max | mean out tokens | mean prompt tokens |")
        print("|---|---|---|---|---|---|---|---|---|")
        for mode in ("picture", "text"):
            rs = [r for r in rows if r["mode"] == mode]
            if not rs:
                continue
            w = [r["wall_s"] for r in rs]
            print(f"| {mode} | {len(rs)} | {sum(r['valid'] for r in rs)} | {min(w):.2f} | {statistics.median(w):.2f} | "
                  f"{pct(w, 0.9):.2f} | {max(w):.2f} | {statistics.mean(r['out_tokens'] or 0 for r in rs):.0f} | "
                  f"{statistics.mean(r['prompt_tokens'] or 0 for r in rs):.0f} |")
        print()
        by = collections.defaultdict(list)
        for r in rows:
            by[(r["scenario"], r["mode"])].append(r)
        print("| scenario | reachable | nearest | picture chose | text chose | reason (picture, first repeat) |")
        print("|---|---|---|---|---|---|")
        for name in dict.fromkeys(r["scenario"] for r in rows):
            def chose(mode: str) -> str:
                rs = by.get((name, mode), [])
                if not rs:
                    return "-"
                c = collections.Counter(r["candidate"] if r["valid"] else "invalid" for r in rs)
                return ", ".join(f"#{k}" + (f" x{v}" if v != len(rs) else "") if k != "invalid" else f"invalid x{v}"
                                 for k, v in c.most_common())
            first = (by.get((name, "picture")) or by.get((name, "text")))[0]
            print(f"| {name} | {first['reachable']} | #{first['nearest']} | {chose('picture')} | {chose('text')} | "
                  f"{(first['reason'] or first['why_invalid'] or first['error'])[:160]} |")
        allv = [r for r in rows if r["valid"]]
        same = sum(1 for r in allv if r["candidate"] == r["nearest"])
        multi = [r for r in allv if len(r["reachable"]) > 1]
        print(f"\nChose the nearest-by-way candidate: {same} of {len(allv)} valid answers; "
              f"{sum(1 for r in multi if r['candidate'] == r['nearest'])} of {len(multi)} where more than one was offered.\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
