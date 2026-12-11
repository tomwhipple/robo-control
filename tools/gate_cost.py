#!/usr/bin/env python3
"""Print what the pre-push gates cost, from the logs `make prepush` leaves (robo-control#155, docs/gate-cost.md).

    python3 tools/gate_cost.py [--last N] [<logs dir> ...]      (default: build/prepush-logs of this checkout)

A directory of logs is one gate run: <gate>.secs (seconds), <gate>.rc (exit status) and <gate>.log. The output
is a Markdown table, one row per run, a gate's seconds followed by its status when it did not pass (rc 124 is a
time limit), and the run's wall time (the slowest gate: they run side by side), then the median and the worst
of each column. Give several logs directories (`.claude/worktrees/*/build/prepush-logs`) to see every checkout's.
"""
from __future__ import annotations

import argparse
import statistics
import sys
from pathlib import Path

GATES = ("host", "pytest", "wander-test", "playback-test", "parity-test")


def read_int(path: Path) -> int | None:
    try:
        return int(path.read_text().strip())
    except (OSError, ValueError):
        return None


def runs(roots: list[Path]) -> list[tuple[str, Path]]:
    found: dict[Path, str] = {}
    for root in roots:
        if not root.is_dir():
            continue
        for d in sorted(p for p in root.iterdir() if p.is_dir()):
            if any((d / f"{g}.secs").exists() for g in GATES):
                found[d.resolve()] = d.name
    return sorted((name, d) for d, name in found.items())


def cell(secs: int | None, rc: int | None) -> str:
    if secs is None:
        return "-"
    return f"{secs}" if rc in (0, None) else f"{secs} (rc {rc})"


def table(found: list[tuple[str, Path]]) -> str:
    head = ["run", *GATES, "wall s", "passed"]
    rows = []
    seconds: dict[str, list[int]] = {g: [] for g in (*GATES, "wall s")}
    for name, d in found:
        secs = {g: read_int(d / f"{g}.secs") for g in GATES}
        rcs = {g: read_int(d / f"{g}.rc") for g in GATES}
        ran = [s for s in secs.values() if s is not None]
        wall = max(ran) if ran else None
        ok = all(rcs[g] in (0, None) for g in GATES if secs[g] is not None)
        rows.append([name, *(cell(secs[g], rcs[g]) for g in GATES), "-" if wall is None else str(wall), "yes" if ok else "NO"])
        for g in GATES:
            if secs[g] is not None:
                seconds[g].append(secs[g])
        if wall is not None:
            seconds["wall s"].append(wall)
    if rows:
        rows.append(["median", *(str(round(statistics.median(seconds[g]))) if seconds[g] else "-" for g in (*GATES, "wall s")),
                     f"{sum(r[-1] == 'yes' for r in rows)} of {len(rows)}"])
        rows.append(["worst", *(str(max(seconds[g])) if seconds[g] else "-" for g in (*GATES, "wall s")), ""])
    lines = ["| " + " | ".join(head) + " |", "|" + "|".join("---" for _ in head) + "|"]
    lines += ["| " + " | ".join(r) + " |" for r in rows]
    return "\n".join(lines)


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--last", type=int, default=0, help="only the newest N runs")
    ap.add_argument("roots", nargs="*", type=Path, default=[Path("build/prepush-logs")])
    args = ap.parse_args(argv)
    found = runs(args.roots)
    if args.last:
        found = found[-args.last:]
    if not found:
        print("no gate logs found in " + ", ".join(map(str, args.roots)), file=sys.stderr)
        return 1
    print(table(found))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
