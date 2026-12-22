#!/usr/bin/env python3
"""The explore director on the real rover, from the runs' records (robo-control#122).

Reads each recording's run.txt, meta.txt, explore-decisions.csv and the first row of
explore-trace.csv, and prints the tables of docs/director.md, "On the real floor".
No picture or frame is opened; nothing is written.

    tools/director_real_runs.py [--root ~/rover-data/recordings] [--since 20261210]
                                [--until 20261212] [--min-seconds 60] [--runs]
"""

import argparse
import collections
import csv
import math
import pathlib
import statistics

ARMS = ("on-board", "director")


def keys(path):
    lines = path.read_text(errors="replace").splitlines()
    return dict(line.split("=", 1) for line in lines if "=" in line)


def start_pose(path):
    if not path.exists():
        return None
    with path.open(newline="") as f:
        row = next(csv.DictReader(f), None)
    return (float(row["x"]), float(row["y"])) if row else None


def load(root, since, until):
    """The real rover's runs that name a director, each sorted into a kind."""
    runs = []
    for d in sorted(root.iterdir()):
        if not (since <= d.name[:8] <= until and (d / "run.txt").exists()
                and (d / "meta.txt").exists()):
            continue
        r = keys(d / "run.txt")
        if keys(d / "meta.txt").get("host") != "rover" or "director" not in r:
            continue
        if r.get("end_reason") == "hand_drive":
            r["kind"] = "hand drive"
        elif "home_run_mode" in r:
            r["kind"] = "go home"
        else:
            r["kind"] = "explore"
        r["name"] = d.name
        r["arm"] = "director" if r["director"] == "external" else "on-board"
        r["start"] = start_pose(d / "explore-trace.csv")
        dec = d / "explore-decisions.csv"
        r["rows"] = list(csv.DictReader(dec.open(newline=""))) if dec.exists() else []
        runs.append(r)
    return runs


def num(r, key):
    return float(r[key]) if key in r else None


def spread(values, digits=1):
    v = [x for x in values if x is not None]
    if not v:
        return "not recorded"
    return (f"{statistics.median(v):.{digits}f} ({min(v):.{digits}f} to "
            f"{max(v):.{digits}f}), {len(v)}")


def ratio(a, b, scale=1.0):
    return None if a is None or not b else scale * a / b


def table(head, rows):
    print("| " + " | ".join(head) + " |")
    print("|" + "---|" * len(head))
    for row in rows:
        print("| " + " | ".join(str(c) for c in row) + " |")
    print()


PER_RUN = [
    ("run length, s", lambda r: num(r, "run_seconds"), 0),
    ("path, m", lambda r: num(r, "path_m"), 1),
    ("path, m a minute", lambda r: ratio(num(r, "path_m"), num(r, "run_seconds"), 60), 2),
    ("stations", lambda r: num(r, "stations"), 0),
    ("stations a minute", lambda r: ratio(num(r, "stations"), num(r, "run_seconds"), 60), 1),
    ("stations a metre", lambda r: ratio(num(r, "stations"), num(r, "path_m")), 1),
    ("legs", lambda r: num(r, "legs"), 0),
    ("legs done, % of legs", lambda r: ratio(num(r, "legs_done"), num(r, "legs"), 100), 0),
    ("range stops a minute", lambda r: ratio(num(r, "range_stops"), num(r, "run_seconds"), 60), 1),
    ("range stops a metre", lambda r: ratio(num(r, "range_stops"), num(r, "path_m")), 1),
    ("STUCKs", lambda r: num(r, "stucks"), 0),
    ("stall stops", lambda r: num(r, "stall_stops"), 0),
    ("time limit asked, s", lambda r: num(r, "time_limit_s"), 0),
]

TOTALS = ("run_seconds", "path_m", "stations", "legs", "legs_done", "range_stops", "stucks")


def report(runs, min_seconds, list_runs):
    print("Runs that name a director, host=rover:\n")
    count = collections.Counter((r["kind"], r["arm"]) for r in runs)
    table(["kind", *ARMS], [[k, *(count[k, a] for a in ARMS)]
                            for k in ("explore", "go home", "hand drive")])
    explores = [r for r in runs if r["kind"] == "explore"]
    used = [r for r in explores if num(r, "run_seconds") >= min_seconds]
    dropped = collections.Counter(r["arm"] for r in explores if r not in used)
    print(f"Explore runs under {min_seconds:g} s left out: "
          + ", ".join(f"{dropped[a]} {a}" for a in ARMS) + "\n")
    arm = {a: [r for r in used if r["arm"] == a] for a in ARMS}
    head = ["median (min to max), runs", *(f"{a}, {len(arm[a])} runs" for a in ARMS)]
    table(head, [[name, *(spread((f(r) for r in arm[a]), digits) for a in ARMS)]
                 for name, f, digits in PER_RUN])

    total = {a: {k: sum(num(r, k) for r in arm[a]) for k in TOTALS} for a in ARMS}
    rows = [[k, *(f"{total[a][k]:.1f}" if k in ("run_seconds", "path_m")
                  else f"{total[a][k]:.0f}" for a in ARMS)] for k in TOTALS]
    for name, key, per, scale in (("path, m a minute", "path_m", "run_seconds", 60),
                                  ("stations a metre", "stations", "path_m", 1),
                                  ("range stops a metre", "range_stops", "path_m", 1),
                                  ("legs done, %", "legs_done", "legs", 100)):
        rows.append([name, *(f"{ratio(total[a][key], total[a][per], scale):.2f}" for a in ARMS)])
    table(["total over the runs", *ARMS], rows)

    ends = collections.Counter((r["end_reason"], r["end_text"].split(":")[0], r["arm"])
                               for r in used)
    table(["how the run ended (reason: text)", *ARMS],
          [[f"{reason}: {text}", *(ends[reason, text, a] for a in ARMS)]
           for reason, text in sorted({k[:2] for k in ends})])

    ext = [r for r in runs if r["kind"] == "explore" and r["arm"] == "director"]
    print(f"The director's figures, all {len(ext)} director runs:\n")
    rows = [[k, f"{sum(num(r, k) for r in ext):.0f}"]
            for k in ("decisions", "decisions_asked", "choices_director", "choices_onboard",
                      "choices_late", "choices_invalid", "choices_none_heard",
                      "director_differed", "wait_total_s")]
    took = [float(x["took_s"]) for r in ext for x in r["rows"] if x["source"] == "director"]
    rows.append(["time to answer a taken choice, s: median (min to max), decisions",
                 spread(took, 2)])
    rows.append(["mean wait of a run, s: median (min to max), runs",
                 spread((num(r, "wait_mean_s") for r in ext if num(r, "decisions")), 2)])
    rows.append(["standing for the director, % of the runs' time",
                 f"{100 * sum(num(r, 'wait_total_s') for r in ext) / sum(num(r, 'run_seconds') for r in ext):.1f}"])
    rows.append(["model", ", ".join(sorted({x["director"] for r in ext for x in r["rows"]
                                            if x["director"]}))])
    table(["figure", "value"], rows)

    print("Maps with explore runs of both kinds (runs in time order):\n")
    maps = collections.defaultdict(list)
    for r in used:
        maps[r["map_id"]].append(r)
    rows = []
    for map_id, on_map in sorted(maps.items()):
        if len({r["arm"] for r in on_map}) < 2:
            continue
        first = on_map[0]["start"]
        for r in on_map[:sum(r["arm"] == "on-board" for r in on_map) + 1]:
            away = math.dist(first, r["start"]) if first and r["start"] else None
            rows.append([map_id, r["name"], r["arm"], f"{num(r, 'time_limit_s'):.0f}",
                         f"{num(r, 'run_seconds'):.0f}", f"{num(r, 'path_m'):.1f}",
                         r["stations"], r["end_reason"],
                         "" if away is None else f"{away:.1f}"])
    table(["map", "run", "chooser", "limit s", "ran s", "path m", "stations", "end",
           "start, m from the map's first run here"], rows)

    if list_runs:
        table(["run", "chooser", "kind", "ran s", "path m", "stations", "end", "map"],
              [[r["name"], r["arm"], r["kind"], r["run_seconds"], r["path_m"], r["stations"],
                r["end_reason"], r["map_id"]] for r in runs])


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--root", type=pathlib.Path,
                   default=pathlib.Path.home() / "rover-data" / "recordings")
    p.add_argument("--since", default="20261210")
    p.add_argument("--until", default="20261212")
    p.add_argument("--min-seconds", type=float, default=60)
    p.add_argument("--runs", action="store_true", help="also list every run")
    a = p.parse_args()
    report(load(a.root, a.since, a.until), a.min_seconds, a.runs)


if __name__ == "__main__":
    main()
