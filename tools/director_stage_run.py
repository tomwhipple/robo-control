#!/usr/bin/env python3
"""Ask a real Ollama model about the staged decisions (docs/director.md, "Evidence"), one request at a time.

    PYTHONPATH=<worktree>:<worktree>/build/gen/py python tools/director_stage_run.py --out RESULT.json
        [--host URL] [--model NAME] [--modes picture,text] [--think off|on] [--repeat N] [--only SUBSTRING]
        [--num-predict N] [--allow-end] [--show-own] [--archive DIR | --pulled DIR]

The saved revisions are read from the lab's map archive (--archive, default $ROBO_MAPS_DIR or ~/rover-data/map-archive);
one it lacks from the pulled maps, and stderr and each row's `source` say so (robo-control#137). --pulled DIR reads a copy
of the rover's map store instead. The model is asked through robo.director.ask, the director service's own path. Nothing but the Ollama endpoint named
is contacted (a cloud model or ollama.com is refused). The Mac is shared: requests are sequential, and with --unload
the model is freed at the end.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from robo.director import ask, ollama  # noqa: E402
from robo.testing import director_stage as stage  # noqa: E402


def main(argv: list[str]) -> int:
    env = ollama.env_settings()
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", required=True)
    ap.add_argument("--host", default=env["host"])
    ap.add_argument("--model", default=env["model"])
    ap.add_argument("--modes", default="picture,text", help="comma-separated: picture, text (order is kept)")
    ap.add_argument("--think", default="off", choices=("off", "on", "low", "medium", "high"))
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--only", default="", help="only scenarios whose name contains this")
    ap.add_argument("--num-predict", type=int, default=ollama.DEFAULT_NUM_PREDICT)
    ap.add_argument("--num-ctx", type=int, default=ollama.DEFAULT_NUM_CTX)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--allow-end", action="store_true")
    ap.add_argument("--show-own", action="store_true")
    ap.add_argument("--unload", action="store_true")
    ap.add_argument("--archive", type=Path, default=stage.ARCHIVE, help="the lab's map archive (default %(default)s)")
    ap.add_argument("--pulled", type=Path, default=None,
                    help="read the revisions from this copy of the rover's map store (pull-maps), not the archive")
    args = ap.parse_args(argv[1:])
    think: bool | str = {"off": False, "on": True}.get(args.think, args.think)
    model = ollama.Ollama(args.host, args.model, num_ctx=args.num_ctx, num_predict=args.num_predict, think=think,
                          keep_alive="10m")
    scenarios = [s for s in stage.all_scenarios(root=args.pulled, archive=args.archive) if args.only in s.name]
    for src, revs in stage.sources(scenarios).items():
        print(f"read from {src}: {len(revs)} revisions ({', '.join(revs)})", flush=True)
    rows = []
    for rep in range(args.repeat):
        for sc in scenarios:
            for mode in args.modes.split(","):
                m = sc.saved
                res = ask.ask(model, sc.msg, occupancy=(m.occ, m.x0, m.y0), cell_m=m.cell_m, objects=sc.objects,
                              past=sc.past, trail=sc.trail, timeout_s=args.timeout,
                              settings=ask.Settings(picture=mode == "picture", allow_end=args.allow_end,
                                                    show_own=args.show_own))
                v, a = res.verdict, res.answer
                row = {"scenario": sc.name, "mode": mode, "rep": rep, "think": args.think, "reachable": res.ids,
                       "nearest": sc.nearest, "made_up": sc.made_up, "source": m.source, "origin": m.origin, "wall_s": round(res.wall_s, 3),
                       "ollama_s": round(a.seconds, 3) if a else None, "load_s": round(a.load_s, 3) if a else None,
                       "out_tokens": a.out_tokens if a else None, "prompt_tokens": a.prompt_tokens if a else None,
                       "done_reason": a.done_reason if a else None, "valid": bool(v and v.ok),
                       "candidate": v.candidate if v and v.ok else None, "end": v.end if v and v.ok else None,
                       "reason": v.reason if v and v.ok else None, "why_invalid": v.why if v and not v.ok else "",
                       "raw": a.content if a else "", "thinking_chars": len(a.thinking) if a else 0,
                       "error": res.error, "png_bytes": len(res.png) if res.png else 0, "prompt_chars": len(res.prompt)}
                rows.append(row)
                print(f"{sc.name:45s} {mode:8s} {row['wall_s']:6.2f}s ok={row['valid']!s:5} -> #{row['candidate']} "
                      f"(nearest #{sc.nearest}) tok={row['out_tokens']} {row['reason'] or row['error'] or row['why_invalid']}",
                      flush=True)
                Path(args.out).write_text(json.dumps({"model": args.model, "host": args.host, "think": args.think,
                                                      "date": time.strftime("%Y-%m-%d %H:%M:%S"), "rows": rows}, indent=1))
    if args.unload:
        model.unload()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
