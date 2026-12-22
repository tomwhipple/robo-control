from __future__ import annotations

import argparse
import os
import signal
import sys
import threading
from pathlib import Path

from robo import bus as robo_bus
from robo.labeller import history, ollama
from robo.labeller.service import Labeller, Settings


def parser() -> argparse.ArgumentParser:
    env = ollama.env_settings()
    ap = argparse.ArgumentParser(prog="python -m robo.labeller", description="Name what the rover's keyframes show "
                                 "with a local vision model and put it on the map (docs/labeller.md).")
    ap.add_argument("--host", default=env["host"], help="Ollama endpoint (default $OLLAMA_HOST or %(default)s)")
    ap.add_argument("--model", default=env["model"], help="vision model (default $ROBO_LABELLER_MODEL or %(default)s)")
    ap.add_argument("--num-ctx", type=int, default=env.get("num_ctx"),
                    help="context window to ask Ollama for (default $ROBO_LABELLER_NUM_CTX or %(default)s; "
                         "the benchmark's frames are answered the same at 8192 as at the model's baked 98304)")
    ap.add_argument("--keep-alive", default="2m", help="how long Ollama keeps the model on the GPU after the last frame")
    ap.add_argument("--robot", action="append", default=[], metavar="ID",
                    help="label only this robot's keyframes (repeatable; default: every robot)")
    ap.add_argument("--queue", type=int, default=8, help="keyframes kept waiting; the oldest beyond it is dropped")
    ap.add_argument("--no-appearance", action="store_true",
                    help="merge by position and name only (the old rule): no crops kept, no features, no rays")
    ap.add_argument("--pair-check-per-min", type=int, default=0, metavar="N",
                    help="ask the model at most N times a minute whether two crops show one object, for the pairs the "
                         "features leave undecided (default 0: off)")
    ap.add_argument("--state-dir", default=None, metavar="DIR",
                    help="keep each map's sightings and the model's replies here, and restore them on a restart "
                         "(default $ROBO_LABELLER_STATE or ~/.local/state/robo-control/labeller/<namespace>)")
    ap.add_argument("--no-history", action="store_true", help="keep nothing: a restart starts every map afresh")
    ap.add_argument("--no-ask-rover", action="store_true", default=os.environ.get("ROBO_LABELLER_ASK_ROVER", "1") == "0",
                    help="label only the keyframes the mapper announces: do not ask it for those of its map there is no record of "
                         "(also $ROBO_LABELLER_ASK_ROVER=0; needs the history)")
    return ap


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    try:
        ollama.check_allowed(args.host, args.model)
    except ollama.Refused as e:
        print(f"labeller: refused: {e}", file=sys.stderr)
        return 2
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    settings = Settings(host=args.host, model=args.model, num_ctx=args.num_ctx, keep_alive=args.keep_alive,
                        queue_max=args.queue, robots=frozenset(args.robot) or None,
                        appearance=not args.no_appearance, pair_check_per_min=args.pair_check_per_min, ask_rover=not args.no_ask_rover,
                        state_dir=None if args.no_history else (Path(args.state_dir) if args.state_dir
                                                                else history.default_state_dir(robo_bus.namespace())))
    bus = robo_bus.Bus()
    labeller = Labeller(bus, settings).start()
    stop.wait()
    labeller.stop()
    bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
