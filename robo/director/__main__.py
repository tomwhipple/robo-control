from __future__ import annotations

import argparse
import os
import signal
import sys
import threading

from robo import bus as robo_bus
from robo.director import goal, instructions, ollama, questions
from robo.director.service import Director, Settings


def parser() -> argparse.ArgumentParser:
    env = ollama.env_settings()
    ap = argparse.ArgumentParser(prog="python -m robo.director", description="Choose where an exploring rover goes next, "
                                 "with a local model, when its run has an external director (docs/director.md).")
    ap.add_argument("--host", default=env["host"], help="Ollama endpoint (default $ROBO_DIRECTOR_HOST or %(default)s)")
    ap.add_argument("--model", default=env["model"], help="model (default $ROBO_DIRECTOR_MODEL or %(default)s)")
    ap.add_argument("--num-ctx", type=int, default=env["num_ctx"], help="context window to ask Ollama for (default %(default)s)")
    ap.add_argument("--keep-alive", default="10m", help="how long Ollama keeps the model loaded after the last decision")
    ap.add_argument("--think", default="off", choices=("off", "on", "low", "medium", "high"),
                    help="the model's thinking (default off: the answer must come within the offer's wait_s)")
    ap.add_argument("--num-predict", type=int, default=ollama.DEFAULT_NUM_PREDICT, help="most tokens in an answer")
    ap.add_argument("--no-picture", action="store_true", help="send the brief as text only, without the picture of the map")
    ap.add_argument("--allow-end", action="store_true", help="let the model end the run (default: it only chooses a candidate)")
    ap.add_argument("--show-own", action="store_true", help="tell the model which candidate the robot's own rule would take")
    ap.add_argument("--goal", default=os.environ.get("ROBO_DIRECTOR_GOAL", ""), metavar="TEXT",
                    help="what the operator wants from this exploration, at most 400 characters (default $ROBO_DIRECTOR_GOAL); "
                    "the goal file wins when it has text, and a goal sent from a console wins over both")
    ap.add_argument("--goal-file", default=os.environ.get("ROBO_DIRECTOR_GOAL_FILE") or goal.default_file(), metavar="PATH",
                    help="a file with the goal, re-read when it changes (default $ROBO_DIRECTOR_GOAL_FILE or %(default)s); "
                    "empty or missing: no goal from the file")
    ap.add_argument("--state-file", default=os.environ.get("ROBO_DIRECTOR_STATE_FILE", instructions.default_file()), metavar="PATH",
                    help="where the goal and hints an operator sent from a console are kept, so a restart loses nothing "
                    "(default $ROBO_DIRECTOR_STATE_FILE or %(default)s); empty: not kept")
    ap.add_argument("--margin", type=float, default=0.6, metavar="S", help="seconds kept back from the offer's wait_s")
    ap.add_argument("--robot", action="append", default=[], metavar="ID",
                    help="direct only this robot (repeatable; default: every robot that offers candidates)")
    qa = ap.add_argument_group("questions", "questions about what a robot and the lab cameras see now (maprun ask, the Map tab)")
    qa.add_argument("--camera", action="append", default=[], type=_camera_arg, metavar="NAME=URL",
                    help="a lab camera a question may be asked about, besides those of cameras.json (repeatable)")
    qa.add_argument("--no-lab-cameras", action="store_true",
                    help="do not read cameras.json in the settings directory for the lab cameras (only --camera)")
    qa.add_argument("--ask-timeout", type=float, default=30.0, metavar="S",
                    help="a question's whole work, pictures and model, at most (default %(default)s)")
    qa.add_argument("--ask-num-predict", type=int, default=questions.NUM_PREDICT, metavar="N",
                    help="most tokens in an answer (default %(default)s)")
    return ap


def _camera_arg(text: str) -> tuple[str, str]:
    from robo.console.cameras import parse_camera
    return parse_camera(text)


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    try:
        ollama.check_allowed(args.host, args.model)
    except ollama.Refused as e:
        print(f"director: refused: {e}", file=sys.stderr)
        return 2
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    settings = Settings(host=args.host, model=args.model, num_ctx=args.num_ctx, num_predict=args.num_predict,
                        think={"off": False, "on": True}.get(args.think, args.think), keep_alive=args.keep_alive,
                        picture=not args.no_picture, allow_end=args.allow_end, show_own=args.show_own,
                        goal=args.goal, goal_file=args.goal_file, state_file=args.state_file or None, margin_s=args.margin, robots=frozenset(args.robot) or None,
                        ask_timeout_s=args.ask_timeout, ask_num_predict=args.ask_num_predict, lab_cameras=dict(args.camera),
                        lab_cameras_file=not args.no_lab_cameras)
    bus = robo_bus.Bus()
    director = Director(bus, settings).start()
    stop.wait()
    director.stop()
    bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
