"""The agent interface: an MCP server on stdio whose tools drive robots over the bus (docs/agent.md).

    python -m robo.agent --sim                      # the running simulator in this checkout's namespace
    python -m robo.agent                            # the bus environment (ROBO_*): the lab network
    python -m robo.agent --endpoint tcp/127.0.0.1:7447 --namespace robo

stdout carries the protocol only; everything else goes to stderr. A robot whose Info.simulated is false
is read-only unless --allow-real.
"""
from __future__ import annotations

import argparse
import signal
import sys
import threading
from pathlib import Path

from robo import crash
from robo.agent import interface, mcp

INSTRUCTIONS = """\
Tools to see and drive lab robots over their bus. Start with list_robots. A robot moves only during a \
drive call, for at most the seconds given, then stops and releases control. A human console can take \
control at any time, and anyone can STOP: a drive that reports STOPPED or PRE-EMPTED must not be retried \
unless the user asks. Use read_state (range sensor, mode) and get_camera_frame to check where the robot \
is between short drives. Every call is logged in the session; results say whether the session is being \
recorded."""


def argument_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="python -m robo.agent", description=__doc__.strip().splitlines()[0])
    t = ap.add_argument_group("bus (default: the ROBO_* environment, as a console)")
    t.add_argument("--sim", action="store_true",
                   help="the running simulator from the registry, in this checkout's namespace (re-attached when "
                        "a new one starts)")
    t.add_argument("--robot", default="", help="--sim: only a simulator of this robot id")
    t.add_argument("--sim-pid", type=int, help="--sim: the simulator whose launcher has this pid")
    t.add_argument("--endpoint", help="a bus endpoint, tcp/host:port, scouting off (needs --namespace)")
    t.add_argument("--namespace", help="the bus namespace at --endpoint")
    ap.add_argument("--allow-real", action="store_true",
                    help="let the agent drive robots whose Info.simulated is false (default: they are read-only)")
    ap.add_argument("--label", default="", help="how this agent is shown as control holder (default: the MCP "
                                                 "client's name, e.g. claude-code)")
    ap.add_argument("--speed", type=float, default=0.5, help=f"cap on |linear| (default 0.5, at most {interface.HARD_MAX})")
    ap.add_argument("--turn", type=float, default=0.6, help=f"cap on |angular| (default 0.6, at most {interface.HARD_MAX})")
    ap.add_argument("--max-seconds", type=float, default=interface.MAX_DRIVE_S,
                    help=f"longest single drive (default and maximum {interface.MAX_DRIVE_S:g})")
    ap.add_argument("--description", action="append", default=[], type=Path, metavar="ROBOT_JSON",
                    help="a robot description to use for the robot it names (default: the simulator's, else the "
                         "robot repo's from robots.json)")
    ap.add_argument("--sessions-dir", type=Path, help="where recorded sessions are (default: the logger's, else "
                                                      "$ROBO_SESSIONS_DIR, else ~/robo-sessions)")
    return ap


def main(argv: list[str] | None = None) -> int:
    args = argument_parser().parse_args(argv)
    if args.endpoint and not args.namespace:
        print("--endpoint needs --namespace", file=sys.stderr)
        return 2
    if args.sim and args.endpoint:
        print("--sim and --endpoint exclude each other", file=sys.stderr)
        return 2
    mode = "sim" if args.sim else "endpoint" if args.endpoint else "env"
    where = interface.Bus(mode=mode, endpoint=args.endpoint or "", namespace=args.namespace or "",
                          robot=args.robot, sim_pid=args.sim_pid)
    log = lambda s: print(f"robo.agent: {s}", file=sys.stderr, flush=True)  # noqa: E731
    agent = interface.AgentInterface(where, allow_real=args.allow_real, label=args.label or "agent",
                                     sessions_dir=args.sessions_dir, descriptions=args.description, speed_cap=args.speed, turn_cap=args.turn,
                                     max_drive_s=args.max_seconds, log=log)

    def on_initialize(client: dict) -> None:
        if not args.label and client.get("name"):
            agent.label = f"{client['name']} (MCP)"

    crash.install("agent", on_crash=agent.close)
    server = mcp.Server("robo-control", (crash.checkout_commit() or "dev")[:12], agent.tools(),
                        instructions=INSTRUCTIONS, on_initialize=on_initialize)
    if threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    log(f"serving on stdio ({mode}{', real robots allowed' if args.allow_real else ''})")
    try:
        server.serve()
    except KeyboardInterrupt:
        pass
    finally:
        agent.close()
        crash.uninstall()
    return 0


if __name__ == "__main__":
    sys.exit(main())
