"""Simulators on the lab server, from the command line (docs/interfaces.md §7).

    python -m robo.labsim list              the service's simulators and the robots it can start
    python -m robo.labsim start ROBOT       start one; prints it once its adapter answers
    python -m robo.labsim stop ID           stop one; returns once its processes are gone
    python -m robo.labsim env ID            the bus environment of a console on it, as shell assignments

Uses the bus of the environment (ROBO_NS, ROBO_ZENOH_*); --connect tcp/<lab server>:7449 where multicast
does not reach the lab server. --json prints one JSON object. Exit codes: 0 done, 1 refused or failed,
3 no simulator service answered.
"""
from __future__ import annotations

import argparse
import json
import shlex
import sys
import time

from robo import bus as robo_bus
from robo import labsim

NO_SERVICE = 3


def age(ns: int) -> str:
    s = max(0, int(time.time() - ns / 1e9))
    return f"{s // 3600}h{s % 3600 // 60:02d}m" if s >= 3600 else f"{s // 60}m{s % 60:02d}s"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.labsim", description=__doc__.splitlines()[0])
    ap.add_argument("--json", action="store_true", help="print one JSON object")
    ap.add_argument("--connect", metavar="ENDPOINT", help="connect to the lab server here (scouting stays on)")
    ap.add_argument("--wait", type=float, default=labsim.DEFAULT_WAIT_S, metavar="S",
                    help="seconds to wait for the service (default %(default)s)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="the service's simulators and the robots it can start")
    st = sub.add_parser("start", help="start a simulator of ROBOT")
    st.add_argument("robot")
    st.add_argument("--timeout", type=float, default=labsim.START_TIMEOUT_S)
    sp = sub.add_parser("stop", help="stop simulator ID")
    sp.add_argument("id")
    sp.add_argument("--timeout", type=float, default=labsim.STOP_TIMEOUT_S)
    en = sub.add_parser("env", help="the bus environment of a console on simulator ID")
    en.add_argument("id")
    args = ap.parse_args(argv)

    bus = robo_bus.Bus(connect=[args.connect] if args.connect else None)
    try:
        with labsim.Client(bus) as lab:
            try:
                return run(lab, args)
            except labsim.NoService as err:
                print(err, file=sys.stderr)
                return NO_SERVICE
            except labsim.LabSimError as err:
                print(err, file=sys.stderr)
                return 1
    finally:
        bus.close()


def run(lab: labsim.Client, args) -> int:
    if args.cmd == "list":
        svc = lab.service(args.wait)
        if svc is None:
            raise labsim.NoService(f"no lab simulator service on namespace {robo_bus.namespace()}")
        if args.json:
            print(json.dumps(svc.as_dict()))
            return 0
        print(f"lab simulators on {svc.host} ({len(svc.simulators)} of at most {svc.max_running}); "
              f"can start: {', '.join(svc.robots) or 'nothing'}")
        for s in svc.simulators:
            print(f"  {s.id:<14} {s.name:<10} {s.state:<9} ns={s.namespace:<16} {','.join(s.endpoints) or '-':<24} "
                  f"up {age(s.started_ns)}  by {s.requester or '?'}")
        return 0
    if args.cmd == "start":
        sim = lab.start(args.robot, timeout_s=args.timeout, wait_s=args.wait)
        print(json.dumps(sim.as_dict()) if args.json else
              f"{sim.id}: {sim.name} simulated on {sim.host}, namespace {sim.namespace}, adapter at "
              f"{', '.join(sim.endpoints)}")
        return 0
    if args.cmd == "stop":
        sim = lab.stop(args.id, timeout_s=args.timeout, wait_s=args.wait)
        print(json.dumps(sim.as_dict()) if args.json else f"{sim.id}: stopped")
        return 0
    if args.cmd == "env":
        sims = {s.id: s for s in lab.list(args.wait)}
        if args.id not in sims:
            raise labsim.LabSimError(f"no simulator {args.id!r} (running: {', '.join(sorted(sims)) or 'none'})")
        env = sims[args.id].bus_env()
        print(json.dumps(env) if args.json else " ".join(f"{k}={shlex.quote(v)}" for k, v in env.items()))
        return 0
    raise AssertionError(args.cmd)


if __name__ == "__main__":
    sys.exit(main())
