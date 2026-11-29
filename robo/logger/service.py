"""Find the lab server's logger service on the bus (docs/recording.md, "The lab logger service").

    python -m robo.logger.service [--timeout 4]

Listens to `<ns>/session/state` with the bus configuration of the environment (ROBO_NS, ROBO_ZENOH_*) and
waits for a `SessionState` whose `service` is set. Prints it as one JSON line and exits 0 when one answered,
exits 3 when none did. The launcher runs this, in the environment its logger would run in, to decide whether
to start a logger of its own: only a service logger counts, because another console's logger stops when that
console closes.
"""
from __future__ import annotations

import argparse
import json
import sys
import threading

import robo_v1_pb2 as pb
from robo import bus as robo_bus

DEFAULT_TIMEOUT_S = 4.0  # SessionState comes at 1 Hz; the rest is time to scout and link to the lab server
NOT_FOUND = 3


def find(bus: robo_bus.Bus, timeout_s: float = DEFAULT_TIMEOUT_S) -> pb.SessionState | None:
    """The first SessionState of a service logger seen within timeout_s, or None."""
    found: list[pb.SessionState] = []
    seen = threading.Event()

    def on_state(_key: str, msg: pb.SessionState) -> None:
        if msg.service and not seen.is_set():
            found.append(msg)
            seen.set()

    bus.subscribe(robo_bus.session_key("state"), on_state, pb.SessionState)
    seen.wait(timeout_s)
    return found[0] if found else None


def describe(s: pb.SessionState) -> dict:
    return {"host": s.host, "pid": s.pid, "sessions_dir": s.sessions_dir, "recording": s.recording,
            "session_id": s.session_id, "path": s.path}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.logger.service", description=__doc__.splitlines()[0])
    ap.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S, help="seconds to wait (default %(default)s)")
    args = ap.parse_args(argv)
    bus = robo_bus.Bus()
    try:
        state = find(bus, args.timeout)
    finally:
        bus.close()
    if state is None:
        print(f"no logger service on namespace {robo_bus.namespace()} within {args.timeout:g} s", file=sys.stderr)
        return NOT_FOUND
    print(json.dumps(describe(state)), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
