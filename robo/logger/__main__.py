from __future__ import annotations

import argparse
import os
import signal
import sys
import threading

from robo import bus as robo_bus
from robo.logger.recorder import Recorder, default_sessions_dir


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.logger", description="Record the bus into MCAP sessions.")
    ap.add_argument("--dir", default=None, help="sessions directory (default $ROBO_SESSIONS_DIR or ~/robo-sessions)")
    ap.add_argument("--idle-s", type=float, default=180.0, help="pause recording after this long without activity")
    ap.add_argument("--preroll-s", type=float, default=5.0, help="seconds of messages kept in memory while idle")
    ap.add_argument("--session-gap-s", type=float, default=1800.0, help="idle time after which the session ends")
    ap.add_argument("--label", default=os.environ.get("ROBO_SESSION_LABEL", ""), help="label stored in the manifest")
    ap.add_argument("--service", action="store_true",
                    help="announce this as the lab server's always-on logger: a launcher that sees it starts none")
    args = ap.parse_args(argv)

    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())

    bus = robo_bus.Bus()
    rec = Recorder(bus, args.dir or default_sessions_dir(), idle_s=args.idle_s, preroll_s=args.preroll_s,
                   session_gap_s=args.session_gap_s, label=args.label, service=args.service)
    rec.start()
    print(f"logger: ns={robo_bus.namespace()} dir={rec.sessions_dir}{' (service)' if args.service else ''}",
          file=sys.stderr, flush=True)
    stop.wait()
    rec.stop()
    bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
