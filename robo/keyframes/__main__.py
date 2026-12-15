from __future__ import annotations

import argparse
import os
import signal
import sys
import threading
from pathlib import Path

from robo.keyframes import store as store_mod
from robo.keyframes.server import Server
from robo.keyframes.store import Store, log

DEFAULT_PORT = 7453


def parser() -> argparse.ArgumentParser:
    env = os.environ.get
    ap = argparse.ArgumentParser(prog="python -m robo.keyframes", description="Keep the rover's keyframe pictures on "
                                 "this machine and serve them read-only over HTTP (docs/lab-server.md).")
    ap.add_argument("--store", type=Path, default=Path(env("ROBO_KEYFRAME_STORE") or store_mod.DEFAULT_STORE),
                    help="where fetched pictures are kept: <store>/<robot>/<map_id>/<id>.jpg "
                         "(default $ROBO_KEYFRAME_STORE or %(default)s)")
    ap.add_argument("--maps", type=Path, default=Path(env("ROBO_KEYFRAME_MAPS") or store_mod.DEFAULT_MAPS),
                    help="the pulled maps, read as the second place to look (default $ROBO_KEYFRAME_MAPS or %(default)s)")
    ap.add_argument("--host", default=env("ROBO_KEYFRAME_HOST", "0.0.0.0"), help="address to bind (default %(default)s)")
    ap.add_argument("--port", type=int, default=int(env("ROBO_KEYFRAME_PORT") or DEFAULT_PORT),
                    help="HTTP port (default $ROBO_KEYFRAME_PORT or %(default)s)")
    ap.add_argument("--cap-gb", type=float, default=float(env("ROBO_KEYFRAME_CAP_GB") or 5),
                    help="size cap of the store; the oldest maps are dropped first (default %(default)s GB)")
    ap.add_argument("--robot", action="append", default=[], metavar="ID",
                    help="mirror only this robot's keyframes (repeatable; default: every robot)")
    ap.add_argument("--archive-url", default=env("ROBO_KEYFRAME_ARCHIVE_URL", "http://127.0.0.1:7454"),
                    help="the map archive (robo.maps serve) whose keyframes this store should have pictures of: those "
                         "it lacks are fetched while the robot is on their map ('none' turns the catch-up off; default "
                         "$ROBO_KEYFRAME_ARCHIVE_URL or %(default)s)")
    ap.add_argument("--no-follow", action="store_true",
                    help="serve only: do not join the bus or fetch anything (for trying the server by hand)")
    return ap


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    store = Store(args.store, args.maps, int(args.cap_gb * (1 << 30)))
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    follower = bus = None
    if not args.no_follow:
        from robo import bus as robo_bus
        from robo.keyframes.service import Follower
        bus = robo_bus.Bus()
        url = "" if args.archive_url.strip().lower() in ("", "none", "off") else args.archive_url.strip()
        follower = Follower(bus, store, frozenset(args.robot) or None, archive_url=url).start()
    server = Server((args.host, args.port), store, follower.health if follower else dict)
    threading.Thread(target=server.serve_forever, name="keyframes-http", daemon=True).start()
    log(f"serving http://{args.host}:{server.server_address[1]}/keyframes/<robot>/<map_id>/<id>.jpg from {args.store}, "
        f"then {args.maps}; store cap {args.cap_gb:g} GB" + ("; not following the bus" if args.no_follow else ""))
    stop.wait()
    server.shutdown()
    server.server_close()
    if follower:
        follower.stop()
        bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
