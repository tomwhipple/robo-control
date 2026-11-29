"""The lab server's sessions from this machine (docs/interfaces.md §8).

    python -m robo.labsessions [--json] [--connect EP] [--cache DIR] list [--robot ID]
    python -m robo.labsessions [...] fetch ID [--video | --camera ROBOT/CAMERA ...]
    python -m robo.labsessions [...] open ID [--video | --camera ROBOT/CAMERA ...]

`list` prints the service's sessions, `fetch` copies one into the cache (default ~/robo-sessions/lab, or
$ROBO_LAB_SESSIONS_CACHE) and prints its directory, `open` fetches it and opens it in the Rerun viewer.
Exit 0 done, 1 refused or failed, 3 no service.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import subprocess
import sys
import time

from robo import labsessions

NOT_FOUND = 3


def _size(n: int) -> str:
    for unit in ("B", "KB", "MB", "GB"):
        if n < 1000 or unit == "GB":
            return f"{n:.0f} {unit}" if unit == "B" else f"{n:.1f} {unit}"
        n /= 1000
    return str(n)


def _printer(quiet: bool):
    last = [0.0]

    def show(p: labsessions.Progress) -> None:
        now = time.monotonic()
        if quiet or (not p.finished and now - last[0] < 0.5):
            return
        last[0] = now
        print(f"\r{p.session_id}: {_size(p.done)} of {_size(p.total)} {p.file}".ljust(100), end="" if not p.finished
              else "\n", file=sys.stderr, flush=True)
    return show


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robo.labsessions", description=__doc__.splitlines()[0])
    ap.add_argument("--json", action="store_true", help="print JSON")
    ap.add_argument("--connect", metavar="EP", help="the lab server's endpoint, where multicast does not reach "
                    "(tcp/192.168.2.5:7450)")
    ap.add_argument("--cache", help="the cache directory (default $ROBO_LAB_SESSIONS_CACHE or ~/robo-sessions/lab)")
    ap.add_argument("--wait", type=float, default=labsessions.DEFAULT_WAIT_S, help="seconds to wait for the service")
    sub = ap.add_subparsers(dest="cmd", required=True)
    ls = sub.add_parser("list", help="the service's sessions, newest first")
    ls.add_argument("--robot", help="only sessions that recorded this robot")
    for name in ("fetch", "open"):
        p = sub.add_parser(name, help="copy a session into the cache" + (" and open it in Rerun" if name == "open" else ""))
        p.add_argument("id")
        g = p.add_mutually_exclusive_group()
        g.add_argument("--video", action="store_true", help="also every video file")
        g.add_argument("--camera", action="append", default=[], metavar="ROBOT/CAMERA", help="also this camera's video")
        p.add_argument("--quiet", action="store_true", help="no progress on stderr")
    args = ap.parse_args(argv)

    if args.connect:
        os.environ["ROBO_ZENOH_CONNECT"] = args.connect
    try:
        with labsessions.Client(cache_dir=args.cache) as lab:
            if args.cmd == "list":
                sessions = lab.list(args.robot, wait_s=args.wait)
                if args.json:
                    print(json.dumps({"host": lab.host, "sessions_dir": lab.sessions_dir,
                                      "sessions": [s.as_dict() for s in sessions]}, indent=2))
                    return 0
                print(f"{len(sessions)} sessions on {lab.host}:{lab.sessions_dir}")
                for s in sessions:
                    start = dt.datetime.fromtimestamp(s.start_ns / 1e9).strftime("%Y-%m-%d %H:%M:%S") if s.start_ns else "?"
                    flags = ("recording " if s.recording else "") + ("cached" if s.path else "")
                    print(f"  {s.id}  {start}  {s.duration_s / 60:5.1f} min  {_size(s.bytes):>9} "
                          f"(video {_size(s.video_bytes)})  {','.join(s.robots)}  {s.label}  {flags}".rstrip())
                return 0
            video = True if args.video else (args.camera or False)
            path = lab.fetch(args.id, video=video, progress=_printer(args.quiet or args.json), wait_s=args.wait)
            print(json.dumps({"path": str(path)}) if args.json else path)
            if args.cmd == "open":
                return subprocess.call([sys.executable, "-m", "robo.logger.to_rerun", "--session", str(path)])
            return 0
    except labsessions.NoService as exc:
        print(f"{exc} within {args.wait:g} s", file=sys.stderr)
        return NOT_FOUND
    except labsessions.LabSessionsError as exc:
        print(f"labsessions: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
