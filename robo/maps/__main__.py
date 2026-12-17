"""`python -m robo.maps`: the archive service (`serve`) and the tools that read it (docs/recording.md#map-archive)."""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import threading
from pathlib import Path

from robo.maps import catalog, compare, importer, render
from robo.maps.store import DEFAULT_ROOT, Archive, log

DEFAULT_PORT = 7454


def parser() -> argparse.ArgumentParser:
    env = os.environ.get
    ap = argparse.ArgumentParser(prog="python -m robo.maps", description="The map archive: every map a robot builds, "
                                 "kept with what is needed to compare maps across sessions (docs/recording.md).")
    ap.add_argument("--archive", type=Path, default=Path(env("ROBO_MAPS_DIR") or DEFAULT_ROOT),
                    help="the archive directory (default $ROBO_MAPS_DIR or %(default)s)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sv = sub.add_parser("serve", help="the service: follow the bus, keep the archive, serve it read-only on HTTP")
    sv.add_argument("--host", default=env("ROBO_MAPS_HOST", "0.0.0.0"))
    sv.add_argument("--port", type=int, default=int(env("ROBO_MAPS_PORT") or DEFAULT_PORT))
    sv.add_argument("--robot", action="append", default=[], metavar="ID", help="archive only this robot (repeatable)")
    sv.add_argument("--interval-s", type=float, default=float(env("ROBO_MAPS_INTERVAL_S") or 180),
                    help="snapshot a changing map at most this often (default %(default)s)")
    sv.add_argument("--no-follow", action="store_true", help="serve only: do not join the bus")
    sv.add_argument("--sessions", type=Path, default=None,
                    help="the lab logger's sessions, whose keyframes (those caught up after a gap among them) are merged "
                         "into the archive (default $ROBO_MAPS_SESSIONS or ~/lab-sessions/<namespace>)")
    sv.add_argument("--no-sessions", action="store_true", help="do not read the logger's sessions")

    ls = sub.add_parser("list", help="every map: date, runs, path, area, objects, end reasons")
    ls.add_argument("--robot")
    ls.add_argument("--json", action="store_true")

    sh = sub.add_parser("show", help="a map's snapshots and runs")
    sh.add_argument("map")

    rn = sub.add_parser("render", help="a snapshot as a PNG (default: the newest)")
    rn.add_argument("map")
    rn.add_argument("--snapshot", type=int)
    rn.add_argument("--out", type=Path)

    cp = sub.add_parser("compare", help="two maps: a side-by-side PNG and a table (MAP may be MAP@SNAPSHOT)")
    cp.add_argument("a")
    cp.add_argument("b")
    cp.add_argument("--align", choices=["auto", "home", "search", "none"], default="auto",
                    help="auto: by the home origin when both maps began at home, else a search (default)")
    cp.add_argument("--out", type=Path, help="the PNG (default: compare-<A>-<B>.png here)")
    cp.add_argument("--json", action="store_true")

    im = sub.add_parser("import", help="maps saved in the rover's on-disk format (read only), e.g. ~/rover-data/maps")
    im.add_argument("dir", type=Path)
    im.add_argument("--robot", default="rover")
    im.add_argument("--force", action="store_true", help="import again maps already imported")
    im.add_argument("--revisions", action="store_true",
                    help="every saved revision (rev-N) of each map, a snapshot each, not only the newest; revisions "
                         "already there are left alone, and the map's newest snapshot stays what it was (what the "
                         "director's staging reads; not with --force)")

    rp = sub.add_parser("replay", help="feed recorded lab sessions (bus.mcap) through the archiver, in the order given")
    rp.add_argument("sessions", nargs="+", type=Path)
    rp.add_argument("--robot", action="append", default=[])
    rp.add_argument("--interval-s", type=float)
    rp.add_argument("--keep-open", action="store_true", help="leave a run still going at the end open, not closed as OPEN")
    rp.add_argument("--merge", action="store_true",
                    help="fill an archive that already holds runs (a service may be running): skip runs it has, write "
                         "only run-end snapshots and saves the archive lacks, add missing keyframes, keep map metadata, "
                         "renumber the runs in time order")

    an = sub.add_parser("annotate", help="say whether a map began on the home marker (the bus does not say)")
    an.add_argument("map")
    g = an.add_mutually_exclusive_group(required=True)
    g.add_argument("--began-at-home", action="store_true")
    g.add_argument("--not-at-home", action="store_true")
    return ap


def _resolve(arch: Archive, ref: str) -> tuple[str, str, int | None]:
    try:
        return compare.resolve(arch, ref)
    except LookupError as e:
        sys.exit(str(e))


def cmd_serve(args, arch: Archive) -> int:
    from robo.maps.archiver import Archiver
    from robo.maps.server import Server
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    follower = bus = watcher = None
    if not args.no_follow:
        from robo import bus as robo_bus
        from robo.maps.service import Follower
        bus = robo_bus.Bus()
        arc = Archiver(arch, robo_bus.namespace(), frozenset(args.robot) or None, interval_s=args.interval_s)
        follower = Follower(bus, arc).start()
        if not args.no_sessions:
            from robo.maps.sessions import SessionWatcher, default_sessions_dir
            watcher = SessionWatcher(arc, args.sessions or default_sessions_dir(robo_bus.namespace())).start()

    def health() -> dict:
        return {**(follower.health() if follower else {}), **(watcher.health() if watcher else {})}

    server = Server((args.host, args.port), arch, health)
    threading.Thread(target=server.serve_forever, name="maps-http", daemon=True).start()
    log(f"keeping {arch.root}; serving http://{args.host}:{server.server_address[1]}/maps.json"
        + ("; not following the bus" if args.no_follow else ""))
    stop.wait()
    server.shutdown()
    server.server_close()
    if watcher:
        watcher.stop()
    if follower:
        follower.stop()
        bus.close()
    return 0


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    arch = Archive(args.archive)
    if args.cmd == "serve":
        return cmd_serve(args, arch)
    if args.cmd == "list":
        rows = catalog.map_summaries(arch, args.robot)
        print(json.dumps(rows, indent=1) if args.json else (catalog.format_list(rows) if rows else "the archive is empty"))
        return 0
    if args.cmd == "show":
        robot, map_id, _ = _resolve(arch, args.map)
        print(catalog.format_show(arch, robot, map_id))
        return 0
    if args.cmd == "render":
        robot, map_id, snap = _resolve(arch, args.map)
        snap = args.snapshot if args.snapshot is not None else (snap or arch.latest_seq(robot, map_id))
        if snap is None:
            sys.exit(f"{robot}/{map_id} has no snapshot")
        try:
            meta, layers = arch.read_snapshot(robot, map_id, snap)
        except (OSError, ValueError):
            sys.exit(f"{robot}/{map_id} has no snapshot {snap}")
        out = args.out or Path(f"{map_id}-{snap:04d}.png")
        out.write_bytes(render.render_png(meta, layers))
        print(out)
        return 0
    if args.cmd == "compare":
        try:
            a, b = compare.load(arch, args.a), compare.load(arch, args.b)
        except LookupError as e:
            sys.exit(str(e))
        res = compare.compare(a, b, args.align)
        out = args.out or Path(f"compare-{a.map_id}-{b.map_id}.png")
        out.write_bytes(render.png_bytes(compare.side_by_side(a, b, res)))
        res = {k: v for k, v in res.items() if not k.startswith("_")}
        print(json.dumps(res, indent=1) if args.json else compare.format_table(res))
        print(f"picture: {out}")
        return 0
    if args.cmd == "import":
        if not args.dir.is_dir():
            sys.exit(f"{args.dir}: not a directory")
        if args.force and args.revisions:
            sys.exit("--force and --revisions do not go together: a revision already in the archive is never written "
                     "again (import --force imports a map's newest revision again)")
        res = importer.import_dir(arch, args.dir, args.robot, args.force, all_revisions=args.revisions)
        n = {k: sum(1 for r in res if r["status"] == k) for k in ("imported", "exists", "skipped")}
        for r in res:
            if r["status"] == "skipped":
                print(f"skipped {r['map_id']}" + (f" rev-{r['revision']:09d}" if "revision" in r else "") + f": {r.get('why')}")
        print(f"imported {n['imported']}, already there {n['exists']}, skipped {n['skipped']}"
              + (" (revisions)" if args.revisions else ""))
        return 0
    if args.cmd == "replay":
        from robo.maps.replay import replay
        arc = replay(arch, args.sessions, robots=frozenset(args.robot) or None, interval_s=args.interval_s,
                     close_open=not args.keep_open, merge=args.merge)
        print(json.dumps(arc.health()))
        return 0
    if args.cmd == "annotate":
        robot, map_id, _ = _resolve(arch, args.map)
        val = bool(args.began_at_home)
        arch.update_map_meta(robot, map_id, began_at_home=val, home_evidence="set by hand with `annotate`")
        print(f"{robot}/{map_id}: began at home = {val} (applies to snapshots read from now on)")
        return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())
