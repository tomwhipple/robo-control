"""Import maps saved in the rover's own on-disk format (rover-bot `pi/slam/map_dir.hpp`, `map_store.hpp`), read only.

`<root>/<map_id>/rev-NNNNNNNNN/{manifest, tiles.rvmap, surface.rvmap, stuck.rvmap}` as `make pull-maps` brings them to
`~/rover-data/maps`. The newest revision whose manifest CRC and tile records check out is imported; older ones are not,
unless every revision is asked for (`import_revisions`, `import --revisions`): then each `rev-N` is a snapshot of its own,
found again by `revision_snapshots` (what the director's staging reads, robo-control#137).

Read: the cells of the three layers (occupancy = tiles.rvmap, surface_gain, stuck: the same record format, every
record CRC-checked), the station graph (stations from the manifest, "odometry" edges between consecutive stations,
"match" edges from its match lines), the home flag (the map began on the home marker), the off-limits rectangles,
the map's save time and last pose. NOT read: the keyframes' features (`.rvkf`) and sweeps (`.rvst`), the odometry
rows, the corrections: nothing a comparison of maps uses. Not on disk at all, so absent from an imported map: the
labelled objects (they come from the lab's labeller, not the rover), the run history (when it drove, why it stopped,
the director), the lab session; the entry has a single index line for the map, marked `imported`, with the span from
the first station to the save and the length of the station-to-station path (not the distance driven).
"""
from __future__ import annotations

import re
import struct
import zlib
from pathlib import Path

import numpy as np

from robo.maps import grid, render
from robo.maps.grid import Layer
from robo.maps.store import Archive, log, utc, valid_name

TILE = 64
RECORD = 4 + 4 + 8 + TILE * TILE + 4
MAGIC, END_MAGIC = b"RVMAP\0\0\1", b"RVEND\0\0\0"
LAYER_FILES = (("occupancy", "tiles.rvmap", "i1"), ("surface_gain", "surface.rvmap", "u1"), ("stuck", "stuck.rvmap", "u1"))
SPECS = {
    "occupancy": {"type": "int8", "scale": 0.1, "offset": 0.0, "unit": "log-odds", "unknown_raw": 0},
    "surface_gain": {"type": "uint8", "scale": 0.01, "offset": 0.0, "unit": "m/s/V", "unknown_raw": 0},
    "stuck": {"type": "uint8", "scale": 1.0, "offset": 0.0, "unit": "", "unknown_raw": 0},
}
MAP_ID_TIME = re.compile(r"map-(\d{4})(\d{2})(\d{2})-(\d{2})(\d{2})(\d{2})")


class ImportError_(Exception):
    pass


def read_tiles(path: Path, dtype: str) -> tuple[dict[tuple[int, int], np.ndarray], float, int]:
    """(tiles by (tx, ty), cell_m, saved revision) of a map store file; ImportError_ when anything fails its check."""
    data = path.read_bytes()
    if len(data) < 32 + 12 or data[:8] != MAGIC:
        raise ImportError_(f"{path.name}: not a map store file")
    version, cell_m, side, count, rev = struct.unpack_from("<IfIIQ", data, 8)
    if version != 1 or side != TILE:
        raise ImportError_(f"{path.name}: version {version}, tile side {side}: not understood")
    if len(data) != 32 + count * RECORD + 12 or data[-12:-4] != END_MAGIC:
        raise ImportError_(f"{path.name}: the size does not fit {count} tiles, or no end mark")
    if zlib.crc32(data[:32]) != struct.unpack_from("<I", data, len(data) - 4)[0]:
        raise ImportError_(f"{path.name}: header CRC does not match")
    tiles = {}
    for k in range(count):
        o = 32 + k * RECORD
        if zlib.crc32(data[o:o + RECORD - 4]) != struct.unpack_from("<I", data, o + RECORD - 4)[0]:
            raise ImportError_(f"{path.name}: tile {k} CRC does not match")
        tx, ty = struct.unpack_from("<ii", data, o)
        tiles[(tx, ty)] = np.frombuffer(data, dtype=dtype, count=TILE * TILE, offset=o + 16).reshape(TILE, TILE).copy()
    return tiles, cell_m, rev


def layer_from_tiles(tiles: dict[tuple[int, int], np.ndarray], dtype: str, spec: dict) -> Layer | None:
    if not tiles:
        return None
    txs, tys = [k[0] for k in tiles], [k[1] for k in tiles]
    tx0, ty0 = min(txs), min(tys)
    arr = np.zeros(((max(tys) - ty0 + 1) * TILE, (max(txs) - tx0 + 1) * TILE), dtype=dtype)
    for (tx, ty), t in tiles.items():
        arr[(ty - ty0) * TILE:(ty - ty0 + 1) * TILE, (tx - tx0) * TILE:(tx - tx0 + 1) * TILE] = t
    arr, x0, y0 = grid.crop(arr, tx0 * TILE, ty0 * TILE, 0)
    return Layer(np.ascontiguousarray(arr), int(x0), int(y0), dict(spec))


def parse_manifest(path: Path) -> dict:
    """The manifest's lines as a dict; ImportError_ when its CRC does not match (the CRC covers every line before it)."""
    raw = path.read_bytes()
    cut = raw.rfind(b"crc32 ")
    if cut < 0:
        raise ImportError_("manifest has no crc32 line")
    want = int(raw[cut:].split()[1], 16)
    if zlib.crc32(raw[:cut]) != want:
        raise ImportError_("manifest CRC does not match")
    m: dict = {"stations": [], "matches": [], "offrects": [], "keyframes": 0}
    for ln in raw[:cut].decode("ascii", "replace").split("\n"):
        f = ln.split()
        if not f:
            continue
        k = f[0]
        try:
            if k in ("map_id", "boot_id"):
                m[k] = f[1]
            elif k in ("seq", "map_revision", "saved_wall_ns", "clean", "tiles", "home"):
                m[k] = int(f[1])
            elif k == "cell_m":
                m[k] = float(f[1])
            elif k == "last_pose":
                m[k] = [float(v) for v in f[1:4]]
            elif k == "station":
                n = int(f[16])      # station id x y heading cov(9) t_stop_boot_ns stamp_wall_ns n kf-ids...
                m["stations"].append({"id": int(f[1]), "x": float(f[2]), "y": float(f[3]), "yaw": float(f[4]),
                                      "stamp_ns": int(f[15]), "keyframe_ids": [int(v) for v in f[17:17 + n]]})
            elif k == "match":
                m["matches"].append({"i": int(f[1]), "j": int(f[2]), "rejected": int(f[9]) if len(f) > 9 else 0})
            elif k == "offrect":
                m["offrects"].append({"min_x_m": float(f[2]), "min_y_m": float(f[3]), "max_x_m": float(f[4]),
                                      "max_y_m": float(f[5])})
            elif k == "keyframe":
                m["keyframes"] += 1
        except (IndexError, ValueError) as e:
            raise ImportError_(f"manifest line {k!r}: {e}") from e
    return m


def revisions(map_dir: Path) -> list[Path]:
    out = []
    for p in map_dir.iterdir() if map_dir.is_dir() else []:
        if re.fullmatch(r"rev-[0-9]{9}", p.name) and p.is_dir():
            out.append(p)
    return sorted(out, reverse=True)


def load_revision(rev: Path) -> tuple[dict, dict[str, Layer]]:
    """(manifest, layers) of one revision directory; ImportError_ (or OSError, ValueError) when it does not check out."""
    man = parse_manifest(rev / "manifest")
    layers: dict[str, Layer] = {}
    cell = man.get("cell_m", 0.05)
    for name, fname, dt in LAYER_FILES:
        p = rev / fname
        if not p.exists():
            if name == "occupancy":
                raise ImportError_("no tiles.rvmap")
            continue
        tiles, cm, _ = read_tiles(p, dt)
        lay = layer_from_tiles(tiles, dt, SPECS[name])
        if lay is not None:
            layers[name] = lay
        cell = cm or cell
    man["cell_m"] = cell
    return man, layers


def load_map(map_dir: Path) -> tuple[dict, dict[str, Layer], str]:
    """(manifest, layers, revision directory name) of the newest revision that checks out."""
    errs = []
    for rev in revisions(map_dir):
        try:
            man, layers = load_revision(rev)
            return man, layers, rev.name
        except (ImportError_, OSError, ValueError) as e:
            errs.append(f"{rev.name}: {e}")
    raise ImportError_("no usable revision" + (": " + "; ".join(errs[:2]) if errs else ""))


def rover_revision(snapshot: dict) -> int | None:
    """The rover's saved revision (its `rev-N` directory) an imported snapshot was taken from; None for any other."""
    if not snapshot.get("imported"):
        return None
    src = snapshot.get("source") or {}
    m = re.fullmatch(r"rev-([0-9]{9})", str(src.get("rover_revision_dir") or ""))
    if m:
        return int(m.group(1))
    return int(src["rover_seq"]) if isinstance(src.get("rover_seq"), int) else None


def revision_snapshots(archive: Archive, robot: str, map_id: str) -> dict[int, int]:
    """The rover's `rev-N` → the archive's snapshot of it (an imported one: the `saved` snapshots from the bus carry the
    grid's revision, not the rover's directory number, and are thinned). The first snapshot of a revision counts."""
    out: dict[int, int] = {}
    for s in archive.snapshots(robot, map_id):
        n = rover_revision(s)
        if n is not None and n not in out:
            out[n] = int(s["seq"])
    return out


def map_time_ns(map_id: str) -> int | None:
    m = MAP_ID_TIME.fullmatch(map_id)
    if not m:
        return None
    import calendar
    y, mo, d, h, mi, s = (int(x) for x in m.groups())
    return calendar.timegm((y, mo, d, h, mi, s)) * 1_000_000_000


def import_map(archive: Archive, map_dir: Path, robot: str = "rover", namespace: str = "imported",
               force: bool = False) -> dict:
    """Import one map directory; returns a summary dict with `status` "imported", "exists" or "skipped"."""
    map_id = map_dir.name
    if not valid_name(map_id):
        return {"map_id": map_id, "status": "skipped", "why": "not a plain map id"}
    if not force and any(m.get("imported") for m in archive.snapshots(robot, map_id)):
        return {"map_id": map_id, "status": "exists"}
    if any(not m.get("imported") for m in archive.snapshots(robot, map_id)):
        # the bus already gave the archive this map, with its runs and name: the rover's copy adds nothing, and
        # importing would overwrite the map's metadata (namespace, name, first seen)
        return {"map_id": map_id, "status": "exists", "why": "the archive already holds it from the bus"}
    try:
        man, layers, rev = load_map(map_dir)
    except ImportError_ as e:
        return {"map_id": map_id, "status": "skipped", "why": str(e)}
    meta, first, poly = imported_meta(map_dir, map_id, man, layers, rev, namespace)
    cell, sts, saved, last, stats = meta["cell_m"], meta["stations"], meta["time_ns"], man.get("last_pose"), meta["stats"]
    home = meta["home"]["began_at_home"]
    seq_next = archive.next_seq(robot, map_id)
    png = render.render_png({**meta, "robot": robot, "map_id": map_id, "seq": seq_next}, layers)
    seq = archive.write_snapshot(robot, map_id, meta, layers, png)
    archive.update_map_meta(robot, map_id, map_name="", namespace=namespace, first_seen_ns=first, began_at_home=home,
                            home_evidence=meta["home"]["evidence"], cell_m=cell, imported=True)
    line = {
        "v": 1, "robot": robot, "namespace": namespace, "map_id": map_id, "map_name": "", "run": None,
        "kind": "imported", "imported": True, "start_ns": first, "start_utc": utc(first), "end_ns": saved,
        "end_utc": utc(saved), "duration_s": round(max(0, saved - first) / 1e9, 1), "end_reason": "IMPORTED",
        "end_text": f"saved by the rover as {rev}; the runs themselves are not in the saved map", "complete": False,
        "joined_late": False, "archive_restarts": 0, "path_m": None, "station_path_m": round(poly, 2),
        "explore_time_s": None, "stations": len(sts), "objects": None,
        "area": {k: stats[k] for k in ("free_m2", "occupied_m2", "known_m2", "unknown_border_m2")},
        "frontiers_left": None, "frontier_cells": stats["frontier_cells"], "director": None, "limits": None,
        "pose_end": ({"x": last[0], "y": last[1], "yaw": last[2], "state": "", "map_revision": man.get("map_revision", 0)}
                     if last else None), "build": None, "lab_session": None, "snapshot": seq,
        "revision": man.get("map_revision", 0), "home": None, "returned_home": False, "began_at_home": home,
    }
    archive.append_run(robot, line)
    return {"map_id": map_id, "status": "imported", "snapshot": seq, "stations": len(sts),
            "known_m2": stats["known_m2"], "revision_dir": rev}


def import_revisions(archive: Archive, map_dir: Path, robot: str = "rover", namespace: str = "imported") -> list[dict]:
    """Every saved revision of one map (`rev-N`), each an `imported` snapshot of its own, for what reads a particular
    revision (the director's staging, robo-control#137); `revision_snapshots` maps `rev-N` to it. A revision the
    archive already holds (`source.rover_revision_dir`) is not written again, one that does not check out is skipped.

    A map the archive lacks is first imported as `import_map` does (its newest revision, the map's metadata and one
    index line). Every other revision adds a snapshot only, marked `revision_only`: no index line (they are saves, not
    runs), no change to the map's metadata, and never the map's newest snapshot (`Archive.latest_seq`) while it has
    any other, whatever its time: the catalog, `latest` and compare see the map as they did before, also when a
    revision is later than the newest snapshot the bus gave (the service missed the run's end). One summary per
    revision: `status` "imported", "exists" or "skipped" (with `why`; a revision that fails never stops the rest), and
    `revision`."""
    map_id = map_dir.name
    if not valid_name(map_id):
        return [{"map_id": map_id, "status": "skipped", "why": "not a plain map id"}]
    out: list[dict] = []
    if not archive.snapshots(robot, map_id):
        first = import_map(archive, map_dir, robot, namespace)
        if first["status"] != "imported":
            return [first]
    have = revision_snapshots(archive, robot, map_id)
    for rev in sorted(revisions(map_dir)):
        n = int(rev.name[4:])
        if n in have:
            out.append({"map_id": map_id, "revision": n, "status": "exists", "snapshot": have[n]})
            continue
        try:
            man, layers = load_revision(rev)
            meta, _, _ = imported_meta(map_dir, map_id, man, layers, rev.name, namespace)
            meta["revision_only"] = True
            png = render.render_png({**meta, "robot": robot, "map_id": map_id, "seq": archive.next_seq(robot, map_id)},
                                    layers)
            seq = archive.write_snapshot(robot, map_id, meta, layers, png)
        except Exception as e:          # one bad revision never stops the rest
            why = str(e) if isinstance(e, ImportError_) else f"{type(e).__name__}: {e}"
            out.append({"map_id": map_id, "revision": n, "status": "skipped", "why": f"{rev.name}: {why}"})
            continue
        have[n] = seq
        out.append({"map_id": map_id, "revision": n, "status": "imported", "snapshot": seq, "stations": len(meta["stations"]),
                    "known_m2": meta["stats"]["known_m2"]})
    return out


def imported_meta(map_dir: Path, map_id: str, man: dict, layers: dict[str, Layer], rev: str,
                  namespace: str) -> tuple[dict, int, float]:
    """(the snapshot metadata of one rover revision, the map's first time, the station-to-station path)."""
    cell = man["cell_m"]
    sts = man["stations"]
    edges = [{"from_id": a["id"], "to_id": b["id"], "kind": "odometry", "sigma_m": 0.0, "relative": {}}
             for a, b in zip(sts, sts[1:])]
    for mt in man["matches"]:
        if not mt["rejected"] and mt["i"] < len(sts) and mt["j"] < len(sts):
            edges.append({"from_id": sts[mt["i"]]["id"], "to_id": sts[mt["j"]]["id"], "kind": "match",
                          "sigma_m": 0.0, "relative": {}})
    saved = man.get("saved_wall_ns") or map_time_ns(map_id) or 0
    began = map_time_ns(map_id) or (sts[0]["stamp_ns"] if sts else saved)
    first = min([began] + [s["stamp_ns"] for s in sts if s["stamp_ns"] > 0])
    home = bool(man["home"]) if "home" in man else None
    last = man.get("last_pose")
    stats = grid.stats(layers, cell)
    poly = sum(((q["x"] - p["x"]) ** 2 + (q["y"] - p["y"]) ** 2) ** 0.5 for p, q in zip(sts, sts[1:]))
    meta = {
        "format": 1, "kind": "imported", "time_ns": saved, "time_utc": utc(saved), "namespace": namespace,
        "map_name": "", "revision": man.get("map_revision", 0), "cell_m": cell, "tile_cells": TILE, "stale": False,
        "imported": True, "run": None, "stats": stats, "stations": sts, "edges": edges,
        "stations_revision": man.get("map_revision", 0), "objects": [], "objects_revision": 0, "labeller": "",
        "off_limits": man["offrects"], "home": {"began_at_home": home, "evidence": "the rover's manifest says so" if home else ""},
        "pose": {"x": last[0], "y": last[1], "yaw": last[2], "state": "", "map_id": map_id,
                 "map_revision": man.get("map_revision", 0)} if last else None,
        "build": {}, "lab_session": "", "frontiers_left": None,
        "source": {"rover_revision_dir": rev, "rover_seq": man.get("seq"), "clean": bool(man.get("clean")),
                   "keyframes": man["keyframes"], "boot_id": man.get("boot_id", ""), "from": str(map_dir)},
    }
    return meta, first, poly


def import_dir(archive: Archive, root: Path, robot: str = "rover", force: bool = False,
               all_revisions: bool = False) -> list[dict]:
    """Every map directory directly under `root` (one that holds a `rev-*` directory); `root` itself if it is one.
    `all_revisions`: every saved revision of each map, one summary per revision (`import_revisions`, which reports a
    revision that fails and goes on); `force` does not apply to it."""
    root = Path(root).expanduser()
    dirs = [root] if revisions(root) else sorted(p for p in root.iterdir() if p.is_dir())
    out = []
    for d in dirs:
        if not revisions(d):
            out.append({"map_id": d.name, "status": "skipped", "why": "no rev-* directory (not a saved map)"})
            continue
        try:
            res = import_revisions(archive, d, robot) if all_revisions else [import_map(archive, d, robot, force=force)]
        except Exception as e:          # one bad map never stops the rest
            res = [{"map_id": d.name, "status": "skipped", "why": f"{type(e).__name__}: {e}"}]
        for r in res:
            log(f"import {d.name}" + (f" rev-{r['revision']:09d}" if "revision" in r else "") + f": {r['status']}" +
                (f" ({r.get('why')})" if r.get("why") else ""))
        out.extend(res)
    return out
