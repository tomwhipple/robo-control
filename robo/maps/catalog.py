"""What the archive holds, as rows: one summary per map and the tables `python -m robo.maps` prints."""
from __future__ import annotations

import collections
import time

from robo.maps.store import Archive


def map_summaries(archive: Archive, robot: str | None = None) -> list[dict]:
    """One row per (robot, map): oldest first. `runs` counts runs the archive saw (an imported map has none)."""
    out = []
    for rid, map_id in archive.all_maps():
        if robot and rid != robot:
            continue
        snaps = archive.snapshots(rid, map_id)
        runs = archive.runs(rid, map_id)
        mm = archive.map_meta(rid, map_id)
        real = [r for r in runs if not r.get("imported")]
        newest = archive.latest_seq(rid, map_id)
        last = next((s for s in snaps if s["seq"] == newest), snaps[-1] if snaps else {})
        first_ns = mm.get("first_seen_ns") or (min([r["start_ns"] for r in runs] + [s.get("time_ns", 0) for s in snaps])
                                              if (runs or snaps) else 0)
        st = last.get("stats") or {}
        paths = [r["path_m"] for r in real if r.get("path_m") is not None]
        out.append({
            "robot": rid, "map_id": map_id, "map_name": mm.get("map_name") or last.get("map_name") or "",
            "first_ns": first_ns, "date": time.strftime("%Y-%m-%d", time.gmtime(first_ns / 1e9)) if first_ns else "",
            "time": time.strftime("%H:%M", time.gmtime(first_ns / 1e9)) if first_ns else "",
            "runs": len(real), "path_m": round(sum(paths), 1) if paths else None,
            "station_path_m": next((r["station_path_m"] for r in runs if r.get("station_path_m") is not None), None),
            "known_m2": st.get("known_m2"), "free_m2": st.get("free_m2"), "occupied_m2": st.get("occupied_m2"),
            "objects": len(last.get("objects", [])) if last else 0, "stations": len(last.get("stations", [])) if last else 0,
            "end_reasons": dict(collections.Counter(r.get("end_reason", "") for r in real)),
            "snapshots": len(snaps), "last_snapshot": last.get("seq"), "last_snapshot_utc": last.get("time_utc"),
            "imported": bool(mm.get("imported")), "began_at_home": mm.get("began_at_home"),
            "lab_sessions": sorted({s for r in real for s in (r.get("lab_session") or {}).get("ids", [])}),
        })
    out.sort(key=lambda r: (r["first_ns"], r["robot"], r["map_id"]))
    return out


def _fmt(v, nd=1, blank="-") -> str:
    return blank if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def table(rows: list[list[str]], head: list[str]) -> str:
    cols = list(zip(head, *rows)) if rows else [(h,) for h in head]
    widths = [max(len(str(c)) for c in col) for col in cols]
    fmt = lambda r: "  ".join(str(c).ljust(w) for c, w in zip(r, widths)).rstrip()
    return "\n".join([fmt(head)] + [fmt(r) for r in rows])


def format_list(summaries: list[dict]) -> str:
    rows = []
    for s in summaries:
        reasons = ",".join(f"{k.lower()}{'x' + str(v) if v > 1 else ''}" for k, v in sorted(s["end_reasons"].items())) or "-"
        path = _fmt(s["path_m"]) if s["path_m"] is not None else (f"~{s['station_path_m']:.1f}" if s["station_path_m"] else "-")
        rows.append([s["date"], s["time"], s["robot"], s["map_id"] + (f" ({s['map_name']})" if s["map_name"] else ""),
                     "imported" if s["imported"] and not s["runs"] else "bus", s["runs"], path, _fmt(s["known_m2"]),
                     s["objects"], reasons])
    return table(rows, ["date(UTC)", "time", "robot", "map", "from", "runs", "path m", "area m2", "objects", "end reasons"])


def format_show(archive: Archive, robot: str, map_id: str) -> str:
    mm = archive.map_meta(robot, map_id)
    snaps = archive.snapshots(robot, map_id)
    runs = archive.runs(robot, map_id)
    lines = [f"{robot}/{map_id}" + (f"  name: {mm['map_name']}" if mm.get("map_name") else ""),
             f"  began at home: {mm.get('began_at_home')}" + (f" ({mm['home_evidence']})" if mm.get("home_evidence") else ""),
             f"  imported: {bool(mm.get('imported'))}   namespace: {mm.get('namespace', '')}", "", "snapshots:"]
    lines.append(table([[s["seq"], s["kind"], s["time_utc"][:19] + "Z", s["revision"], _fmt((s.get("stats") or {}).get("known_m2")),
                         len(s.get("stations", [])), len(s.get("objects", [])), "yes" if s.get("png") else "-",
                         "stale" if s.get("stale") else "", s.get("run") or "-"] for s in snaps],
                       ["#", "kind", "time (UTC)", "revision", "area m2", "stations", "objects", "png", "", "run"]))
    lines += ["", "runs:"]
    rows = []
    for r in runs:
        d = r.get("director") or {}
        ls = r.get("lab_session") or {}
        rows.append([r.get("run") or "-", r["start_utc"][:19] + "Z", _fmt(r.get("duration_s")), r["end_reason"].lower() +
                     ("" if r.get("complete", True) else "*"), _fmt(r.get("path_m")), _fmt((r.get("area") or {}).get("known_m2")),
                     r.get("stations"), r.get("frontiers_left") if r.get("frontiers_left") is not None else "-",
                     d.get("mode", "-"), (d.get("goal") or "")[:40], ls.get("id", "") or "-", r.get("snapshot") or "-"])
    lines.append(table(rows, ["run", "start (UTC)", "s", "end", "path m", "area m2", "stations", "frontiers", "director",
                              "goal", "lab session", "snap"]))
    return "\n".join(lines)
