"""The staging's stand-in for the rover's explorer (robo/testing/director_stage.py), on a small saved map written here in the
rover's map-store format (rover-bot pi/slam/map_store.hpp, map_dir.hpp): the file reads, the frontiers are where the floor meets
the unknown, the way is longer round an obstacle, a walled-off frontier is not reachable."""
import json
import struct
import zlib

import numpy as np
import pytest

from robo.director import brief, render
from robo.maps import importer
from robo.maps.grid import Layer
from robo.maps.store import Archive
from robo.testing import director_stage as stage


def write_map(root, cells: np.ndarray, rev=7, pose=(0.5, 0.5, 0.0)):
    """One tile (tx 0, ty 0) of `cells` [row = cell y, col = cell x], and a manifest with two stations."""
    d = root / "map-test" / f"rev-{rev:09d}"
    d.mkdir(parents=True)
    rec = struct.pack("<iiQ", 0, 0, rev) + cells.astype(np.int8).tobytes() + b"\0\0\0\0"
    (d / "tiles.rvmap").write_bytes(stage.HEADER.pack(b"RVMAP\0\0\1", 1, 0.05, 64, 1, rev) + rec + b"RVEND\0\0\0" + b"\0" * 4)
    (d / "manifest").write_text("rovermap 1\nmap_id map-test\ncell_m 0.05\n"
                                f"last_pose {pose[0]} {pose[1]} {pose[2]}\n"
                                "station 0 0.5 0.5 0.0 " + "0 " * 9 + "0 0 0\nstation 1 0.6 0.5 0.0 " + "0 " * 9 + "0 0 0\nend\n")


def room() -> np.ndarray:
    a = np.zeros((64, 64), dtype=np.int8)
    a[2:62, 2:40] = -20                       # free floor, x 0.1..2.0 m, y 0.1..3.1 m; the rest unknown
    a[2, 2:40] = a[61, 2:40] = 40             # walls along y
    a[2:62, 2] = 40                           # and at x = 0.1 m
    return a


def test_the_saved_map_reads_and_its_frontier_is_where_the_floor_meets_the_unknown(tmp_path):
    write_map(tmp_path, room())
    m = stage.load("map-test", 7, tmp_path)
    assert m.cell_m == np.float32(0.05) and m.occ.shape == (64, 64) and [s[0] for s in m.stations] == [0, 1]
    assert m.last_pose == (0.5, 0.5, 0.0)
    sc = stage.scenario("map-test", 7, root=tmp_path)
    c = sc.msg.candidates
    assert len(c) == 1 and c[0].reachable and c[0].own_choice and sc.nearest == 1
    assert abs(c[0].x_m - 1.975) < 0.15 and 0.2 < c[0].y_m < 3.0, "on the edge of the known floor, x = 2.0 m"
    assert c[0].size_m > 2.0 and c[0].path_m > 0.5
    assert sc.msg.limits.director == stage.pb.DIRECTOR_EXTERNAL and sc.msg.pose.x_m == 0.5
    assert [x.id for x in brief.offered(sc.msg)] == [1]


def test_a_frontier_behind_a_wall_is_not_reachable_and_one_round_an_obstacle_has_the_longer_way(tmp_path):
    a = room()
    a[2:41, 20] = 40                          # a wall across the room (cell x 20), with a gap at the far end (y > 2.0 m)
    a[10:50, 45:60] = -20                    # floor seen on the far side, walled off from the rover: a frontier it cannot reach
    a[10:50, 44] = 40
    write_map(tmp_path, a, pose=(0.3, 0.5, 0.0))
    fr = stage.frontiers(stage.load("map-test", 7, tmp_path))
    assert any(not f.reachable and f.path_m == 0.0 for f in fr), fr
    reach = [f for f in fr if f.reachable]
    assert reach and all(f.path_m > 1.0 for f in reach), "past the wall: round its gap, further than the straight line"


# ------------------------------------------------------------------------------- the lab's map archive (robo-control#137)
def store_bytes(tiles: dict, rev: int) -> bytes:
    """A map store file the importer accepts (CRC-checked records, end mark)."""
    out = bytearray(importer.MAGIC + struct.pack("<IfIIQ", 1, 0.05, 64, len(tiles), rev))
    for (tx, ty), a in sorted(tiles.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        rec = struct.pack("<iiQ", tx, ty, rev) + a.astype(np.int8).tobytes()
        out += rec + struct.pack("<I", zlib.crc32(rec))
    out += importer.END_MAGIC + struct.pack("<I", zlib.crc32(bytes(out[:32])))
    return bytes(out)


def write_revision(root, map_id: str, rev: int, tiles: dict, pose, stations) -> None:
    d = root / map_id / f"rev-{rev:09d}"
    d.mkdir(parents=True)
    (d / "tiles.rvmap").write_bytes(store_bytes(tiles, rev))
    lines = ["rovermap 1", f"map_id {map_id}", f"seq {rev}", f"map_revision {100 * rev}",
             f"saved_wall_ns {1796860000000000000 + rev * 30_000_000_000}", "clean 1", "boot_id b", "cell_m 0.05",
             f"tiles {len(tiles)}", f"last_pose {pose[0]} {pose[1]} {pose[2]}", "home 1"]
    lines += [f"station {i} {x} {y} 0.25 " + "0 " * 9 + f"0 {1796860000000000000 + i} 0" for i, (x, y) in enumerate(stations)]
    body = ("\n".join(lines + ["end"]) + "\n").encode()
    (d / "manifest").write_bytes(body + f"crc32 {zlib.crc32(body):08x}\n".encode())


def three_revisions(root, map_id="map-20261209-204438") -> list[int]:
    """Three saves of one map as the rover makes them: the room grows, the rover moves on; a second, empty tile next
    to the room (the rover's file has it; the archive cuts it off)."""
    a = room()
    for rev, (wall_x, pose) in zip((34, 35, 36), ((20, (0.4, 0.5, 0.0)), (30, (0.9, 1.0, 1.0)), (40, (1.5, 2.0, -0.5)))):
        b = a.copy()
        b[2:62, wall_x:] = 0                   # the floor beyond is not seen yet
        b[20:30, wall_x - 6] = 40              # a box on the floor
        write_revision(root, map_id, rev, {(0, 0): b, (1, 0): np.zeros((64, 64), np.int8)}, pose,
                       [(0.3, 0.3), (0.5, 0.6), pose[:2]])
    return [34, 35, 36]


def test_every_revision_is_imported_into_the_archive_and_the_staging_reads_it_there_as_from_the_rovers_copy(tmp_path, capsys):
    pulled, arch_dir = tmp_path / "maps", tmp_path / "archive"
    revs = three_revisions(pulled)
    mid = "map-20261209-204438"
    before = {p: p.stat().st_mtime_ns for p in pulled.rglob("*")}
    arch = Archive(arch_dir)
    res = importer.import_revisions(arch, pulled / mid)
    assert [(r["revision"], r["status"]) for r in res] == [(34, "imported"), (35, "imported"), (36, "exists")], res
    have = importer.revision_snapshots(arch, "rover", mid)
    assert sorted(have) == revs and have[36] == 1, "the newest is imported first, as `import` does, then the rest"
    assert arch.latest_seq("rover", mid) == have[36], "the older revisions do not become the map's newest snapshot"
    assert len(arch.runs("rover", mid)) == 1, "one index line for the map; the older saves are not runs"
    assert all(arch.snapshot_meta("rover", mid, s)["kind"] == "imported" for s in have.values())
    assert {p: p.stat().st_mtime_ns for p in pulled.rglob("*")} == before, "the rover's copy is only read"
    assert [r["status"] for r in importer.import_revisions(arch, pulled / mid)] == ["exists"] * 3
    for rev in revs:
        a, p = stage.load(mid, rev, archive=arch_dir), stage.load_pulled(mid, rev, pulled)
        assert (a.source, a.origin) == (stage.SOURCE_ARCHIVE, f"rover/{mid}@{have[rev]}") and p.source == stage.SOURCE_PULLED
        # the same tiles but the empty one (nothing known in it: the archive keeps known cells), so the same frontiers
        assert p.occ.shape == (64, 128) and not p.occ[:, 64:].any()
        assert np.array_equal(a.occ, p.occ[:, :64]) and (a.x0, a.y0, a.cell_m) == (p.x0, p.y0, p.cell_m), rev
        assert a.stations == p.stations and a.last_pose == p.last_pose
        assert stage.frontiers(a) == stage.frontiers(p)
        sa, sp = stage.scenario(mid, rev, archive=arch_dir), stage.scenario(mid, rev, root=pulled)
        assert sa.msg == sp.msg and sa.trail == sp.trail and sa.nearest == sp.nearest
    err = capsys.readouterr().err
    assert "a copy of the rover's map store (pull-maps) named" in err, "a copy named says so"
    assert "not in the lab's map archive" not in err


def test_a_revision_the_archive_lacks_is_read_from_the_pulled_maps_and_says_so(tmp_path, capsys, monkeypatch):
    pulled, arch_dir = tmp_path / "maps", tmp_path / "archive"
    three_revisions(pulled)
    mid = "map-20261209-204438"
    importer.import_map(Archive(arch_dir), pulled / mid)             # the newest revision only, as `import` does
    monkeypatch.setattr(stage, "MAPS", pulled)
    monkeypatch.setattr(stage, "_said", set())
    assert stage.load(mid, 36, archive=arch_dir).source == stage.SOURCE_ARCHIVE
    assert capsys.readouterr().err == "", "the archive's own revision says nothing"
    m = stage.load(mid, 34, archive=arch_dir)
    assert (m.source, m.origin) == (stage.SOURCE_PULLED, str(pulled / mid / "rev-000000034"))
    err = capsys.readouterr().err
    assert f"{mid} rev-34: not in the lab's map archive ({arch_dir})" in err and "rover-bot#163" in err
    assert f"import {pulled / mid} --revisions" in err, "it says how to put the revision there"
    stage.load(mid, 34, archive=arch_dir)
    assert capsys.readouterr().err == "", "said once"
    stage.load(mid, 35, archive=arch_dir)
    err = capsys.readouterr().err
    assert f"{mid} rev-35: not in the lab's map archive" in err and "--revisions" not in err, "the hint once per map"
    assert stage.saved_revisions(mid, archive=arch_dir) == [34, 35, 36]
    assert stage.archive_revisions(mid, arch_dir) == [36]
    scs = [stage.scenario(mid, r, archive=arch_dir) for r in (34, 35, 36)]
    assert stage.sources(scs) == {stage.SOURCE_PULLED: [f"{mid}/rev-34", f"{mid}/rev-35"],
                                  stage.SOURCE_ARCHIVE: [f"{mid}/rev-36"]}


def test_a_snapshot_the_archive_lists_but_cannot_read_falls_back_to_the_pulled_maps_and_says_so(tmp_path, capsys,
                                                                                                 monkeypatch):
    pulled, arch_dir = tmp_path / "maps", tmp_path / "archive"
    three_revisions(pulled)
    mid = "map-20261209-204438"
    arch = Archive(arch_dir)
    have = {r["revision"]: r["snapshot"] for r in importer.import_revisions(arch, pulled / mid)}
    monkeypatch.setattr(stage, "MAPS", pulled)
    monkeypatch.setattr(stage, "_said", set())
    arch.snap_path("rover", mid, have[34], "npz").write_bytes(b"not a zip")        # cells damaged
    arch.snap_path("rover", mid, have[35], "npz").unlink()                         # cells gone
    meta = arch.snapshot_meta("rover", mid, have[36])
    del meta["cell_m"]                                                             # metadata short of a field
    arch.snap_path("rover", mid, have[36], "json").write_text(json.dumps(meta))
    for rev, err in ((34, "ValueError"), (35, "FileNotFoundError"), (36, "KeyError")):
        m = stage.load(mid, rev, archive=arch_dir)
        assert m.source == stage.SOURCE_PULLED and m.origin.endswith(f"rev-{rev:09d}")
        said = capsys.readouterr().err
        assert f"{mid} rev-{rev}: the lab's map archive has it (rover/{mid}@{have[rev]}) but it cannot be read ({err}" in said
        assert "rover-bot#163" in said
        assert stage.load_archive(mid, rev, arch_dir) is None


def test_revisions_of_a_map_the_bus_gave_the_archive_add_snapshots_and_change_nothing_else(tmp_path):
    pulled, arch = tmp_path / "maps", Archive(tmp_path / "archive")
    three_revisions(pulled)
    mid = "map-20261209-204438"
    lay = {"occupancy": Layer(room(), 0, 0, dict(importer.SPECS["occupancy"]))}
    arch.write_snapshot("rover", mid, {"kind": "run_end", "time_ns": 1796870000000000000, "imported": False}, lay)
    arch.update_map_meta("rover", mid, map_name="lab", namespace="robo")
    meta = arch.map_meta("rover", mid)
    res = importer.import_dir(arch, pulled, all_revisions=True)
    assert [(r["revision"], r["status"]) for r in res] == [(34, "imported"), (35, "imported"), (36, "imported")]
    assert arch.map_meta("rover", mid) == meta and arch.runs("rover") == []
    assert arch.latest_seq("rover", mid) == 1, "the bus's snapshot, later than the saves, stays the newest"
    assert importer.revision_snapshots(arch, "rover", mid) == {34: 2, 35: 3, 36: 4}
    assert importer.import_map(arch, pulled / mid)["status"] == "exists"


@pytest.mark.skipif(not all((stage.MAPS / mid).is_dir() for mid, _ in stage.STAGED), reason="no pulled maps of 12-09/12-10 here")
def test_the_staged_decisions_from_the_archive_are_the_ones_from_the_rovers_copy(tmp_path):
    """The real maps of 2026-12-09/-10, every revision imported into a scratch archive (the pulled maps are only read):
    the 22 staged decisions, their pictures included, are the same as from the pulled copy."""
    arch = Archive(tmp_path / "archive")
    for mid, revs in stage.STAGED:
        res = importer.import_revisions(arch, stage.MAPS / mid)
        assert set(revs) <= {r["revision"] for r in res if r["status"] in ("imported", "exists")}, res
    a, p = stage.all_scenarios(archive=tmp_path / "archive"), stage.all_scenarios(root=stage.MAPS)
    assert len(a) == len(p) == 22 and list(stage.sources(a)) == [stage.SOURCE_ARCHIVE]
    for x, y in zip(a, p):
        assert (x.name, x.msg, x.trail, x.nearest) == (y.name, y.msg, y.trail, y.nearest), x.name
        pic = [render.render_png((s.saved.occ, s.saved.x0, s.saved.y0), s.saved.cell_m, s.msg.pose, s.msg.candidates,
                                 s.trail, s.objects) for s in (x, y)]
        assert pic[0] == pic[1], x.name
