"""tools/labeller_replay.py reads a map from the lab server (the map archive's `Keyframe` messages and snapshot, the
keyframe mirror's pictures) as it reads the rover's own map store (robo-control#137): the same keyframes, the same grid,
the same labels. No model and no picture of a camera: the pictures are flat grey JPEGs made here, the model a stub."""
import importlib.util
import io
import json
import math
import struct
import sys
import zlib
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

import robo_v1_pb2 as pb
from robo.keyframes.store import Store
from robo.labeller import ollama
from robo.maps import importer
from robo.maps.archiver import keyframe_line
from robo.maps.grid import Layer
from robo.maps.store import Archive

ROOT = Path(__file__).resolve().parent.parent
spec = importlib.util.spec_from_file_location("labeller_replay", ROOT / "tools" / "labeller_replay.py")
lr = importlib.util.module_from_spec(spec)
sys.modules["labeller_replay"] = lr
spec.loader.exec_module(lr)

pytestmark = pytest.mark.timeout(120)

MAP = "map-20261215-010000"
CELL = 0.05
SIDE = 64
KF_FMT = "<IIddddqqIIiiI"


def grey_jpeg(level: int) -> bytes:
    buf = io.BytesIO()
    Image.new("RGB", (648, 486), (level, level, level)).save(buf, "JPEG")
    return buf.getvalue()


def occupancy() -> dict[tuple[int, int], np.ndarray]:
    """Two tiles: free floor with a wall along y = 1.5 m and a block at (1.0, 0.8) m (int8 log-odds, scale 0.1)."""
    out = {}
    for tx in (0, 1):
        a = np.full((SIDE, SIDE), -20, np.int8)
        a[30, :] = 40                                  # cy 30: y in [1.5, 1.55)
        if tx == 0:
            a[16:18, 20:22] = 30                      # cx 20..21, cy 16..17
        out[(tx, 0)] = a
    return out


def rover_map_store(root: Path, keyframes: list[dict]) -> Path:
    """A map as the rover saves it (the part labeller_replay reads): rev-N/tiles.rvmap, objects/kf-N.rvkf and .jpg."""
    d = root / MAP
    rev = d / "rev-000003"
    rev.mkdir(parents=True)
    tiles = occupancy()
    out = bytearray(importer.MAGIC + struct.pack("<IfIIQ", 1, CELL, SIDE, len(tiles), 3))
    for (tx, ty), a in sorted(tiles.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        rec = struct.pack("<iiQ", tx, ty, 3) + a.tobytes()
        out += rec + struct.pack("<I", zlib.crc32(rec))
    out += importer.END_MAGIC + struct.pack("<I", zlib.crc32(bytes(out[:32])))
    (rev / "tiles.rvmap").write_bytes(bytes(out))
    (d / "objects").mkdir()
    for k in keyframes:
        body = b"RVKFR\0\0\1" + struct.pack(KF_FMT, k["id"], k["station"], k["pan_deg"], k["x"], k["y"], k["yaw"],
                                            k["wall_ns"], 0, len(k["jpeg"]), zlib.crc32(k["jpeg"]), 648, 486, 0)
        (d / "objects" / f"kf-{k['id']:06d}.rvkf").write_bytes(body + struct.pack("<I", zlib.crc32(body)))
        (d / "objects" / f"kf-{k['id']:06d}.jpg").write_bytes(k["jpeg"])
    return d


def lab_server(root: Path, keyframes: list[dict], skip_picture: int | None = None) -> tuple[Path, Path]:
    """The same map as the lab server keeps it: the archive's keyframe lines and a `saved` snapshot of the grid, and
    the mirror's pictures."""
    arch = Archive(root / "map-archive")
    grid = np.zeros((SIDE, 2 * SIDE), np.int8)
    for (tx, _), a in occupancy().items():
        grid[:, tx * SIDE:(tx + 1) * SIDE] = a
    spec_ = {"type": "int8", "scale": 0.1, "offset": 0.0, "unit": "logodds", "unknown_raw": 0}
    arch.write_snapshot("rover", MAP, {"kind": "interval", "time_ns": 1, "cell_m": CELL},
                        {"occupancy": Layer(np.zeros((2, 2), np.int8), 0, 0, spec_)})          # older and not saved
    arch.write_snapshot("rover", MAP, {"kind": "saved", "time_ns": 2, "cell_m": CELL, "saved": {"revision": 3}},
                        {"occupancy": Layer(grid, 0, 0, spec_)})
    arch.write_snapshot("rover", MAP, {"kind": "interval", "time_ns": 3, "cell_m": CELL},
                        {"occupancy": Layer(np.zeros((2, 2), np.int8), 0, 0, spec_)})          # newer, but not saved
    arch.update_map_meta("rover", MAP, saved_revision=3)
    mirror = Store(root / "keyframe-mirror", root / "no-pulled-maps")
    lines = []
    for k in keyframes:
        kf = pb.Keyframe(map_id=MAP, id=k["id"], station_id=k["station"], pan_rad=math.radians(k["pan_deg"]),
                         capture_ns=k["wall_ns"], capture_clock=pb.TIME_BASE_UTC, image_url=f"http://rover.local:8081/keyframes/{k['id']}.jpg", map_revision=40 + k["id"])
        kf.pose.x_m, kf.pose.y_m, kf.pose.yaw_rad = k["x"], k["y"], k["yaw"]
        for a, v in lr.CAMERA.items():
            setattr(kf.camera, a, v)
        lines.append(keyframe_line(kf, 1000 + k["id"]))
        if k["id"] != skip_picture:
            assert mirror.put("rover", MAP, k["id"], k["jpeg"])
    arch.append_keyframes("rover", MAP, lines)
    return arch.root, mirror.store


@pytest.fixture
def keyframes():
    return [dict(id=i, station=(i + 1) // 2, pan_deg=(-30.0, 30.0)[i % 2], x=0.25 * i, y=0.5, yaw=0.1 * i,
                 wall_ns=1_796_950_000_000_000_000 + i * 10**9, jpeg=grey_jpeg(60 + 10 * i)) for i in range(1, 9)]


def comparable(src) -> list:
    out = []
    for kf, data in src.keyframes:
        out.append((kf.map_id, kf.id, kf.station_id, round(kf.pan_rad, 9), round(kf.pose.x_m, 6), round(kf.pose.y_m, 6),
                    round(kf.pose.yaw_rad, 6), kf.capture_ns, kf.map_revision, kf.image_url,
                    tuple(round(getattr(kf.camera, a), 4) for a in lr.CAMERA), data))
    return out


def test_the_lab_server_gives_the_same_keyframes_and_grid_as_the_rovers_map_store(tmp_path, keyframes):
    rover = lr.from_rover_map(rover_map_store(tmp_path / "maps", keyframes))
    archive, mirror = lab_server(tmp_path, keyframes)
    lab = lr.from_archive(MAP, archive, mirror, tmp_path / "no-pulled-maps")
    assert lab.map_id == rover.map_id == MAP and lab.missing == 0 and len(lab.keyframes) == len(keyframes)
    assert comparable(lab) == comparable(rover)
    assert lab.origin == f"rover/{MAP}@2"                         # the saved snapshot, not the newer interval one
    for x, y in [(1.02, 0.82), (0.5, 1.52), (4.0, 1.52), (2.0, 0.3), (5.0, 2.0), (-1.0, 0.5)]:
        assert lab.grid.at(x, y) == rover.grid.at(x, y), (x, y)
    assert lab.grid.at(1.02, 0.82) == 30 and lab.grid.at(-1.0, 0.5) is None
    assert lr.from_archive(f"{MAP}@1", archive, mirror, tmp_path / "x").grid.at(1.02, 0.82) is None   # MAP@N: that one


def test_a_keyframe_without_its_picture_is_left_out_and_counted(tmp_path, keyframes):
    archive, mirror = lab_server(tmp_path, keyframes, skip_picture=4)
    lab = lr.from_archive(MAP[:12], archive, mirror, tmp_path / "no-pulled-maps")       # a unique prefix will do
    assert lab.missing == 1 and [kf.id for kf, _ in lab.keyframes] == [1, 2, 3, 5, 6, 7, 8]
    pulled = tmp_path / "pulled" / MAP / "objects"                 # the pulled maps are the mirror's second place
    pulled.mkdir(parents=True)
    (pulled / "kf-000004.jpg").write_bytes(keyframes[3]["jpeg"])
    lab = lr.from_archive(MAP, archive, mirror, tmp_path / "pulled")
    assert lab.missing == 0 and len(lab.keyframes) == 8
    with pytest.raises(LookupError):
        lr.from_archive("no-such-map", archive, mirror, tmp_path / "pulled")


class StubModel:
    """Answers every frame with the same two boxes; nothing leaves the process."""
    model, host, num_ctx, seed, num_predict = "stub", "none", 8192, 0, 100

    def __init__(self):
        self.asked = self.hits = 0
        self.model_seconds = []

    def ask(self, jpeg, w, h):
        self.asked += 1
        reply = {"objects": [{"label": "cardboard box", "box": [380, 420, 620, 760]},
                             {"label": "office chair", "box": [40, 300, 260, 800]}]}
        return ollama.Answer(json.dumps(reply), "stop", 0.1, 20, 20, 0.0)

    def unload(self):
        pass


def test_a_replay_from_the_lab_server_labels_as_one_from_the_rovers_map_store(tmp_path, keyframes):
    rover = lr.from_rover_map(rover_map_store(tmp_path / "maps", keyframes))
    archive, mirror = lab_server(tmp_path, keyframes)
    lab = lr.from_archive(MAP, archive, mirror, tmp_path / "no-pulled-maps")
    a = lr.replay(rover, "old", StubModel(), tmp_path / "out-rover", 0)
    b = lr.replay(lab, "old", StubModel(), tmp_path / "out-lab", 0)
    assert a["keyframes"] == b["keyframes"] == 8 and a["published"] >= 1
    keep = ("published", "per_name", "on_free", "driven_over", "on_occupied", "objects")
    assert {k: a[k] for k in keep} == {k: b[k] for k in keep}
    assert json.loads((tmp_path / "out-lab" / MAP / "old.json").read_text())["source"] == f"rover/{MAP}@2"


def test_the_command_line_takes_a_map_of_the_archive(tmp_path, keyframes, monkeypatch, capsys):
    archive, mirror = lab_server(tmp_path, keyframes)
    monkeypatch.setattr(lr, "CachedModel", lambda *a, **k: StubModel())
    rc = lr.main(["--archive-map", f"rover/{MAP}", "--archive", str(archive), "--mirror", str(mirror),
                  "--pulled", str(tmp_path / "none"), "--rules", "old", "--out", str(tmp_path / "out")])
    assert rc == 0 and f"{MAP} old: 8 keyframes (0 without a picture)" in capsys.readouterr().out
    with pytest.raises(SystemExit):
        lr.main(["--rules", "old"])                               # no map named


def test_the_archive_is_the_default_and_a_copy_of_the_rovers_map_store_says_so(tmp_path, keyframes, monkeypatch, capsys):
    """robo-control#137: a map named alone is the lab's (the archive and the mirror); the pulled maps are read only when
    named (--pulled, --map), and the output says what came from a copy of the rover's map store."""
    archive, mirror = lab_server(tmp_path, keyframes, skip_picture=4)
    pulled = tmp_path / "pulled" / MAP / "objects"
    pulled.mkdir(parents=True)
    (pulled / "kf-000004.jpg").write_bytes(keyframes[3]["jpeg"])
    monkeypatch.setattr(lr, "CachedModel", lambda *a, **k: StubModel())
    monkeypatch.setenv("ROBO_KEYFRAME_MAPS", str(tmp_path / "pulled"))     # the service's setting is not a default here
    common = ["--archive", str(archive), "--mirror", str(mirror), "--rules", "old"]
    assert lr.main([MAP, *common, "--out", str(tmp_path / "a")]) == 0
    out = capsys.readouterr().out
    assert f"{MAP} old: 7 keyframes (1 without a picture)" in out and "copy of the rover's map store" not in out
    assert lr.main([MAP, *common, "--pulled", str(tmp_path / "pulled"), "--out", str(tmp_path / "b")]) == 0
    out = capsys.readouterr().out
    assert f"{MAP} old: 8 keyframes (0 without a picture)" in out
    assert f"{MAP}: 1 of its 8 pictures from the pulled maps in {tmp_path / 'pulled'}" in out and "rover-bot#163" in out
    assert lr.from_archive(MAP, archive, mirror).pulled == 0
    rover = rover_map_store(tmp_path / "maps", keyframes)
    assert lr.main(["--map", str(rover), "--rules", "old", "--out", str(tmp_path / "c")]) == 0
    out = capsys.readouterr().out
    assert f"{MAP}: from {rover}, a copy of the rover's map store (pull-maps), not the lab's map archive" in out
