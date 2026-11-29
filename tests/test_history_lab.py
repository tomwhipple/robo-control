"""History shows the lab tag service's poses and sightings (docs/lab-tags.md), read back from the converted .rrd."""
import math
import os
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
import pytest

import robo_v1_pb2 as pb
from robo.logger import reader
from robo.logger import to_rerun as tr
from robo.logger.synth import LAB_AMBIGUOUS, LAB_CAMERA_AT, T0_NS, lab_messages, write_demo_session

pytestmark = pytest.mark.timeout(120)
REPO = Path(__file__).resolve().parents[1]
SECONDS = 24.0  # long enough that a path piece fills after the not-located gap


def _convert(session: Path, out: Path) -> Path:
    env = {**os.environ, "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
    r = subprocess.run([sys.executable, "-m", "robo.logger.to_rerun", "--session", str(session), "--save", str(out)],
                       capture_output=True, text=True, env=env, cwd=REPO, timeout=100)
    assert r.returncode == 0, r.stderr
    return out


def _rows(rrd: Path) -> dict[str, list[dict]]:
    """Entity path -> its rows (static first, then by source_time), as Rerun's own reader gives them."""
    from rerun.chunk import RrdReader
    out: dict[str, list[dict]] = defaultdict(list)
    for c in RrdReader(rrd).stream().to_chunks():
        d = c.to_record_batch().to_pydict()
        for i in range(c.num_rows):
            row = {k: v[i] for k, v in d.items()}
            row["static"] = c.is_static
            out[c.entity_path].append(row)
    for rows in out.values():
        rows.sort(key=lambda r: (not r["static"], r.get("source_time") or 0))
    return out


def _ns(row: dict) -> int:
    return int(np.datetime64(row["source_time"], "ns").astype(np.int64))


@pytest.fixture(scope="module")
def converted(tmp_path_factory):
    d = tmp_path_factory.mktemp("lab")
    lab = write_demo_session(d / "lab", robot="rover", seconds=SECONDS, lab=True)
    plain = write_demo_session(d / "plain", robot="rover", seconds=6)
    return (lab, _rows(_convert(lab, d / "lab.rrd")), plain, _rows(_convert(plain, d / "plain.rrd")))


def _expected():
    msgs = lab_messages("rover", T0_NS + 100_000_000, SECONDS)
    poses = [(m, t) for _, m, t in msgs if isinstance(m, pb.LabPose)]
    tags = [(m, t) for _, m, t in msgs if isinstance(m, pb.LabTags)]
    return poses, tags


def _data(rows):
    return [r for r in rows if not r["static"]]


def test_lab_frame_shows_path_position_heading_tag_and_camera(converted):
    _, rows, _, _ = converted
    poses, _ = _expected()
    assert len(poses) > 30

    # the path so far: its pieces, each at its latest. A full piece's successor starts at its last pose, so the
    # line runs on; after a dropout (no pose for over PATH_BREAK_NS) the next piece starts at the next pose
    pieces = sorted((int(p.rsplit("/", 1)[1]), p) for p in rows if p.startswith("/lab/robots/rover/path/"))
    strips = [_data(rows[p])[-1]["LineStrips3D:strips"][0] for _, p in pieces]
    path: list = []
    for strip in strips:
        joins = bool(path) and np.allclose(strip[0], path[-1])
        path += strip[1:] if joins else strip
    expected = [(m.x_m, m.y_m, 0.0) for m, _ in poses]
    assert len(path) == len(expected) and np.allclose(path, expected, atol=1e-6)  # every pose, each once
    gaps = [i for i in range(1, len(poses)) if poses[i][1] - poses[i - 1][1] > tr.PATH_BREAK_NS]
    assert len(gaps) == 1 and poses[gaps[0]][1] - poses[gaps[0] - 1][1] > 1.5e9  # the not-located stretch
    before, after = expected[gaps[0] - 1], expected[gaps[0]]
    for strip in strips:  # no segment crosses the gap
        for a, b in zip(strip, strip[1:]):
            assert not (np.allclose(a, before, atol=1e-6) and np.allclose(b, after, atol=1e-6))
    assert [np.allclose(s[0], after, atol=1e-6) for s in strips] == [False, True, False]
    assert np.allclose(strips[2][0], strips[1][-1]) and len(strips[1]) == tr.PATH_PIECE  # a full piece runs on
    # at the cursor, the path holds only the poses so far: piece 0's rows grow one pose at a time
    assert [len(r["LineStrips3D:strips"][0]) for r in _data(rows[pieces[0][1]])][:3] == [1, 2, 3]

    pos = _data(rows["/lab/robots/rover/position"])
    head = _data(rows["/lab/robots/rover/heading"])
    assert [_ns(r) for r in pos] == [t for _, t in poses] == [_ns(r) for r in head]
    for (m, _), p, h in zip(poses, pos, head):
        assert np.allclose(p["Points3D:positions"][0], (m.x_m, m.y_m, 0.0), atol=1e-6)
        assert p["Points3D:labels"] == ["rover"]
        assert np.allclose(h["Arrows3D:origins"][0], (m.x_m, m.y_m, 0.0), atol=1e-6)
        vx, vy, vz = h["Arrows3D:vectors"][0]
        assert math.hypot(vx, vy) == pytest.approx(tr.HEADING_M, abs=1e-6) and vz == 0
        assert math.degrees(math.atan2(vy, vx)) == pytest.approx(m.yaw_deg, abs=1e-3)

    (tag,) = rows["/lab/tag20"]
    assert tag["static"]
    square = np.array(tag["LineStrips3D:strips"][0])
    assert len(square) == 5 and np.allclose(np.abs(square[:, :2]), tr.TAG20_M / 2)
    (arrow,) = rows["/lab/tag20/arrow"]
    vx, vy, _ = arrow["Arrows3D:vectors"][0]
    assert arrow["static"] and vx == 0 and vy > 0
    assert rows["/lab"][0]["static"] and "ViewCoordinates:xyz" in rows["/lab"][0]

    cam = _data(rows["/lab/cameras/emeet"])
    assert len(cam) == 1  # logged when it changes, not every frame
    assert np.allclose(cam[0]["Points3D:positions"][0], (*LAB_CAMERA_AT[:2], 0.0), atol=1e-6)
    assert "1.30 m up" in cam[0]["Points3D:labels"][0]


def test_robot_tab_plots_pose_and_marks_ambiguity(converted):
    _, rows, _, _ = converted
    poses, _ = _expected()
    times = [t for _, t in poses]
    for path, field in (("position/x_m", "x_m"), ("position/y_m", "y_m"), ("heading/yaw_deg", "yaw_deg")):
        data = _data(rows[f"/robots/rover/lab/{path}"])
        assert [_ns(r) for r in data] == times
        assert np.allclose([r["Scalars:scalars"][0] for r in data], [getattr(m, field) for m, _ in poses])
    marks = _data(rows["/robots/rover/lab/heading/ambiguous"])
    assert [_ns(r) for r in marks] == [times[i] for i in LAB_AMBIGUOUS]
    assert [r["Scalars:scalars"][0] for r in marks] == pytest.approx([poses[i][0].yaw_deg for i in LAB_AMBIGUOUS])
    assert "SeriesPoints:markers" in rows["/robots/rover/lab/heading/ambiguous"][0]


def test_uncalibrated_note_shows_then_goes(converted):
    _, rows, _, _ = converted
    poses, _ = _expected()
    first_cal = next(t for m, t in poses if m.calibrated)
    note = _data(rows["/lab/note"])
    assert len(note) == 2
    assert _ns(note[0]) == poses[0][1] and "uncalibrated: emeet" in note[0]["Points3D:labels"][0]
    assert note[0]["Points3D:show_labels"] == [True]
    assert _ns(note[1]) == first_cal and note[1]["Clear:is_recursive"] == [False]
    log = [r for r in _data(rows["/robots/rover/log"]) if "lab pose" in r["TextLog:text"][0]]
    assert [(_ns(r), r["TextLog:level"][0]) for r in log] == [(poses[0][1], "WARN"), (first_cal, "INFO")]
    assert "calibrated: false" in log[0]["TextLog:text"][0]


def test_camera_located_timeline_and_tags_text(converted):
    _, rows, _, _ = converted
    _, tags = _expected()
    changes = [(t, m.located) for i, (m, t) in enumerate(tags) if i == 0 or m.located != tags[i - 1][0].located]
    located = _data(rows["/lab/cameras/emeet/located"])
    assert [(_ns(r), r["StateChange:state"][0]) for r in located] == [
        (t, "located" if v else "not located") for t, v in changes]
    assert [v for _, v in changes] == [True, False, True]
    docs = _data(rows["/lab/cameras/emeet/tags"])
    assert [_ns(r) for r in docs] == [t for _, t in tags]
    for (m, _), r in zip(tags, docs):
        text = r["TextDocument:text"][0]
        if m.located:
            assert "tags seen: 20, 30" in text and "located at (0.00, -0.90, 1.30) m" in text
        else:
            assert "tags seen: 30" in text and "not located" in text


def test_session_without_lab_messages_has_no_lab_views(converted):
    _, _, plain, rows = converted
    assert not [p for p in rows if p.startswith("/lab") or "/lab/" in p]
    shape = tr.Shape()
    for r in reader.iter_messages(plain):
        tr.update_shape(shape, r.key, r.message)
    assert not shape.lab_cameras and not shape["rover"].lab
    bp = tr.build_blueprint(shape)
    kinds = {v.class_identifier for v in _views(bp.root_container)}
    names = [str(v.name) for v in _views(bp.root_container)]
    assert "3D" not in kinds and not [n for n in names if "lab" in n]


def _views(container):
    for v in container.contents:
        if hasattr(v, "class_identifier"):
            yield v
        else:
            yield from _views(v)


def test_blueprint_with_lab_data(converted):
    lab, _, _, _ = converted
    shape = tr.Shape()
    grew = [tr.update_shape(shape, r.key, r.message) for r in reader.iter_messages(lab)
            if "/lab/" in r.key]
    assert sum(grew) == 2  # the first pose of the robot and the first frame of the camera: the live view's re-layout
    assert shape.lab_cameras == {"emeet"} and shape["rover"].lab
    bp = tr.build_blueprint(shape, 20.0)
    views = list(_views(bp.root_container))
    by_name = {str(v.name): v for v in views}
    frame = by_name["lab frame from above (m): x right, y up"]
    assert frame.class_identifier == "3D" and str(frame.origin) == "/lab"
    assert by_name["lab cameras: located"].class_identifier == "StateTimeline"
    assert by_name["emeet: tags at cursor"].class_identifier == "TextDocument"
    assert str(by_name["lab position: x_m / y_m"].origin) == "/robots/rover/lab/position"
    assert str(by_name["lab heading: yaw_deg (x: ambiguous)"].origin) == "/robots/rover/lab/heading"
    # every timed view still shares the one cursor-relative window
    timed = [v for v in views if "TimeAxis" in v.properties]
    assert len({str(v.properties["TimeAxis"]) for v in timed}) == 1
    assert len({str(v.properties["VisibleTimeRanges"]) for v in timed}) == 1
