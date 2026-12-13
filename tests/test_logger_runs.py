"""The reader, `python -m robo.logger.runs` (docs/recording.md, "The reader: a run from a lab session"; #137): a
session recorded by the logger from the fake robot's record (robo/testing/record_fake.py), with the fake camera's
numbered frames recorded beside it as the video recorder writes them, gives back the run directory the robot itself
wrote: events.bin, frames.bin and frames.idx byte for byte, run.txt, meta.txt and the tables line for line. A run with
holes is refused, naming them, unless --allow-holes."""
import json
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus
from robo.logger import runs
from robo.logger.recorder import Recorder
from robo.logger.video import FRAMES_HEADER
from robo.testing.record_fake import BOOT0_NS, FakeRecord, frame_jpeg

pytestmark = pytest.mark.timeout(120)
T0 = 1_797_100_096_000_000_000           # 2026-12-12T18:28:16Z: the fake's run starts 5 s later


class _NullBus:
    def subscribe(self, *a, **k): ...
    def publish(self, *a, **k): ...


def record_session(root: Path, fake: FakeRecord, seconds: float, *, skip=lambda key, m: False,
                   drop_frames: set[int] = frozenset(), video_holes: list[tuple[int, int]] = ()) -> Path:
    """What the lab records tonight: the logger takes the fake robot's messages as they come (gated by its run, with
    its 5 s pre-roll), and the video recorder writes every numbered frame of the fake camera into the same session."""
    rec = Recorder(_NullBus(), root, idle_s=1e6, preroll_s=5.0)
    for key, m, t in fake.messages(seconds, T0):
        if not skip(key, m):
            rec._handle(key, m, t)
    rec._close_session()
    (d,) = [p for p in root.iterdir() if p.is_dir()]
    video = d / "video"
    video.mkdir()
    rows, off, data = [], 0, []
    for i, (seq, sensor, _arrival) in enumerate(f for f in fake.source_frames if f[0] not in drop_frames):
        j = frame_jpeg(seq)
        capture = T0 + (sensor - BOOT0_NS)
        rows.append(f"{i},{capture},{capture + 60_000_000},{off},{len(j)},{seq},{sensor}\n")
        data.append(j)
        off += len(j)
    (video / "rover-mast-1.mjpg").write_bytes(b"".join(data))
    (video / "rover-mast-1.frames.csv").write_text(FRAMES_HEADER + "".join(rows))
    m = json.loads((d / "manifest.json").read_text())
    m["video"] = [{"robot": "rover", "camera": "mast", "path": "video/rover-mast-1.mjpg",
                   "frames_path": "video/rover-mast-1.frames.csv", "start_ns": T0, "end_ns": T0 + int(seconds * 1e9),
                   "frames": len(rows), "format": "mjpeg-concat", "timestamp_source": "camera", "drops": 0,
                   "active": False, "camera_stream": fake.stream + 1,
                   "holes": [{"from_seq": a, "to_seq": b} for a, b in video_holes]}]
    (d / "manifest.json").write_text(json.dumps(m))
    return d


def files(d: Path) -> dict[str, bytes]:
    return {p.name: p.read_bytes() for p in sorted(d.iterdir()) if p.name != "lab-record.txt"}


def assert_same_run(got: Path, want: Path) -> None:
    g, w = files(got), files(want)
    assert sorted(g) == sorted(w)
    for name in ("events.bin", "frames.bin", "frames.idx"):
        assert g[name] == w[name], f"{name} differs"
    for name in g:
        if name.endswith((".txt", ".csv")):
            assert g[name].decode().splitlines() == w[name].decode().splitlines(), name


def test_a_recorded_run_extracts_to_the_robots_own_run_directory(tmp_path, capsys):
    fake = FakeRecord(run=(5.0, 25.0))
    sess = record_session(tmp_path / "sessions", fake, 30.0)
    (run_id,) = fake.source_runs
    want = tmp_path / "want"
    fake.write_run_dir(want, run_id)

    assert runs.main(["list", str(sess)]) == 0
    out = capsys.readouterr().out
    assert run_id in out and "explore" in out and "room-1" in out and "END_DONE" in out and "holes 0" in out
    assert "20.0 s" in out

    got = tmp_path / "got"
    assert runs.main(["extract", str(sess), "--run", run_id, "--out", str(got)]) == 0
    assert_same_run(got, want)
    # what that is: 28 s of the robot's record (4 s before the start, 4 s after the end)
    assert len(Path(want / "frames.idx").read_bytes()) == 32 * (28 * 15 + 1)
    assert (got / "odom.csv").read_text().count("\n") == 1 + 20 * 15
    assert (got / "run.txt").read_text().splitlines()[-2:] == ["state=ended", "end_reason=DONE"]
    assert (got / "meta.txt").read_text().splitlines()[0] == "format=1"
    lab = (got / "lab-record.txt").read_text().splitlines()
    assert f"run_id={run_id}" in lab and "holes=0" in lab and f"session={sess}" in lab
    # the robot's index row by row: each frame's bytes in frames.bin, by offset and size, its CRC the index's
    idx, fb = (got / "frames.idx").read_bytes(), (got / "frames.bin").read_bytes()
    first = runs.IDX.unpack_from(idx, 0)
    (seq,) = [s for s, sensor, _ in fake.source_frames if sensor == first[0]]
    assert first[2] == 0 and fb[:first[3]] == frame_jpeg(seq) and first[4] == 0
    # the other spelling, `extract SESSION last --out DIR`, gives the same
    again = tmp_path / "again"
    assert runs.main(["extract", str(sess), "last", "--out", str(again)]) == 0
    assert_same_run(again, want)
    # an existing, non-empty directory is never written over
    assert runs.main(["extract", str(sess), "--out", str(got)]) == 1


def test_a_run_with_holes_is_refused_naming_them_unless_allowed(tmp_path, capsys):
    fake = FakeRecord(run=(5.0, 25.0))
    lost = set(range(100, 105))                     # 10.0 to 10.4 s: inside the run, never had
    sess = record_session(tmp_path / "sessions", fake, 30.0,
                          skip=lambda k, m: bus.topic_of(k)[1] == "rec/events" and m.header.seq in lost,
                          drop_frames={200}, video_holes=[(200, 200)])
    assert [h["from_seq"] for h in json.loads((sess / "manifest.json").read_text())["holes"]] == [100]

    assert runs.main(["list", str(sess)]) == 0
    out = capsys.readouterr().out
    assert "rec/events seq 100-104" in out and "camera/mast seq 200-200" in out

    got = tmp_path / "got"
    assert runs.main(["extract", str(sess), "--out", str(got)]) == runs.EXIT_HOLES
    err = capsys.readouterr().err
    assert "rec/events seq 100-104" in err and "no answer" in err and "camera/mast seq 200-200" in err
    assert not got.exists()

    assert runs.main(["extract", str(sess), "--out", str(got), "--allow-holes"]) == 0
    lab = (got / "lab-record.txt").read_text()
    assert "rec/events seq 100-104" in lab and "camera/mast seq 200-200: not in the session's video" in lab
    want = tmp_path / "want"
    fake.write_run_dir(want, next(iter(fake.source_runs)))
    # what there is: the frames.idx without frame 200, the events without the five batches
    assert len((got / "frames.idx").read_bytes()) == len((want / "frames.idx").read_bytes()) - 32
    assert len((got / "events.bin").read_bytes()) < len((want / "events.bin").read_bytes())
    assert (got / "odom.csv").read_text() == (want / "odom.csv").read_text()


def test_a_frame_that_is_not_the_one_the_fusion_took_is_a_hole(tmp_path, capsys):
    fake = FakeRecord(run=(5.0, 25.0))
    sess = record_session(tmp_path / "sessions", fake, 30.0)
    mjpg = sess / "video" / "rover-mast-1.mjpg"
    data = bytearray(mjpg.read_bytes())
    data[200 * 21_000] ^= 0x01                        # one byte of a frame in the run, changed
    mjpg.write_bytes(bytes(data))
    assert runs.main(["extract", str(sess), "--out", str(tmp_path / "got")]) == runs.EXIT_HOLES
    assert "not the frame the fusion took" in capsys.readouterr().err


def test_an_open_run_is_cut_at_the_robots_last_record(tmp_path, capsys):
    fake = FakeRecord(run=(5.0, 60.0))
    sess = record_session(tmp_path / "sessions", fake, 20.0)
    (run_id,) = fake.source_runs
    assert runs.main(["list", str(sess)]) == 0
    assert "open" in capsys.readouterr().out
    want, got = tmp_path / "want", tmp_path / "got"
    fake.write_run_dir(want, run_id)
    assert runs.main(["extract", str(sess), run_id, "--out", str(got)]) == 0
    assert_same_run(got, want)
    assert (got / "run.txt").read_text().splitlines()[-1] == "state=running"
    assert "open=yes" in (got / "lab-record.txt").read_text()


def test_a_session_without_runs_says_so(tmp_path, capsys):
    fake = FakeRecord(run=(5.0, 25.0))
    sess = record_session(tmp_path / "sessions", fake, 30.0)
    assert runs.main(["list", str(sess), "--robot", "biped"]) == 0
    assert "no runs" in capsys.readouterr().out
    assert runs.main(["extract", str(sess), "--run", "20990101-000000", "--out", str(tmp_path / "x")]) == 1
    assert runs.main(["list", str(tmp_path / "nowhere")]) == 1
    assert pb.RUN_START == 1
