import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import robo_v1_pb2 as pb
from robo import bus
from robo.testing import procs
from robo.testing.wire import free_port
from robo.logger import reader
from robo.logger.synth import write_demo_session

pytestmark = pytest.mark.timeout(120)
REPO = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def sessions(tmp_path_factory):
    d = tmp_path_factory.mktemp("sessions")
    write_demo_session(d, robot="rover", seconds=6)
    write_demo_session(d, robot="other", seconds=3, t0_ns=1_795_100_000_000_000_000)
    return d


def test_to_rerun_save_produces_rrd(sessions, tmp_path):
    (sess,) = [s.path for s in reader.list_sessions(sessions, robot="rover")]
    out = tmp_path / "out.rrd"
    env = {**os.environ, "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
    r = subprocess.run([sys.executable, "-m", "robo.logger.to_rerun", "--session", str(sess), "--save", str(out)],
                       capture_output=True, text=True, env=env, cwd=REPO, timeout=100)
    assert r.returncode == 0, r.stderr
    assert out.stat().st_size > 10_000
    rerun = Path(sys.executable).parent / "rerun"
    pr = subprocess.run([str(rerun), "rrd", "print", str(out)], capture_output=True, text=True, timeout=60)
    assert "/robots/rover/act/left_wheel/commanded" in pr.stdout
    assert "/robots/rover/act/left_wheel/applied" in pr.stdout
    assert "/bus/rover/state" in pr.stdout and "/robots/rover/log" in pr.stdout


def test_to_rerun_rejects_non_session(tmp_path):
    env = {**os.environ, "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
    r = subprocess.run([sys.executable, "-m", "robo.logger.to_rerun", "--session", str(tmp_path), "--save", "x.rrd"],
                       capture_output=True, text=True, env=env, cwd=REPO, timeout=60)
    assert r.returncode == 1 and "not a session" in r.stderr


class Desc:
    id = "rover"
    name = "Rover"


def test_history_tab_lists_sessions_and_shows_status(qtbot, monkeypatch, sessions):
    from robo.console.tabs.history import HistoryTab
    port = free_port()
    monkeypatch.setenv("ROBO_NS", "t_hist")
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
    pub = bus.Bus()
    monkeypatch.delenv("ROBO_ZENOH_LISTEN")
    monkeypatch.setenv("ROBO_ZENOH_CONNECT", f"tcp/127.0.0.1:{port}")
    own = bus.Bus()
    tab = HistoryTab(Desc(), own, sessions_dir=sessions)
    qtbot.addWidget(tab)
    tab.show()
    assert tab.table.rowCount() == 1  # only the rover's session, not "other"'s
    assert tab.table.item(0, 2).text() == str(reader.list_sessions(sessions, robot="rover")[0].messages)
    assert "No logger" in tab.status.text()
    assert not tab.open_btn.isEnabled()
    tab.table.selectRow(0)
    assert tab.open_btn.isEnabled()

    def publish_until(pred, **fields):
        deadline = time.time() + 10
        while time.time() < deadline:
            pub.publish(bus.session_key("state"), pb.SessionState(**fields))
            qtbot.wait(150)
            if pred():
                return
        raise AssertionError(tab.status.text())

    publish_until(lambda: "Recording" in tab.status.text(), recording=True, session_id="abc", messages=42)
    assert "abc" in tab.status.text() and "42" in tab.status.text() and " on " not in tab.status.text()
    # the lab server's logger service: the status says where the session is written
    publish_until(lambda: "on labhost" in tab.status.text(), recording=True, session_id="abc", service=True,
                  host="labhost")
    publish_until(lambda: "idle" in tab.status.text(), recording=False, idle_s=200.0)
    qtbot.waitUntil(lambda: "No logger" in tab.status.text(), timeout=6000)

    # the launcher runs the CLI and reports failures inline
    tab._command = lambda *a: [sys.executable, "-c", "import sys; sys.stderr.write('boom'); sys.exit(3)"]
    tab.open_selected()
    qtbot.waitUntil(lambda: tab.error.isVisible() and "boom" in tab.error.text(), timeout=8000)
    # no duplicate live views
    tab._command = lambda *a: [sys.executable, "-c", "import time; time.sleep(30)"]
    tab.open_live()
    first = tab._live
    tab.open_live()
    assert tab._live is first and not tab.live_btn.isEnabled()
    tab.shutdown()
    first.wait(10)
    tab.close(); own.close(); pub.close()


def _views(container):
    for v in container.contents:
        if hasattr(v, "class_identifier"):
            yield v
        else:
            yield from _views(v)


def test_blueprint_plots_share_one_window_ending_at_a_cursor_that_follows():
    """#2: the time cursor opens at the newest data and follows it, on the timeline every plot's window is on."""
    from robo.logger import to_rerun as tr
    shape = {"rover": tr.RobotShape({"a": False, "b": True}, {"s"}, {"linear"})}
    bp = tr.build_blueprint(shape, 20.0)
    views = [v for v in _views(bp.root_container) if "TimeAxis" in v.properties]
    series = [v for v in views if v.class_identifier == "TimeSeries"]
    assert len(series) == 2 + 1 + 1 + 3 and len(views) == len(series) + 1  # plots and the state timeline
    ranges = {str(v.properties["VisibleTimeRanges"]) for v in views}
    axes = {str(v.properties["TimeAxis"]) for v in views}
    assert len(ranges) == 1 and len(axes) == 1
    (rng,), (axis,) = ranges, axes
    assert "link=[2]" in axis  # LinkAxis.LinkToGlobal
    # 20 s up to the cursor, nothing after it, on the timeline the time panel follows
    assert f"'range': {{'end': 0, 'start': -20000000000}}, 'timeline': '{tr.SRC}'" in rng, rng
    assert bp.time_panel.timeline == tr.SRC
    assert str(bp.time_panel.play_state) == "Following"


def _rrd_reader(path):
    import warnings
    from rerun.chunk import RrdReader
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")   # a stream saved as it arrives has no footer: read by a whole-file scan
        return RrdReader(path)


def saved_blueprints(path) -> bool:
    """Whether a file the viewer is still saving holds a blueprint yet. Read while it is being written it can end in
    the middle of a message, which the reader refuses (robo-control#155: once, beside another gate): that is "not
    yet", not a failure."""
    try:
        return bool(rrd_blueprints(path))
    except RuntimeError:
        return False


def rrd_blueprints(path):
    """Each blueprint store in an .rrd: {"play_state": [...], "timeline": [...], "ranges": [(timeline, start, end)]}."""
    r = _rrd_reader(path)
    out = []
    for store in r.blueprints():
        found = {"play_state": [], "timeline": [], "ranges": []}
        for ch in r.stream(store=store):
            b = ch.to_record_batch()
            for name in b.schema.names:
                if not name.startswith(("TimePanelBlueprint:", "VisibleTimeRanges:")):
                    continue
                rows = b.column(name).to_pylist()
                if name == "TimePanelBlueprint:play_state":
                    found["play_state"] += [v for row in rows for v in row]
                elif name == "TimePanelBlueprint:timeline":
                    found["timeline"] += [v for row in rows for v in row]
                elif name == "VisibleTimeRanges:ranges":
                    found["ranges"] += [(x["timeline"], x["range"]["start"], x["range"]["end"])
                                        for row in rows for x in row]
        out.append(found)
    return out


def rrd_source_times(path):
    """(recording ids, earliest and latest source_time in ns) of an .rrd's recordings, static rows left out."""
    import pyarrow.compute as pc
    r = _rrd_reader(path)
    lo = hi = None
    for store in r.recordings():
        for ch in r.stream(store=store):
            b = ch.to_record_batch()
            if ch.is_static or "source_time" not in b.schema.names:
                continue
            col = b.column("source_time").cast("int64")
            lo = min(x for x in (lo, pc.min(col).as_py()) if x is not None)
            hi = max(x for x in (hi, pc.max(col).as_py()) if x is not None)
    return [s.recording_id for s in r.recordings()], lo, hi


FOLLOWING = 3  # rerun.blueprint.components.PlayState.Following


def test_saved_session_opens_at_its_newest_data(sessions, tmp_path):
    """#2: the viewer opens a file at its first message and plays it forward unless the blueprint says Following."""
    from robo.logger import to_rerun as tr
    (sess,) = [s.path for s in reader.list_sessions(sessions, robot="rover")]
    out = tmp_path / "out.rrd"
    env = {**os.environ, "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
    r = subprocess.run([sys.executable, "-m", "robo.logger.to_rerun", "--session", str(sess), "--save", str(out),
                        "--window-s", "20", "--no-raw"], capture_output=True, text=True, env=env, cwd=REPO, timeout=100)
    assert r.returncode == 0, r.stderr
    (bp,) = rrd_blueprints(out)
    assert bp["play_state"] == [FOLLOWING] and bp["timeline"] == [tr.SRC]
    assert bp["ranges"] and set(bp["ranges"]) == {(tr.SRC, -20_000_000_000, 0)}


def test_live_view_is_a_fresh_recording_that_follows(tmp_path, monkeypatch):
    """#2: each live view is a recording of its own holding only what arrived after it opened, and every blueprint
    it sends follows the newest data on the plots' timeline. The viewer is a stand-in that saves what it gets."""
    from robo.logger import to_rerun as tr
    a, b = tr.live_recording_id(), tr.live_recording_id()
    assert a != b and a.startswith("live-") and b.startswith("live-")
    port = free_port()
    monkeypatch.setenv("ROBO_NS", "t_hist_live")
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
    pub = bus.Bus()
    key = bus.robot_key("rover", "state")
    state = lambda: pb.State(mode="IDLE", actuators=[pb.Actuator(name="left_wheel", commanded=1.0)])  # noqa: E731
    pub.publish(key, state())   # before the live view: must not be in it
    out = tmp_path / "live.rrd"
    viewer = tmp_path / "viewer"
    viewer.write_text(f"#!/bin/sh\nexec '{Path(sys.executable).parent / 'rerun'}' --save '{out}' \"$@\"\n")
    viewer.chmod(0o755)
    env = {**os.environ, "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py", "ROBO_ZENOH_CONNECT": f"tcp/127.0.0.1:{port}"}
    env.pop("ROBO_ZENOH_LISTEN")
    opened = time.time_ns()
    live = procs.popen([sys.executable, "-c", "import sys; from robo.logger import to_rerun as tr; "
                        f"sys.exit(tr.run_live(20.0, False, viewer={str(viewer)!r}))"],
                       env=env, cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.time() + 30
        while time.time() < deadline and not (out.exists() and saved_blueprints(out)):
            pub.publish(key, state())
            time.sleep(0.05)
        for _ in range(20):   # a little more after the blueprint
            pub.publish(key, state())
            time.sleep(0.05)
    finally:
        procs.stop(live, signal.SIGTERM)
        pub.close()
    output = live.stdout.read()
    bps = rrd_blueprints(out)
    assert bps, output
    for bp in bps:
        assert bp["play_state"] == [FOLLOWING] and bp["timeline"] == [tr.SRC], bp
        assert set(bp["ranges"]) == {(tr.SRC, -20_000_000_000, 0)}
    ids, lo, hi = rrd_source_times(out)
    assert len(ids) == 1 and ids[0].startswith("live-"), ids
    assert lo is not None and lo >= opened, "the live recording holds data from before it opened"


def test_to_rerun_shows_recorded_camera_frames(sessions, tmp_path):
    import io
    import json
    from PIL import Image
    (sess,) = [s.path for s in reader.list_sessions(sessions, robot="rover")]
    m = json.loads((sess / "manifest.json").read_text())
    jpegs = []
    for i in range(3):
        buf = io.BytesIO()
        Image.new("RGB", (16, 12), (i * 80, 0, 0)).save(buf, "JPEG")
        jpegs.append(buf.getvalue())
    (sess / "video").mkdir()
    (sess / "video" / "rover-mast-1.mjpg").write_bytes(b"".join(jpegs))
    rows, off = ["index,capture_ns,rx_ns,offset,length"], 0
    for i, j in enumerate(jpegs):
        rows.append(f"{i},{m['start_ns'] + i * 10**8},{m['start_ns'] + i * 10**8 + 5},{off},{len(j)}")
        off += len(j)
    (sess / "video" / "rover-mast-1.frames.csv").write_text("\n".join(rows) + "\n")
    m["video"] = [{"robot": "rover", "camera": "mast", "path": "video/rover-mast-1.mjpg",
                   "frames_path": "video/rover-mast-1.frames.csv", "start_ns": m["start_ns"]}]
    (sess / "manifest.json").write_text(json.dumps(m))
    out = tmp_path / "out.rrd"
    env = {**os.environ, "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
    r = subprocess.run([sys.executable, "-m", "robo.logger.to_rerun", "--session", str(sess), "--save", str(out)],
                       capture_output=True, text=True, env=env, cwd=REPO, timeout=100)
    assert r.returncode == 0, r.stderr
    rerun = Path(sys.executable).parent / "rerun"
    pr = subprocess.run([str(rerun), "rrd", "print", str(out)], capture_output=True, text=True, timeout=60)
    assert "/robots/rover/camera/mast" in pr.stdout
