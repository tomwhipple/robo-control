import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import robo_v1_pb2 as pb
from robo import bus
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


def test_blueprint_plots_share_one_cursor_relative_window():
    from robo.logger import to_rerun as tr
    shape = {"rover": tr.RobotShape({"a": False, "b": True}, {"s"}, {"linear"})}

    def windows(live):
        bp = tr.build_blueprint(shape, 20.0, live=live)
        views = [v for v in _views(bp.root_container) if "TimeAxis" in v.properties]
        series = [v for v in views if v.class_identifier == "TimeSeries"]
        assert len(series) == 2 + 1 + 1 + 3 and len(views) == len(series) + 1  # plots and the state timeline
        ranges = {str(v.properties["VisibleTimeRanges"]) for v in views}
        axes = {str(v.properties["TimeAxis"]) for v in views}
        assert len(ranges) == 1 and len(axes) == 1
        return bp, ranges.pop(), axes.pop()

    live_bp, live_range, live_axis = windows(True)
    rec_bp, rec_range, rec_axis = windows(False)
    assert "link=[2]" in live_axis and "link=[2]" in rec_axis  # LinkAxis.LinkToGlobal
    assert "'start': -20000000000" in live_range and "'end': 0," in live_range
    assert "'end': 0," not in rec_range  # a recorded session also shows what follows the cursor
    assert live_bp.time_panel.timeline == tr.SRC == rec_bp.time_panel.timeline
    assert str(live_bp.time_panel.play_state) == "Following"
    assert rec_bp.time_panel.play_state is None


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
