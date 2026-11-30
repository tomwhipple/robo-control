"""The History view in a real Rerun viewer, run headless: where its time cursor sits (#2).

The viewer is asked over its control API (rerun.experimental.ViewerClient) where the cursor is on each recording's
timelines. On Linux it renders on the CPU (Mesa's lavapipe, never a GPU); on a machine with no renderer at all
these tests skip, and test_history.py still checks the blueprint the viewer is sent.
"""
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo import bus
from robo.logger import reader
from robo.logger import to_rerun as tr
from robo.logger.synth import write_demo_session
from robo.testing import procs
from robo.testing.wire import free_port

pytestmark = pytest.mark.timeout(120)
REPO = Path(__file__).resolve().parents[1]
RERUN = Path(sys.executable).parent / "rerun"
LAVAPIPE = Path("/usr/share/vulkan/icd.d/lvp_icd.json")
NO_RENDERER = ("No graphics adapter", "Failed to create render state", "RequestDeviceError")


def viewer_env(home: Path) -> dict[str, str]:
    """A headless viewer's environment: its own home (no state persisted from, or into, the user's viewer), few
    threads, and on Linux the CPU renderer."""
    env = dict(os.environ, HOME=str(home), XDG_DATA_HOME=str(home / "data"), XDG_CONFIG_HOME=str(home / "config"),
               LP_NUM_THREADS="2")
    if sys.platform.startswith("linux"):
        env["WGPU_BACKEND"] = "vulkan"
        if LAVAPIPE.exists():
            env["VK_ICD_FILENAMES"] = env["VK_DRIVER_FILES"] = str(LAVAPIPE)
    return env


def connect(port: int, proc: subprocess.Popen, log: Path, timeout: float = 30.0):
    from rerun.experimental import ViewerClient
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            text = log.read_text(errors="replace")
            if any(s in text for s in NO_RENDERER):
                pytest.skip(f"no renderer for a headless Rerun viewer here: {text.strip().splitlines()[-1][:200]}")
            raise AssertionError(f"the viewer exited ({proc.returncode}):\n{text[-2000:]}")
        try:
            client = ViewerClient.connect(f"rerun+http://127.0.0.1:{port}/proxy")
            client.get_state()
            return client
        except Exception:  # not listening yet
            time.sleep(0.2)
    raise AssertionError(f"the viewer never answered:\n{log.read_text(errors='replace')[-2000:]}")


def cursor(client):
    """(recording, its source_time timeline, the cursor on it) once the one recording has source_time data."""
    st = client.get_state()
    recs = [r for r in st.recordings if r.store_id.startswith("Recording:")]
    for r in recs:
        tl = {t.name: t for t in r.timelines}.get(tr.SRC)
        if tl is not None and tl.end is not None and not st.loading:
            assert len(recs) == 1, [r.store_id for r in recs]
            return r, tl, r.current_time
    return None


def wait_cursor(client, timeout: float = 30.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        found = cursor(client)
        if found and found[2] is not None:
            return found
        time.sleep(0.2)
    raise AssertionError(f"no recording with {tr.SRC} data: {client.get_state()}")


def test_recorded_session_opens_at_its_newest_data_and_stays(tmp_path):
    """Before #2's fix the viewer opened a session at its first message and played it forward at 1x: the plots
    scrolled left through old data."""
    sessions = tmp_path / "sessions"
    write_demo_session(sessions, robot="rover", seconds=20)
    (sess,) = [s.path for s in reader.list_sessions(sessions, robot="rover")]
    rrd = tmp_path / "session.rrd"
    env = {**os.environ, "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py"}
    r = procs.run([sys.executable, "-m", "robo.logger.to_rerun", "--session", str(sess), "--save", str(rrd),
                   "--no-raw"], timeout=100, env=env, cwd=REPO, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr

    port, log = free_port(), tmp_path / "viewer.log"
    with open(log, "w") as out:
        proc = procs.popen([str(RERUN), "--headless", "--threads", "2", "--port", str(port), "--hide-welcome-screen",
                            str(rrd)], env=viewer_env(tmp_path / "home"), stdout=out, stderr=subprocess.STDOUT)
    try:
        client = connect(port, proc, log)
        rec, tl, at = wait_cursor(client)
        assert rec.current_timeline == tr.SRC
        assert at == tl.end, f"the cursor opened {(tl.end - at) / 1e9:.2f} s before the newest data"
        time.sleep(1.5)
        _, tl, later = wait_cursor(client)
        assert later == at == tl.end, "the cursor moved: the viewer is playing the session"
    finally:
        procs.stop(proc, signal.SIGTERM)


def test_live_view_cursor_stays_at_the_newest_data(tmp_path, monkeypatch):
    """The live view, as the History tab opens it, in a headless viewer, while a fake rover publishes State."""
    port = free_port()
    monkeypatch.setenv("ROBO_NS", "t_hist_viewer")
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    monkeypatch.setenv("ROBO_ZENOH_LISTEN", f"tcp/127.0.0.1:{port}")
    pub = bus.Bus()
    stop = threading.Event()

    def publish() -> None:
        i = 0
        while not stop.is_set():
            pub.publish(bus.robot_key("rover", "state"), pb.State(mode="MOVING", actuators=[
                pb.Actuator(name="left_wheel", commanded=float(i % 100), applied=float(i % 100), active=True)]))
            i += 1
            time.sleep(0.02)

    viewer_port, log = free_port(), tmp_path / "viewer.log"
    # the History tab runs `to_rerun --live`, which starts the viewer with `--port N --hide-welcome-screen`
    viewer = tmp_path / "viewer"
    viewer.write_text(f"#!/bin/sh\nexec '{RERUN}' --headless --threads 2 \"$@\" > '{log}' 2>&1\n")
    viewer.chmod(0o755)
    env = {**viewer_env(tmp_path / "home"), "PYTHONPATH": f"{REPO}:{REPO}/build/gen/py",
           "ROBO_ZENOH_CONNECT": f"tcp/127.0.0.1:{port}"}
    env.pop("ROBO_ZENOH_LISTEN")
    thread = threading.Thread(target=publish, daemon=True)
    thread.start()
    opened = time.time_ns()
    live = procs.popen([sys.executable, "-c", "import sys; from robo.logger import to_rerun as tr; "
                        f"sys.exit(tr.run_live(20.0, False, viewer={str(viewer)!r}))"],
                       env=env, cwd=REPO, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and "Listening for gRPC connections" not in (
                log.read_text(errors="replace") if log.exists() else ""):
            assert live.poll() is None, log.read_text(errors="replace") if log.exists() else "no viewer log"
            time.sleep(0.1)
        text = log.read_text(errors="replace")
        viewer_port = int(text.split("Listening for gRPC connections on ")[1].split()[0].rsplit(":", 1)[1].rstrip("."))
        client = connect(viewer_port, live, log)
        rec, tl, first = wait_cursor(client)
        assert rec.store_id.split(":")[-1].startswith("live-"), rec.store_id
        assert tl.start >= opened, "the live recording holds data from before it opened"
        time.sleep(2.0)
        rec, tl, later = wait_cursor(client)
        assert rec.current_timeline == tr.SRC
        assert later - first > 1e9, "the cursor did not move with the robot"
        assert tl.end - later < 1e9, f"the cursor is {(tl.end - later) / 1e9:.2f} s behind the newest data"
    finally:
        stop.set()
        thread.join(5)
        procs.stop(live, signal.SIGTERM)
        pub.close()
