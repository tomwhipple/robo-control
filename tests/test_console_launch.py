"""Launch smoke test: `python -m robo.console` against the fake adapter, offscreen, exits cleanly."""
import os
import subprocess
import sys
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo.testing.fake_adapter import DEFAULT_DESCRIPTION
from robo.testing.wire import Wire

ROOT = Path(__file__).resolve().parent.parent
pytestmark = pytest.mark.timeout(60)


def test_console_launches_screenshots_and_exits_cleanly(monkeypatch, tmp_path):
    wire = Wire(monkeypatch).start()
    try:
        env = dict(os.environ, **wire.env(), QT_QPA_PLATFORM="offscreen", ROBO_CRASH_DIR=str(tmp_path / "crashes"),
                   ROBO_CONFIG_DIR=str(tmp_path / "cfg"),
                   PYTHONPATH=os.pathsep.join([str(ROOT), str(ROOT / "build" / "gen" / "py")]))
        shot = tmp_path / "shot.png"
        proc = subprocess.run(
            [sys.executable, "-m", "robo.console", "--robot", "rover", "--description", str(DEFAULT_DESCRIPTION),
             "--screenshot", str(shot), "--screenshot-after", "2", "--exit-after", "3"],
            env=env, cwd=ROOT, capture_output=True, text=True, timeout=40)
        assert proc.returncode == 0, proc.stderr
        assert "Traceback" not in proc.stderr, proc.stderr
        assert shot.exists() and shot.stat().st_size > 10_000
        assert list((tmp_path / "crashes").glob("crash-*.json")) == []
        assert list((tmp_path / "crashes").glob("faulthandler-*.log")) == []
        assert wire.adapter.wait_until(lambda: len(wire.adapter.messages("cmd/stop")) >= 3)
        requests = wire.adapter.messages("control/request")
        assert [r.action for r in requests] == [pb.ControlRequest.ACTION_RELEASE]
    finally:
        wire.close()


def test_no_robot_opens_the_new_connection_dialog_and_cancel_exits_0(tmp_path):
    from PyQt6.QtGui import QImage

    env = dict(os.environ, QT_QPA_PLATFORM="offscreen", ROBO_CRASH_DIR=str(tmp_path / "crashes"),
               PYTHONPATH=os.pathsep.join([str(ROOT), str(ROOT / "build" / "gen" / "py")]))
    shot = tmp_path / "chooser.png"
    proc = subprocess.run([sys.executable, "-m", "robo.console", "--screenshot", str(shot), "--screenshot-after", "1",
                           "--exit-after", "2"], env=env, cwd=ROOT, capture_output=True, text=True, timeout=40)
    assert proc.returncode == 0, proc.stderr                       # --exit-after cancels the dialog
    assert "Traceback" not in proc.stderr, proc.stderr
    img = QImage(str(shot))
    assert (img.width(), img.height()) == (900, 520)                # the dialog, not a console window
    assert list((tmp_path / "crashes").glob("crash-*.json")) == []
    half = subprocess.run([sys.executable, "-m", "robo.console", "--robot", "rover"], env=env, cwd=ROOT,
                          capture_output=True, text=True, timeout=40)
    assert half.returncode == 2 and "go together" in half.stderr
