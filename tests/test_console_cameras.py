"""The external-cameras window: configuration and a live stream."""
import json

import pytest

from robo.console import cameras
from robo.testing import mjpeg_source

pytestmark = pytest.mark.timeout(60)


def test_camera_list_round_trips(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path))
    assert cameras.load_cameras() == {}
    cameras.save_cameras({"bench": "http://127.0.0.1:1/bench"})
    assert cameras.load_cameras() == {"bench": "http://127.0.0.1:1/bench"}
    (tmp_path / "cameras.json").write_text("not json")
    assert cameras.load_cameras() == {}
    (tmp_path / "cameras.json").write_text(json.dumps({"cameras": ["wrong shape"]}))
    assert cameras.load_cameras() == {}


def test_camera_argument_is_validated():
    assert cameras.parse_camera("bench=http://h:1/x") == ("bench", "http://h:1/x")
    for bad in ("bench", "=http://h/x", "bench=rtsp://h/x", "bench="):
        with pytest.raises(Exception):
            cameras.parse_camera(bad)


def test_window_shows_a_live_stream(qtbot, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBO_CONFIG_DIR", str(tmp_path))
    src = mjpeg_source.MjpegSource(mjpeg_source.test_pattern("bench")).start()
    try:
        win = cameras.build_window({"bench": src.url, "down": "http://127.0.0.1:9/none"})
        qtbot.addWidget(win)
        win.show()
        qtbot.waitUntil(lambda: win.views["bench"].image is not None, timeout=10000)
        assert win.views["bench"].status == "live"
        assert win.views["down"].image is None
        win.close()
    finally:
        src.close()
