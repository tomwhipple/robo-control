"""What the launcher can express in a robot's `launch.sim` recipe (docs/interfaces.md §3): per-process environment, directories
made first, readiness by file, by log line, a second recipe for tests, and the camera URL a console on another host uses
(robo-control#153)."""
from __future__ import annotations

import sys
import time
from pathlib import Path

import pytest

from robo import launch
from robo.endpoints import reachable_url


def recipe(tmp_path: Path) -> dict:
    """Two processes of a made-up robot: `first` prints a line after a moment and leaves a file; `second` writes its environment."""
    first = tmp_path / "first.py"
    first.write_text("import pathlib, sys, time\n"
                     "time.sleep(0.6)\n"
                     "pathlib.Path(sys.argv[1]).write_text('x')\n"
                     "print('first: bus on, pose published', flush=True)\n"
                     "time.sleep(60)\n")
    second = tmp_path / "second.py"
    second.write_text("import os, pathlib, sys, time\n"
                      "pathlib.Path(sys.argv[1]).write_text(os.environ['MAPPER_CONF'] + '|' + os.environ['ROBO_ZENOH_CONNECT'])\n"
                      "time.sleep(60)\n")
    return {"id": "bot", "launch": {
        "sim": [
            {"name": "first", "cmd": ["{python}", str(first), "{run_dir}/first.flag"],
             "ready_file": ["{run_dir}/first.flag"], "ready_log": "bus on"},
            {"name": "second", "env": {"MAPPER_CONF": "{repo}/sim/x.conf"}, "mkdir": ["{run_dir}/maps/deep"],
             "cmd": ["{python}", str(second), "{run_dir}/second.env"]},
        ],
        "sim_core": [{"name": "only", "cmd": ["{python}", str(first), "{run_dir}/only.flag"]}],
    }}


def test_the_core_recipe_is_used_only_when_asked_for_and_there_is_one(tmp_path):
    d = recipe(tmp_path)
    assert [s["name"] for s in launch.sim_specs(d)] == ["first", "second"]
    assert [s["name"] for s in launch.sim_specs(d, core=True)] == ["only"]
    del d["launch"]["sim_core"]
    assert [s["name"] for s in launch.sim_specs(d, core=True)] == ["first", "second"]


def test_a_process_gets_its_environment_its_directories_and_starts_when_the_one_before_is_ready(tmp_path):
    d = recipe(tmp_path)
    run = launch.Run(tmp_path)
    try:
        started = time.monotonic()
        env = launch.start_sim(run, d, tmp_path, {"ROBO_NS": "t"}, {"python": sys.executable, "run_dir": str(tmp_path),
                                                                   "repo": "/the/repo"}, {})
        # `second` started only after `first` said it was ready (its file and its log line, 0.6 s in)
        assert time.monotonic() - started >= 0.5
        assert (tmp_path / "first.flag").exists()
        assert (tmp_path / "maps" / "deep").is_dir()
        deadline = time.monotonic() + 15
        while not (tmp_path / "second.env").exists() and time.monotonic() < deadline:
            time.sleep(0.05)
        conf, connect = (tmp_path / "second.env").read_text().split("|")
        assert conf == "/the/repo/sim/x.conf"
        assert connect == env["ROBO_ZENOH_CONNECT"] and connect.startswith("tcp/127.0.0.1:")
    finally:
        run.stop_all()


def test_a_recipe_written_for_the_old_launcher_still_runs(tmp_path):
    """The order launcher first, recipe second is safe: a `launch.sim` with only the keys the old launcher knew (name, cmd,
    bus, ready_file as one string, {port:...}, {run_dir}) starts unchanged, in order, and without --core."""
    script = tmp_path / "twin.py"
    script.write_text("import pathlib, sys, time\npathlib.Path(sys.argv[1]).write_text('x')\ntime.sleep(60)\n")
    d = {"id": "bot", "launch": {"sim": [
        {"name": "twin", "cmd": ["{python}", str(script), "{run_dir}/ready", "--port", "{port:camera}"],
         "ready_file": "{run_dir}/ready"}]}}
    assert [s["name"] for s in launch.sim_specs(d)] == ["twin"]
    run = launch.Run(tmp_path)
    try:
        env = launch.start_sim(run, d, tmp_path, {"ROBO_NS": "t"}, {"python": sys.executable, "run_dir": str(tmp_path)}, {})
        assert (tmp_path / "ready").exists()
        assert env["ROBO_ZENOH_CONNECT"].startswith("tcp/127.0.0.1:")
        assert all(proc.poll() is None for _name, proc in run.procs)
    finally:
        run.stop_all()


def test_a_log_line_that_never_comes_is_a_failure_that_says_what_was_waited_for(tmp_path):
    d = {"id": "bot", "launch": {"sim": [{"name": "quiet", "cmd": ["{python}", "-c", "import time; time.sleep(60)"],
                                          "ready_log": "bus on", "ready_timeout_s": 1.0}]}}
    run = launch.Run(tmp_path)
    try:
        with pytest.raises(RuntimeError, match="timed out waiting for quiet .*bus on"):
            launch.start_sim(run, d, tmp_path, {"ROBO_NS": "t"}, {"python": sys.executable, "run_dir": str(tmp_path)}, {})
    finally:
        run.stop_all()


def test_the_camera_url_of_a_simulator_on_another_host_is_on_that_host():
    url = "http://127.0.0.1:50061/mast.mjpg"
    assert reachable_url(url, ["tcp/192.168.2.5:7449"]) == "http://192.168.2.5:50061/mast.mjpg"
    assert reachable_url(url, ["tcp/mira.local:7449", "tcp/10.0.0.2:1"]) == "http://mira.local:50061/mast.mjpg"
    assert reachable_url("http://[::1]:8/x", ["tcp/[fd00::2]:7449"]) == "http://[fd00::2]:8/x"
    # on the adapter's own machine, or announced at a real host, or with nothing to say, it is the URL as announced
    assert reachable_url(url, ["tcp/127.0.0.1:7449"]) == url
    assert reachable_url(url, []) == url
    assert reachable_url("http://rover.local:8080/mast.mjpg", ["tcp/192.168.2.5:7449"]) == "http://rover.local:8080/mast.mjpg"
