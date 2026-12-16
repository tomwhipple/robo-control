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


def test_an_optional_process_whose_program_is_not_built_here_is_left_out_and_said_so(tmp_path, capsys):
    """The rover's mapper, roverslam, is built on Linux only (rover-bot#203): on the Mac the simulator runs without it, and
    says so, instead of failing to start. Here "not built" is a program path that does not exist."""
    script = tmp_path / "twin.py"
    script.write_text("import pathlib, sys, time\npathlib.Path(sys.argv[1]).write_text('x')\ntime.sleep(60)\n")
    missing = tmp_path / "build" / "roverslam" / "roverslam"
    d = {"id": "bot", "launch": {"sim": [
        {"name": "twin", "cmd": ["{python}", str(script), "{run_dir}/ready"], "ready_file": "{run_dir}/ready"},
        {"name": "mapper", "optional": True, "ready_log": "bus on", "mkdir": ["{run_dir}/maps"],
         "cmd": ["{build}/roverslam/roverslam", "--maps-dir", "{run_dir}/maps"]}]}}
    run = launch.Run(tmp_path)
    try:
        launch.start_sim(run, d, tmp_path, {"ROBO_NS": "t"}, {"python": sys.executable, "run_dir": str(tmp_path),
                                                             "build": str(tmp_path / "build")}, {})
        assert [name for name, _ in run.procs] == ["twin"]
        assert run.left_out == {"mapper": f"roverslam is not built here: no {missing}"}
        assert not (tmp_path / "maps").exists()          # nothing of a left-out process is done
        assert "mapper: not available on this machine (roverslam is not built here" in capsys.readouterr().out
    finally:
        run.stop_all()


def test_an_optional_process_that_is_built_starts_and_one_not_marked_optional_is_never_left_out(tmp_path):
    prog = tmp_path / "mapper.py"
    prog.write_text("import time\nprint('bus on', flush=True)\ntime.sleep(60)\n")
    spec = {"name": "mapper", "optional": True, "cmd": ["{python}", str(prog)], "ready_log": "bus on"}
    run = launch.Run(tmp_path)
    try:
        launch.start_sim(run, {"id": "bot", "launch": {"sim": [spec]}}, tmp_path, {"ROBO_NS": "t"},
                         {"python": sys.executable, "run_dir": str(tmp_path)}, {})
        assert [name for name, _ in run.procs] == ["mapper"] and run.left_out == {}
    finally:
        run.stop_all()
    assert launch.left_out_why({"optional": True}, [str(tmp_path / "nothing")]).startswith("nothing is not built here")
    assert launch.left_out_why({}, [str(tmp_path / "nothing")]) == ""        # not optional: it fails as it always did
    assert launch.left_out_why({"optional": True}, ["roverslam"]) == ""      # no path: not the launcher's to judge


def test_the_camera_url_of_a_simulator_on_another_host_is_on_that_host():
    url = "http://127.0.0.1:50061/mast.mjpg"
    assert reachable_url(url, ["tcp/192.168.2.5:7449"]) == "http://192.168.2.5:50061/mast.mjpg"
    assert reachable_url(url, ["tcp/mira.local:7449", "tcp/10.0.0.2:1"]) == "http://mira.local:50061/mast.mjpg"
    assert reachable_url("http://[::1]:8/x", ["tcp/[fd00::2]:7449"]) == "http://[fd00::2]:8/x"
    # on the adapter's own machine, or announced at a real host, or with nothing to say, it is the URL as announced
    assert reachable_url(url, ["tcp/127.0.0.1:7449"]) == url
    assert reachable_url(url, []) == url
    assert reachable_url("http://rover.local:8080/mast.mjpg", ["tcp/192.168.2.5:7449"]) == "http://rover.local:8080/mast.mjpg"


def test_a_helper_that_ends_is_said_and_dropped_and_any_other_process_that_ends_stops_the_run(tmp_path, capsys):
    """The simulator's labeller is a helper: the simulator runs on without it (its model may be missing on that machine)."""
    run = launch.Run(tmp_path)
    try:
        run.start("labeller", [sys.executable, "-c", "print('no model'); raise SystemExit(2)"], {}, tmp_path)
        run.start("twin", [sys.executable, "-c", "import time; time.sleep(60)"], {}, tmp_path)
        run.helpers.add("labeller")
        run.procs[0][1].wait(10)
        run.check_alive()
        assert [n for n, _ in run.procs] == ["twin"]
        assert "labeller exited with code 2; the run goes on without it" in capsys.readouterr().err
        run.procs[0][1].kill()
        run.procs[0][1].wait(10)
        with pytest.raises(RuntimeError, match="twin exited"):
            run.check_alive()
    finally:
        run.stop_all()


def test_the_simulators_labeller_is_asked_for_by_flag_or_environment(monkeypatch):
    seen = {}

    class Stop(Exception):
        pass

    def fake_robot_repo(robot_id):
        seen["labeller"] = parsed["args"].labeller
        raise Stop

    parsed = {}
    real_parse = launch.argparse.ArgumentParser.parse_args

    def parse_args(self, argv=None, namespace=None):
        parsed["args"] = real_parse(self, argv, namespace)
        return parsed["args"]

    monkeypatch.setattr(launch.argparse.ArgumentParser, "parse_args", parse_args)
    monkeypatch.setattr(launch, "robot_repo", fake_robot_repo)
    monkeypatch.delenv(launch.LABELLER_ENV, raising=False)
    for argv, env, want in ((["--robot", "rover", "--sim"], None, False), (["--robot", "rover", "--sim", "--labeller"], None, True),
                            (["--robot", "rover", "--sim"], "1", True), (["--robot", "rover", "--sim", "--no-labeller"], "1", False)):
        if env is None:
            monkeypatch.delenv(launch.LABELLER_ENV, raising=False)
        else:
            monkeypatch.setenv(launch.LABELLER_ENV, env)
        with pytest.raises(Stop):
            launch.main(argv)
        assert seen["labeller"] is want, (argv, env)


# A process that ends with 75 asks to be started again (rover-bot's mapper, roverslam; the rover's systemd unit does it).
ASKS_TWICE = ("import pathlib, sys, time\n"
              "n = pathlib.Path(sys.argv[1])\n"
              "count = int(n.read_text()) if n.exists() else 0\n"
              "n.write_text(str(count + 1))\n"
              "print('start', count + 1, flush=True)\n"
              "if count < 2:\n"
              "    raise SystemExit(75)\n"
              "time.sleep(60)\n")


def starts(tmp_path: Path) -> str:
    f = tmp_path / "count"
    return f.read_text() if f.exists() else ""


@pytest.fixture
def quick_restart(monkeypatch):
    monkeypatch.setattr(launch, "RESTART_DELAY_S", 0.3)


def test_a_process_that_exits_75_is_started_again_while_the_run_waits_and_goes_on(tmp_path, quick_restart, capsys):
    run = launch.Run(tmp_path)
    try:
        run.start("mapper", [sys.executable, "-c", ASKS_TWICE, str(tmp_path / "count")], {}, tmp_path)
        run.start("twin", [sys.executable, "-c", "import time; time.sleep(60)"], {}, tmp_path)
        run.wait_for("the third start", lambda: run.log_text("mapper").count("start") == 3)
        run.check_alive()
        assert [n for n, _ in run.procs] == ["mapper", "twin"]            # in its place, not added
        assert run.procs[0][1].poll() is None
        assert run.log_text("mapper").splitlines() == ["start 1", "start 2", "start 3"]   # the log was appended to
        out = capsys.readouterr().out
        assert out.count("mapper exited with code 75 (asks to be started again); starting it again in 0.3 s") == 2
    finally:
        run.stop_all()
    assert all(proc.poll() is not None for _, proc in run.procs)         # stop_all stopped the restarted one


def test_the_wait_for_a_ready_file_survives_a_restart_and_the_restart_is_not_waited_for(tmp_path, quick_restart):
    run = launch.Run(tmp_path)
    try:
        run.start("mapper", [sys.executable, "-c", ASKS_TWICE, str(tmp_path / "count")], {}, tmp_path)
        run.wait_for("a file", lambda: starts(tmp_path) == "2")      # through the first restart
        run.wait_for("the last start", lambda: starts(tmp_path) == "3")
        run.check_alive()
    finally:
        run.stop_all()


def test_a_process_waiting_to_start_again_is_neither_failed_nor_dropped(tmp_path, monkeypatch):
    monkeypatch.setattr(launch, "RESTART_DELAY_S", 5.0)
    run = launch.Run(tmp_path)
    try:
        run.start("mapper", [sys.executable, "-c", "raise SystemExit(75)"], {}, tmp_path)
        run.procs[0][1].wait(10)
        assert run.restarts() == {"mapper"}
        assert run.restarts() == {"mapper"}                                # said once
        run.check_alive()                                                  # does not raise while it waits
        run.drop_ended(run.procs[0][1])
        run.drop_ended(None)                                               # nor does the console's loop drop it
        assert [n for n, _ in run.procs] == ["mapper"]
    finally:
        run.stop_all()


def test_the_no_console_loop_runs_on_through_restarts(tmp_path, quick_restart):
    """robo.launch --no-console is `while True: run.check_alive()`: the mapper's 75 does not end the launch."""
    run = launch.Run(tmp_path)
    try:
        run.start("mapper", [sys.executable, "-c", ASKS_TWICE, str(tmp_path / "count")], {}, tmp_path)
        deadline = time.monotonic() + 20
        while starts(tmp_path) != "3" and time.monotonic() < deadline:
            run.check_alive()
            time.sleep(0.05)
        assert starts(tmp_path) == "3"
        run.check_alive()
    finally:
        run.stop_all()


def test_a_process_that_keeps_asking_is_given_up_on_and_fails_like_any_other_ending(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(launch, "RESTART_DELAY_S", 0.05)
    run = launch.Run(tmp_path)
    try:
        run.start("mapper", [sys.executable, "-c", "raise SystemExit(75)"], {}, tmp_path)
        with pytest.raises(RuntimeError, match="mapper exited with code 75"):
            run.wait_for("never", lambda: False, timeout=20)
        err = capsys.readouterr()
        assert err.out.count("starting it again") == launch.RESTART_LIMIT
        assert f"{launch.RESTART_LIMIT} restarts in" in err.err
    finally:
        run.stop_all()


def test_another_exit_code_is_not_started_again(tmp_path, quick_restart, capsys):
    run = launch.Run(tmp_path)
    try:
        run.start("mapper", [sys.executable, "-c", "raise SystemExit(1)"], {}, tmp_path)
        run.procs[0][1].wait(10)
        with pytest.raises(RuntimeError, match="mapper exited with code 1"):
            run.check_alive()
        assert "starting it again" not in capsys.readouterr().out
    finally:
        run.stop_all()


def test_a_helper_that_exits_75_is_started_again_too(tmp_path, quick_restart):
    run = launch.Run(tmp_path)
    try:
        run.start("labeller", [sys.executable, "-c", ASKS_TWICE, str(tmp_path / "count")], {}, tmp_path)
        run.helpers.add("labeller")
        run.wait_for("the third start", lambda: run.log_text("labeller").count("start") == 3)
        assert [n for n, _ in run.procs] == ["labeller"]
    finally:
        run.stop_all()


def test_the_console_loop_restarts_a_process_that_exits_75_and_drops_any_other_that_ends(tmp_path, quick_restart, capsys):
    run = launch.Run(tmp_path)
    try:
        console = run.start("console", [sys.executable, "-c", "import time; time.sleep(60)"], {}, tmp_path, restartable=False)
        run.start("mapper", [sys.executable, "-c", ASKS_TWICE, str(tmp_path / "count")], {}, tmp_path)
        run.start("logger", [sys.executable, "-c", "raise SystemExit(3)"], {}, tmp_path)
        deadline = time.monotonic() + 20
        while starts(tmp_path) != "3" and time.monotonic() < deadline:
            run.drop_ended(console)
            time.sleep(0.05)
        run.drop_ended(console)
        assert starts(tmp_path) == "3"
        assert [n for n, _ in run.procs] == ["console", "mapper"]          # the logger was dropped, the mapper went on
        assert "warning: logger exited with code 3" in capsys.readouterr().err
    finally:
        run.stop_all()
