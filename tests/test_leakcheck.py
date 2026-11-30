"""A test run fails if a process it started is still alive at its end (robo.testing.leakcheck), and a stack
started with robo.testing.procs is gone, grandchildren too, once stopped or timed out (#66)."""
import os
import signal
import subprocess
import sys
import textwrap
import time
from pathlib import Path

import pytest

from robo.testing import procs

pytestmark = pytest.mark.timeout(120)
REPO = Path(__file__).resolve().parents[1]

# A parent that starts a long-lived child and reports its pid, the shape of the launcher and its logger.
PARENT = textwrap.dedent("""
    import subprocess, sys, time
    child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(600)"])
    print(child.pid, flush=True)
    time.sleep(600)
""")


def running(pid: int) -> bool:
    """The process exists and is not a zombie (a killed orphan stays one until init reaps it)."""
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    stat = subprocess.run(["ps", "-o", "stat=", "-p", str(pid)], capture_output=True, text=True).stdout.strip()
    return bool(stat) and not stat.startswith("Z")


def wait_gone(pid: int, timeout: float = 10.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if not running(pid):
            return True
        time.sleep(0.05)
    return False


def test_stop_kills_what_the_leader_started():
    p = procs.popen([sys.executable, "-c", PARENT], stdout=subprocess.PIPE, text=True)
    child = int(p.stdout.readline())
    assert running(child)
    procs.stop(p, signal.SIGTERM, timeout=5)   # SIGTERM kills the parent at once; its child would be orphaned
    assert wait_gone(child), "the child outlived the stopped parent"


def test_run_kills_the_group_on_timeout():
    with pytest.raises(subprocess.TimeoutExpired) as exc:
        procs.run([sys.executable, "-c", PARENT], timeout=3, capture_output=True, text=True)
    child = int(exc.value.stdout.split()[0])
    assert wait_gone(child), "the child outlived the timed-out run"


def test_a_leaked_process_fails_the_run_and_is_killed(tmp_path):
    (tmp_path / "test_leaky.py").write_text(textwrap.dedent("""
        import os, subprocess, sys
        def test_leaks():  # a process in a session of its own, so only the end-of-run check can find it
            p = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(600)"], start_new_session=True)
            open(os.environ["LEAKED_PID_FILE"], "w").write(str(p.pid))
    """))
    (tmp_path / "test_clean.py").write_text(textwrap.dedent("""
        import subprocess, sys
        def test_clean():
            subprocess.run([sys.executable, "-c", "pass"], check=True)
    """))
    env = dict(os.environ, LEAKED_PID_FILE=str(tmp_path / "leaked.pid"),
               PYTHONPATH=os.pathsep.join([str(REPO), str(REPO / "build" / "gen" / "py")]))
    env.pop("PYTEST_ADDOPTS", None)

    def pytest_run(test_file: str, workers: list[str]) -> subprocess.CompletedProcess:
        return procs.run([sys.executable, "-m", "pytest", "-q", "-p", "robo.testing.leakcheck", "-p",
                          "no:cacheprovider", *workers, "--basetemp", str(tmp_path / "bt"), test_file],
                         cwd=tmp_path, env=env, capture_output=True, text=True, timeout=90)

    clean = pytest_run("test_clean.py", ["-p", "no:xdist"])
    assert clean.returncode == 0, clean.stdout + clean.stderr

    for workers in (["-p", "no:xdist"], ["-n", "2"]):
        out = pytest_run("test_leaky.py", workers)
        leaked = int((tmp_path / "leaked.pid").read_text())
        text = out.stdout + out.stderr
        assert out.returncode == pytest.ExitCode.TESTS_FAILED, text
        assert "1 passed" in text and "still alive at its end" in text and f"pid {leaked}:" in text, text
        assert wait_gone(leaked, 5), f"{workers}: the leaked process was not killed"


def test_marked_lists_the_marked_process_only_and_never_its_environment():
    """On macOS the listing comes from `ps`, which inherits the mark itself and prints environments: neither
    the ps process nor any environment may come back."""
    mark = f"leaktest-{os.getpid()}-{time.monotonic_ns()}"
    env = dict(os.environ, ROBO_LEAK_MARK=mark, ROBO_LEAK_SECRET="do-not-print-me")
    child = procs.popen([sys.executable, "-c", "import time; time.sleep(600)"], env=env)
    os.environ["ROBO_LEAK_MARK"] = mark          # whatever `marked` starts inherits the mark, as in a real run
    try:
        found = procs.marked(mark, var="ROBO_LEAK_MARK")
        assert [pid for pid, _ in found] == [child.pid], found
        cmd = found[0][1]
        assert "time.sleep(600)" in cmd
        assert "do-not-print-me" not in cmd and "ROBO_LEAK_MARK" not in cmd
    finally:
        del os.environ["ROBO_LEAK_MARK"]
        procs.stop(child)
    assert procs.marked(mark, var="ROBO_LEAK_MARK") == []
