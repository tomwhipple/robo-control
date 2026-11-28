"""Crash reporting: stop first, record, fingerprint, scrub, file through gh (faked) only with a GitHub remote."""
import json
import os
import subprocess
import sys
import textwrap
import threading
from pathlib import Path

import pytest

from robo import crash

ROOT = Path(__file__).resolve().parent.parent
pytestmark = pytest.mark.timeout(60)


@pytest.fixture
def hooks(tmp_path, monkeypatch):
    """crash.install() for one test, with the interpreter's hooks restored afterwards."""
    saved = (sys.excepthook, threading.excepthook, dict(crash._cfg))
    monkeypatch.setenv("ROBO_CRASH_DIR", str(tmp_path / "crashes"))
    yield tmp_path / "crashes"
    crash.uninstall()
    sys.excepthook, threading.excepthook = saved[0], saved[1]
    crash._cfg.clear()
    crash._cfg.update(saved[2])


def raise_from(src: str, filename: str = "/somewhere/module_x.py"):
    ns: dict = {}
    exec(compile(src, filename, "exec"), ns)
    try:
        ns["outer"]()
    except Exception:
        return sys.exc_info()
    raise AssertionError("did not raise")


SRC_A = """
def inner(v):
    return 1 / v
def outer():
    return inner(0)
"""
SRC_B = """


def inner(value):
    x = 3
    return x / (value - value)


def outer():
    y = 42
    return inner(y)
"""


def test_fingerprint_ignores_lines_and_values():
    a, b = raise_from(SRC_A), raise_from(SRC_B)
    fa = crash.fingerprint(a[0], crash.call_path(a[2]))
    fb = crash.fingerprint(b[0], crash.call_path(b[2]))
    assert fa == fb
    c = raise_from(SRC_A.replace("inner", "other"))
    assert crash.fingerprint(c[0], crash.call_path(c[2])) != fa
    d = raise_from(SRC_A, "/elsewhere/module_y.py")
    assert crash.fingerprint(d[0], crash.call_path(d[2])) != fa


def test_scrub_home():
    home = str(Path.home())
    assert crash.scrub(f'File "{home}/code/x.py", line 3') == 'File "~/code/x.py", line 3'


def test_on_crash_runs_before_the_record(hooks):
    seen = []

    def on_crash():
        seen.append(list(hooks.glob("crash-*.json")))

    notified = []
    crash.install("test", on_crash, robot_id="rover", session_id=lambda: "s-1", notify=notified.append,
                  file_issues=False)
    try:
        raise ValueError("boom 123")
    except ValueError:
        sys.excepthook(*sys.exc_info())
    assert seen == [[]]
    records = list(hooks.glob("crash-*.json"))
    assert len(records) == 1
    rec = json.loads(records[0].read_text())
    assert rec["type"] == "ValueError" and rec["message"] == "boom 123"
    assert rec["robot_id"] == "rover" and rec["session_id"] == "s-1" and rec["commit"]
    assert rec["function"] == "test_on_crash_runs_before_the_record"
    assert notified and notified[0]["fingerprint"] == rec["fingerprint"]


def test_on_crash_failure_does_not_stop_recording(hooks):
    def bad():
        raise RuntimeError("stop path broke")

    crash.install("test", bad, file_issues=False)
    try:
        {}["missing"]
    except KeyError:
        sys.excepthook(*sys.exc_info())
    assert len(list(hooks.glob("crash-*.json"))) == 1


def test_thread_exception_is_recorded(hooks):
    calls = []
    crash.install("test", lambda: calls.append("stop"), file_issues=False)
    t = threading.Thread(target=lambda: 1 / 0, name="worker")
    t.start()
    t.join()
    rec = json.loads(next(hooks.glob("crash-*.json")).read_text())
    assert calls == ["stop"] and rec["thread"] == "worker" and rec["type"] == "ZeroDivisionError"


def test_qt_slot_exception_does_not_kill_the_process(tmp_path):
    script = tmp_path / "slot.py"
    script.write_text(textwrap.dedent("""
        import sys
        from PyQt6.QtCore import QTimer
        from PyQt6.QtWidgets import QApplication
        from robo import crash
        order = []
        crash.install("slot-test", lambda: order.append("on_crash"), file_issues=False,
                      notify=lambda r: order.append("notify"))
        app = QApplication([])
        def slot():
            raise RuntimeError("in a slot")
        QTimer.singleShot(0, slot)
        QTimer.singleShot(0, slot)
        QTimer.singleShot(400, app.quit)
        code = app.exec()
        print("alive", order)
        crash.uninstall()
        sys.exit(code)
    """))
    env = dict(os.environ, QT_QPA_PLATFORM="offscreen", ROBO_CRASH_DIR=str(tmp_path / "crashes"),
               PYTHONPATH=os.pathsep.join([str(ROOT), str(ROOT / "build" / "gen" / "py")]))
    proc = subprocess.run([sys.executable, str(script)], env=env, capture_output=True, text=True, timeout=30)
    assert proc.returncode == 0, proc.stderr
    assert "alive ['on_crash', 'notify', 'on_crash', 'notify']" in proc.stdout
    records = [json.loads(p.read_text()) for p in (tmp_path / "crashes").glob("crash-*.json")]
    assert len(records) == 2 and {r["function"] for r in records} == {"slot"}
    assert len({r["fingerprint"] for r in records}) == 1


# -- filing -----------------------------------------------------------------------------------------
@pytest.fixture
def fake_gh(tmp_path):
    log = tmp_path / "gh.log"
    gh = tmp_path / "bin" / "gh"
    gh.parent.mkdir()
    gh.write_text(textwrap.dedent(f"""\
        #!{sys.executable}
        import json, sys
        body = sys.stdin.read() if "--body-file" in sys.argv else ""
        with open({str(log)!r}, "a") as f:
            f.write(json.dumps({{"argv": sys.argv[1:], "stdin": body}}) + "\\n")
        if sys.argv[1:3] == ["issue", "create"]:
            print("https://github.com/example/robo-control/issues/7")
    """))
    gh.chmod(0o755)
    return gh, log


def make_repo(path: Path, remote: str | None) -> Path:
    path.mkdir()
    subprocess.run(["git", "init", "-q", str(path)], check=True)
    if remote:
        subprocess.run(["git", "-C", str(path), "remote", "add", "origin", remote], check=True)
    return path


def publish_a_commit(repo: Path) -> str:
    """A commit in `repo` that is on its remote's default branch; returns the hash."""
    git = ["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@example.invalid"]
    subprocess.run([*git, "commit", "-q", "--allow-empty", "-m", "c"], check=True)
    head = subprocess.run([*git, "rev-parse", "HEAD"], check=True, capture_output=True, text=True).stdout.strip()
    subprocess.run([*git, "update-ref", "refs/remotes/origin/main", head], check=True)
    return head


def write_records(directory: Path, n: int, commit: str = "unknown") -> None:
    for i in range(n):
        info = raise_from(SRC_A, f"{Path.home()}/code/robo-control/robo/thing.py")
        rec = crash.build_record(*info)
        rec["time"] = f"2026-11-27T10:00:0{i}"
        rec["commit"] = commit
        crash.write_record(rec, directory)


def test_no_github_remote_is_a_noop(tmp_path, fake_gh):
    gh, log = fake_gh
    repo = make_repo(tmp_path / "repo", None)
    d = tmp_path / "crashes"
    write_records(d, 2)
    summary = crash.file_new_crashes(d, repo, gh=str(gh))
    assert summary["queued"] == 2 and summary["filed"] == 0 and summary["remote"] is None
    assert not log.exists()
    assert not (d / crash.INDEX).exists()


def test_files_new_fingerprint_once_then_counts(tmp_path, fake_gh):
    gh, log = fake_gh
    repo = make_repo(tmp_path / "repo", "git@github.com:example/robo-control.git")
    head = publish_a_commit(repo)
    d = tmp_path / "crashes"
    write_records(d, 1, head)
    s1 = crash.file_new_crashes(d, repo, gh=str(gh))
    assert s1["filed"] == 1 and s1["queued"] == 0
    write_records(d, 1, head)
    s2 = crash.file_new_crashes(d, repo, gh=str(gh))
    assert s2["filed"] == 0 and s2["counted"] == 1
    assert crash.file_new_crashes(d, repo, gh=str(gh))["queued"] == 0     # nothing re-filed
    calls = [json.loads(line) for line in log.read_text().splitlines()]
    assert [c["argv"][:2] for c in calls] == [["issue", "create"], ["issue", "comment"]]
    create = calls[0]
    title = create["argv"][create["argv"].index("--title") + 1]
    assert title.startswith("[crash] ZeroDivisionError in inner (")
    assert str(Path.home()) not in create["stdin"] and "~/code/robo-control/robo/thing.py" in create["stdin"]
    index = json.loads((d / crash.INDEX).read_text())
    (entry,) = index["fingerprints"].values()
    assert entry["count"] == 2 and entry["issue"].endswith("/issues/7")


@pytest.mark.parametrize("kind", ["unknown", "dirty", "unpushed"])
def test_a_crash_from_unpublished_code_is_never_filed(tmp_path, fake_gh, kind):
    """A development worktree, uncommitted changes or a scratch copy must not open a public issue."""
    gh, log = fake_gh
    repo = make_repo(tmp_path / "repo", "git@github.com:example/robo-control.git")
    head = publish_a_commit(repo)
    if kind == "unpushed":
        git = ["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@example.invalid"]
        subprocess.run([*git, "commit", "-q", "--allow-empty", "-m", "local only"], check=True)
        commit = subprocess.run([*git, "rev-parse", "HEAD"], check=True, capture_output=True, text=True).stdout.strip()
    else:
        commit = {"unknown": "unknown", "dirty": head + "-dirty"}[kind]
    d = tmp_path / "crashes"
    write_records(d, 2, commit)
    summary = crash.file_new_crashes(d, repo, gh=str(gh))
    assert summary["filed"] == 0 and summary["skipped"] == 2 and summary["queued"] == 0
    assert not log.exists()
    assert len(list(d.glob(crash.RECORD_GLOB))) == 2      # the records stay on disk
    assert crash.file_new_crashes(d, repo, gh=str(gh))["skipped"] == 0   # and are not looked at again


def test_filing_runs_in_the_background(tmp_path, fake_gh):
    gh, _ = fake_gh
    repo = make_repo(tmp_path / "repo", None)
    t = crash.file_new_crashes_async(tmp_path / "crashes", repo, gh=str(gh))
    assert isinstance(t, threading.Thread) and t.daemon
    t.join(10)
