"""Crash reporting (plan.md §3): every unhandled exception stops the robot first, then is recorded in
<checkout>/crashes/ and, once the repo has a GitHub remote, filed as an issue per new fingerprint.

    crash.install("console", on_crash=lambda: controller.shutdown("crash"), robot_id="rover", notify=...)

Covers the main thread, other threads and Qt slots (PyQt6 calls sys.excepthook for an exception in a
slot instead of aborting when a hook is installed); faulthandler covers crashes in native code, and its
dump becomes a record the next time an app starts.
"""
from __future__ import annotations

import datetime as dt
import faulthandler
import hashlib
import json
import os
import platform
import re
import subprocess
import sys
import threading
import traceback
from pathlib import Path
from types import TracebackType
from typing import Any, Callable

CHECKOUT = Path(__file__).resolve().parent.parent
RECORD_GLOB = "crash-*.json"
INDEX = "filed.json"

_cfg: dict[str, Any] = {}
_guard = threading.local()
_file_lock = threading.Lock()
_fault_file = None


def crash_dir() -> Path:
    return Path(os.environ.get("ROBO_CRASH_DIR") or _cfg.get("dir") or CHECKOUT / "crashes")


def _git(repo: Path, *args: str) -> str:
    try:
        out = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, timeout=5)
        return out.stdout.strip() if out.returncode == 0 else ""
    except (OSError, subprocess.SubprocessError):
        return ""


def checkout_commit(repo: Path = CHECKOUT) -> str:
    commit = _git(repo, "rev-parse", "HEAD")
    if commit and _git(repo, "status", "--porcelain", "--untracked-files=no"):
        commit += "-dirty"
    return commit or "unknown"


def scrub(text: str) -> str:
    """Home-directory paths become ~."""
    home = str(Path.home())
    return text.replace(home, "~") if home and home != "/" else text


def call_path(tb: TracebackType | None) -> list[tuple[str, str]]:
    return [(Path(f.filename).name, f.name) for f in traceback.extract_tb(tb)]


def fingerprint(exc_type: type, path: list[tuple[str, str]]) -> str:
    """Exception type and (file, function) call path: no line numbers, no values."""
    key = f"{exc_type.__module__}.{exc_type.__qualname__}|" + "|".join(f"{f}:{fn}" for f, fn in path)
    return hashlib.sha256(key.encode()).hexdigest()[:16]


def _session_id() -> str:
    sid = _cfg.get("session_id")
    try:
        return (sid() if callable(sid) else sid) or ""
    except Exception:
        return ""


def build_record(exc_type: type, exc: BaseException, tb: TracebackType | None, thread: str = "") -> dict:
    path = call_path(tb)
    now = dt.datetime.now(dt.timezone.utc)
    return {
        "time": now.isoformat(timespec="milliseconds"),
        "app": _cfg.get("app", ""),
        "type": exc_type.__qualname__,
        "module": exc_type.__module__,
        "message": str(exc),
        "traceback": "".join(traceback.format_exception(exc_type, exc, tb)),
        "fingerprint": fingerprint(exc_type, path),
        "function": path[-1][1] if path else "<module>",
        "file": path[-1][0] if path else "",
        "call_path": path,
        "commit": _cfg.get("commit") or checkout_commit(),
        "robot_id": _cfg.get("robot_id") or "",
        "session_id": _session_id(),
        "thread": thread or threading.current_thread().name,
        "pid": os.getpid(),
        "python": sys.version.split()[0],
        "platform": platform.platform(),
    }


def write_record(record: dict, directory: Path | None = None) -> Path:
    directory = directory or crash_dir()
    directory.mkdir(parents=True, exist_ok=True)
    stamp = dt.datetime.now().strftime("%Y%m%dT%H%M%S%f")
    n = 0
    while True:
        path = directory / f"crash-{stamp}-{record['fingerprint'][:8]}-{os.getpid()}-{n}.json"
        try:
            with open(path, "x") as f:
                f.write(json.dumps(record, indent=2))
            break
        except FileExistsError:
            n += 1
    record["path"] = str(path)
    return path


def handle(exc_type: type, exc: BaseException, tb: TracebackType | None, thread: str = "") -> dict | None:
    """Stop first, then record, then notify and file. Never raises."""
    if getattr(_guard, "active", False):
        return None
    _guard.active = True
    try:
        on_crash = _cfg.get("on_crash")
        if on_crash is not None:
            try:
                on_crash()
            except BaseException as err:  # the stop path must not take the handler down with it
                print(f"crash: on_crash failed: {err!r}", file=sys.stderr)
        record = None
        try:
            record = build_record(exc_type, exc, tb, thread)
            write_record(record)
        except Exception as err:
            print(f"crash: could not write the record: {err!r}", file=sys.stderr)
        traceback.print_exception(exc_type, exc, tb, file=sys.stderr)
        notify = _cfg.get("notify")
        if notify is not None and record is not None:
            try:
                notify(record)
            except Exception:
                pass
        if _cfg.get("file", True):
            file_new_crashes_async()
        return record
    finally:
        _guard.active = False


def _excepthook(exc_type: type, exc: BaseException, tb: TracebackType | None) -> None:
    if issubclass(exc_type, KeyboardInterrupt):
        sys.__excepthook__(exc_type, exc, tb)
        return
    handle(exc_type, exc, tb, threading.current_thread().name)


def _threadhook(args: threading.ExceptHookArgs) -> None:
    if args.exc_type is SystemExit:
        return
    handle(args.exc_type, args.exc_value, args.exc_traceback, args.thread.name if args.thread else "")


def _pid_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def collect_native_crashes(directory: Path | None = None) -> list[Path]:
    """Turn faulthandler dumps left by dead processes into crash records."""
    directory = directory or crash_dir()
    out = []
    for log in directory.glob("faulthandler-*.log"):
        try:
            pid = int(log.stem.split("-")[1])
        except (IndexError, ValueError):
            continue
        if pid == os.getpid() or _pid_alive(pid):
            continue
        text = log.read_text(errors="replace")
        log.unlink(missing_ok=True)
        if not text.strip():
            continue
        frames = re.findall(r'File "([^"]+)", line \d+ in (\S+)', text)
        path = [(Path(f).name, fn) for f, fn in frames]
        first = text.strip().splitlines()[0]
        record = {
            "time": dt.datetime.now(dt.timezone.utc).isoformat(timespec="milliseconds"),
            "app": _cfg.get("app", ""), "type": "NativeCrash", "module": "faulthandler", "message": first,
            "traceback": text, "fingerprint": fingerprint(type("NativeCrash", (), {}), path),
            "function": path[0][1] if path else "?", "file": path[0][0] if path else "", "call_path": path,
            "commit": _cfg.get("commit") or checkout_commit(), "robot_id": _cfg.get("robot_id") or "",
            "session_id": "", "thread": "", "pid": pid, "python": sys.version.split()[0],
            "platform": platform.platform(),
        }
        out.append(write_record(record, directory))
    return out


def install(app_name: str, on_crash: Callable[[], None] | None = None, *, robot_id: str = "",
            session_id: str | Callable[[], str] | None = None, notify: Callable[[dict], None] | None = None,
            directory: Path | None = None, file_issues: bool = True) -> None:
    global _fault_file
    _cfg.update(app=app_name, on_crash=on_crash, robot_id=robot_id, session_id=session_id, notify=notify,
                file=file_issues, commit=checkout_commit())
    if directory is not None:
        _cfg["dir"] = Path(directory)
    sys.excepthook = _excepthook
    threading.excepthook = _threadhook
    d = crash_dir()
    try:
        d.mkdir(parents=True, exist_ok=True)
        collect_native_crashes(d)
        _fault_file = open(d / f"faulthandler-{os.getpid()}.log", "w")
        faulthandler.enable(file=_fault_file, all_threads=True)
    except OSError as err:
        print(f"crash: faulthandler not enabled: {err!r}", file=sys.stderr)
    if file_issues:
        file_new_crashes_async()


def set_on_crash(fn: Callable[[], None] | None) -> None:
    _cfg["on_crash"] = fn


def set_notify(fn: Callable[[dict], None] | None) -> None:
    _cfg["notify"] = fn


def uninstall() -> None:
    """Remove a clean process's empty faulthandler file (call at exit)."""
    global _fault_file
    if _fault_file is not None:
        try:
            faulthandler.disable()
            _fault_file.close()
            p = Path(_fault_file.name)
            if p.exists() and p.stat().st_size == 0:
                p.unlink()
        except OSError:
            pass
        _fault_file = None


# -- filing -----------------------------------------------------------------------------------------
def github_remote(repo: Path = CHECKOUT) -> str | None:
    for line in _git(repo, "remote", "-v").splitlines():
        parts = line.split()
        if len(parts) >= 2 and "github.com" in parts[1]:
            return parts[1]
    return None


def issue_title(record: dict) -> str:
    return f"[crash] {record['type']} in {record['function']} ({record['fingerprint'][:8]})"


def issue_body(record: dict) -> str:
    return scrub(
        f"An unhandled exception in `{record.get('app', '')}`, recorded by robo/crash.py.\n\n"
        f"- time: {record['time']}\n- commit: {record.get('commit', '')}\n- robot: {record.get('robot_id', '')}\n"
        f"- session: {record.get('session_id', '')}\n- thread: {record.get('thread', '')}\n"
        f"- python: {record.get('python', '')} on {record.get('platform', '')}\n"
        f"- fingerprint: `{record['fingerprint']}`\n\n```\n{record['traceback']}\n```\n")


def _load_index(directory: Path) -> dict:
    try:
        return json.loads((directory / INDEX).read_text())
    except (OSError, ValueError):
        return {"fingerprints": {}, "processed": []}


def published(repo: Path, commit: str) -> bool:
    """True when `commit` is clean and on the remote's default branch: code other people run."""
    if not commit or commit == "unknown" or commit.endswith("-dirty"):
        return False
    refs = [_git(repo, "symbolic-ref", "-q", "refs/remotes/origin/HEAD"),
            "refs/remotes/origin/main", "refs/remotes/origin/master"]
    for ref in refs:
        if ref and subprocess.run(["git", "merge-base", "--is-ancestor", commit, ref], cwd=repo,
                                  capture_output=True).returncode == 0:
            return True
    return False


def file_new_crashes(directory: Path | None = None, repo: Path = CHECKOUT, gh: str = "gh") -> dict:
    """File a GitHub issue per new fingerprint; count (and comment on) known ones.

    Without a GitHub remote it does nothing and the records stay queued. A crash from code that is
    not on the remote's default branch (a development worktree, uncommitted changes, a scratch copy)
    is never filed: its record stays in the directory and is marked skipped.
    """
    directory = directory or crash_dir()
    records = sorted(directory.glob(RECORD_GLOB)) if directory.exists() else []
    summary = {"filed": 0, "counted": 0, "queued": 0, "skipped": 0, "remote": None}
    with _file_lock:
        index = _load_index(directory)
        pending = [p for p in records if p.name not in index["processed"]]
        summary["queued"] = len(pending)
        remote = github_remote(repo)
        summary["remote"] = remote
        if not remote or not pending:
            return summary
        for path in pending:
            try:
                record = json.loads(path.read_text())
            except (OSError, ValueError):
                index["processed"].append(path.name)
                continue
            if not published(repo, record.get("commit", "")):
                index["processed"].append(path.name)
                summary["queued"] -= 1
                summary["skipped"] += 1
                continue
            fp = record["fingerprint"]
            known = index["fingerprints"].get(fp)
            try:
                if known:
                    known["count"] = known.get("count", 1) + 1
                    if known.get("issue"):
                        subprocess.run([gh, "issue", "comment", known["issue"], "--body",
                                        f"Seen again at {record['time']} (commit {record.get('commit', '')}); "
                                        f"{known['count']} occurrences recorded."],
                                       cwd=repo, capture_output=True, text=True, timeout=60)
                    summary["counted"] += 1
                else:
                    out = subprocess.run([gh, "issue", "create", "--title", issue_title(record), "--body-file", "-"],
                                         input=issue_body(record), cwd=repo, capture_output=True, text=True,
                                         timeout=60)
                    if out.returncode != 0:
                        continue  # stays queued: try again next time
                    url = (out.stdout.strip().splitlines() or [""])[-1]
                    index["fingerprints"][fp] = {"issue": url, "count": 1, "title": issue_title(record)}
                    summary["filed"] += 1
            except (OSError, subprocess.SubprocessError):
                continue
            index["processed"].append(path.name)
            summary["queued"] -= 1
        (directory / INDEX).write_text(json.dumps(index, indent=2))
    return summary


def file_new_crashes_async(directory: Path | None = None, repo: Path = CHECKOUT, gh: str = "gh") -> threading.Thread:
    def run() -> None:
        try:
            file_new_crashes(directory, repo, gh)
        except Exception as err:
            print(f"crash: filing failed: {err!r}", file=sys.stderr)

    t = threading.Thread(target=run, name="crash-filing", daemon=True)
    t.start()
    return t
