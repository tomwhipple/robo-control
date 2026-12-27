"""The pre-push hook (.githooks/pre-push) gates the worktree being pushed (robo-control#244): a real `git push` in a
temporary repository, with stand-ins for the gate, so no gate runs."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

HOOK = Path(__file__).resolve().parents[1] / ".githooks" / "pre-push"


def script(path: Path, body: str) -> Path:
    path.write_text("#!/bin/sh\n" + body)
    path.chmod(0o755)
    return path


@pytest.mark.parametrize("hooks_path", ["absolute", "relative"])
@pytest.mark.parametrize("route", ["wrapper", "make"])
def test_a_push_from_a_second_worktree_gates_that_worktree(tmp_path, route, hooks_path):
    """`wrapper`: the lab server's (ROBO_GATE names it). `make`: elsewhere, `make prepush`."""
    tmp = tmp_path.resolve()
    main, second, remote, bin_dir, record = (tmp / n for n in ("main", "second", "remote.git", "bin", "record"))
    # No GIT_*: under the pre-push hook an inherited GIT_DIR would make every git here act on the real repository.
    env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_") and k != "ROBO_GATE"}
    env.update(HOME=str(tmp), GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
               PATH=f"{bin_dir}{os.pathsep}{env['PATH']}")
    bin_dir.mkdir()
    # What the gate was given: its directory, its arguments and any GIT_* left in its environment.
    says = f'{{ pwd -P; echo "$*"; env | grep "^GIT_" || true; }} > "{record}"\n'
    if route == "wrapper":
        env["ROBO_GATE"] = str(script(bin_dir / "fake-robo-gate", says))
        script(bin_dir / "make", "exit 97\n")
    else:
        script(bin_dir / "hostname", "echo elsewhere\n")       # not the lab server, wherever this runs
        script(bin_dir / "make", says)

    def git(cwd: Path, *args: str) -> None:
        r = subprocess.run(["git", *args], cwd=cwd, env=env, capture_output=True, text=True, timeout=30)
        assert r.returncode == 0, f"git {' '.join(args)}: {r.stdout}{r.stderr}"

    git(tmp, "init", "-q", "--bare", str(remote))
    git(tmp, "init", "-q", "-b", "main", str(main))
    (main / ".githooks").mkdir()
    shutil.copy(HOOK, main / ".githooks" / "pre-push")
    git(main, "add", ".githooks")
    git(main, "-c", "user.name=t", "-c", "user.email=t@example.invalid", "commit", "-q", "-m", "hook")
    git(main, "worktree", "add", "-q", "-b", "second", str(second))
    git(main, "config", "core.hooksPath", str(main / ".githooks") if hooks_path == "absolute" else ".githooks")

    git(second, "push", "-q", str(remote), "second")

    args = f"-C {second} prepush" if route == "wrapper" else "prepush"
    assert record.read_text().splitlines() == [str(second), args]
