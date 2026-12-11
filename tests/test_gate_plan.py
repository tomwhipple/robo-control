"""tools/gate_plan.py: which gates a push needs (robo-control#155). The rule is conservative: only a diff of
documents alone skips the simulator gates."""
import importlib.util
import subprocess
import sys
from pathlib import Path

import pytest

TOOL = Path(__file__).resolve().parent.parent / "tools" / "gate_plan.py"
spec = importlib.util.spec_from_file_location("gate_plan", TOOL)
gate_plan = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gate_plan)

GATES = ["host", "pytest", "wander-test", "playback-test", "parity-test"]


def test_documents_alone_skip_the_simulator_gates_and_say_so():
    run, rule, skipped = gate_plan.plan(["docs/gate-cost.md", "README.md", "docs/img/a.png",
                                         "tools/tracked_images.tsv"], GATES)
    assert run == ["host", "pytest"]
    assert skipped == ["wander-test", "playback-test", "parity-test"]
    assert rule.startswith("docs-only") and "4 changed" in rule


@pytest.mark.parametrize("changed", [
    ["docs/a.md", "robo/launch.py"],               # one code file among documents
    ["tests/test_x.py"],
    ["docs/a.md", "mk/test.mk"],
    ["Makefile"],
    ["requirements.txt"],
    ["docs/../robo/launch.py"],                     # a path that climbs out of docs/
    ["/etc/passwd.md"],                             # an absolute path is no document
    ["tools/prepush.sh"],
    ["notes.md.py"],
    ["tools/NOTES.md"],                             # Markdown outside docs/ and the root: not recognised
    ["robo/README.md"], ["core/notes.md"], ["schemas/robo.proto"], ["schemas/NOTES.md"],
    ["docs/gate-slots.patch"],                      # a file type under docs/ the rule has no entry for
    ["docs/data.json"], ["docs/new/x.py"],
    ["newdir/file.txt"], ["AGENTS.md", "newdir/file.txt"],
    ["mk/test.mk"], ["tools/prepush.sh"], ["tools/gate_plan.py"], ["robots.json"], ["project.json"],
    ["docs/a.md", "lab/x.sh"],
])
def test_anything_that_is_not_a_document_runs_every_gate(changed):
    run, rule, skipped = gate_plan.plan(changed, GATES)
    assert run == GATES and skipped == []
    assert rule.startswith("full")


@pytest.mark.parametrize("changed", [None, [], [""]])
def test_a_diff_that_cannot_be_read_or_is_empty_runs_every_gate(changed):
    run, rule, skipped = gate_plan.plan(changed, GATES)
    assert run == GATES and skipped == [] and rule.startswith("full")


def test_a_gate_list_without_simulator_gates_is_unchanged():
    run, _rule, skipped = gate_plan.plan(["docs/a.md"], ["host", "pytest"])
    assert run == ["host", "pytest"] and skipped == []


def git(repo, *args):
    subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", *args], cwd=repo, check=True,
                   capture_output=True, text=True)


def test_the_diff_is_read_from_git_and_a_move_out_of_code_counts(tmp_path):
    git(tmp_path, "init", "-q", "-b", "main")
    (tmp_path / "robo").mkdir()
    (tmp_path / "docs").mkdir()
    (tmp_path / "robo" / "a.py").write_text("x = 1\n")
    (tmp_path / "docs" / "a.md").write_text("a\n")
    git(tmp_path, "add", ".")
    git(tmp_path, "commit", "-q", "-m", "base")
    git(tmp_path, "branch", "base")
    (tmp_path / "docs" / "a.md").write_text("b\n")
    git(tmp_path, "commit", "-q", "-am", "docs")

    def ask(*extra):
        return subprocess.run([sys.executable, str(TOOL), "--base", "base", *extra, *GATES], cwd=tmp_path,
                              capture_output=True, text=True)

    r = ask()
    assert r.stdout.split() == ["host", "pytest"], r
    assert "rule: docs-only" in r.stderr and "skipped: wander-test playback-test parity-test" in r.stderr
    git(tmp_path, "mv", "robo/a.py", "docs/moved.md")        # code leaves robo/: not a docs-only push
    git(tmp_path, "commit", "-q", "-m", "move")
    r = ask()
    assert r.stdout.split() == GATES, r
    assert r.stderr.startswith("rule: full")


def test_a_base_that_does_not_exist_runs_every_gate(tmp_path):
    git(tmp_path, "init", "-q", "-b", "main")
    r = subprocess.run([sys.executable, str(TOOL), "--base", "nowhere", *GATES], cwd=tmp_path,
                       capture_output=True, text=True)
    assert r.stdout.split() == GATES and "rule: full" in r.stderr
