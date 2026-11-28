"""The cross-repo issue list: which issues are missing from it, and the order to take them."""
import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location("project", Path(__file__).resolve().parent.parent / "tools" / "project.py")
project = importlib.util.module_from_spec(spec)
spec.loader.exec_module(project)

PRIORITIES = ["P0", "P1", "P2", "P3"]


def item(repo, number, priority=None, status="Todo", kind="Issue"):
    return {"id": f"I{repo}{number}", "status": status, **({"priority": priority} if priority else {}),
            "content": {"type": kind, "repository": f"o/{repo}", "number": number, "title": f"t{number}",
                        "url": f"https://github.com/o/{repo}/issues/{number}"}}


def refs(items):
    return [f"{i['content']['repository'].split('/')[-1]}#{i['content']['number']}" for i in items]


def test_missing_lists_open_issues_not_on_the_list_oldest_first():
    items = [item("a", 2)]
    issues = {"o/a": [{"number": 5, "title": "x", "url": "https://github.com/o/a/issues/5"},
                      {"number": 2, "title": "y", "url": "https://github.com/o/a/issues/2"},
                      {"number": 3, "title": "z", "url": "https://github.com/o/a/issues/3"}],
              "o/b": [{"number": 1, "title": "w", "url": "https://github.com/o/b/issues/1"}]}
    todo = project.missing(issues, items)
    assert [(t["repo"], t["number"]) for t in todo] == [("o/a", 3), ("o/a", 5), ("o/b", 1)]


def test_order_is_priority_then_not_started_then_age():
    items = [item("a", 9), item("b", 4, "P2"), item("a", 7, "P0", "In Progress"), item("b", 8, "P0"),
             item("a", 3, "P0"), item("a", 1, "P3"), item("b", 2)]
    assert refs(project.ordered(items, PRIORITIES)) == ["a#3", "b#8", "a#7", "b#4", "a#1", "b#2", "a#9"]


def test_done_items_and_pull_requests_are_left_out():
    items = [item("a", 1, "P0", "Done"), item("a", 2, "P0", kind="PullRequest"), item("a", 3, "P1"),
             {"id": "draft", "status": "Todo", "content": {"type": "DraftIssue", "title": "d"}}]
    assert refs(project.ordered(items, PRIORITIES)) == ["a#3"]


def test_one_repo_only_and_unknown_priority_sorts_last():
    items = [item("a", 1, "P1"), item("b", 2, "P0"), item("a", 3, "urgent")]
    assert refs(project.ordered(items, PRIORITIES, "a")) == ["a#1", "a#3"]
    assert refs(project.ordered(items, PRIORITIES, "o/b")) == ["b#2"]


def test_config_names_the_project_and_the_three_repos():
    cfg = project.load_config()
    assert cfg["number"] > 0 and cfg["owner"] and len(cfg["repos"]) == 3 and cfg["priorities"][0] == "P0"
