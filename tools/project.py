#!/usr/bin/env python3
"""The one prioritized issue list across the robot repos (a GitHub Project; project.json names it).

    tools/project.py sync                 add every open issue of the repos that is not on the list yet
    tools/project.py next [-n 10]         the open items in the order to take them
    tools/project.py set REPO#N P1        give an issue a priority (P0 do now ... P3 someday; none clears it)

Order: priority first (P0 before P3, unset last), then items already In Progress after the ones still
to start, then the older issue. Needs `gh` logged in with the `project` scope.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

CONFIG = Path(__file__).resolve().parent.parent / "project.json"


def gh(*args: str) -> str:
    out = subprocess.run(["gh", *args], capture_output=True, text=True)
    if out.returncode:
        sys.exit(f"gh {' '.join(args[:3])}…: {out.stderr.strip()}")
    return out.stdout


def load_config(path: Path = CONFIG) -> dict:
    return json.loads(path.read_text())


def project_items(cfg: dict) -> list[dict]:
    data = json.loads(gh("project", "item-list", str(cfg["number"]), "--owner", cfg["owner"],
                         "-L", "2000", "--format", "json"))
    return data["items"]


def open_issues(repo: str) -> list[dict]:
    return json.loads(gh("issue", "list", "--repo", repo, "--state", "open", "--limit", "1000",
                         "--json", "number,title,url"))


def missing(issues_by_repo: dict[str, list[dict]], items: list[dict]) -> list[dict]:
    """The open issues that are not on the list, oldest first within each repo."""
    have = {i["content"].get("url") for i in items if i.get("content")}
    return [dict(issue, repo=repo) for repo, issues in issues_by_repo.items()
            for issue in sorted(issues, key=lambda x: x["number"]) if issue["url"] not in have]


def ordered(items: list[dict], priorities: list[str], repo: str | None = None) -> list[dict]:
    """Open issues on the list, in the order to take them."""
    rows = []
    for item in items:
        content = item.get("content") or {}
        if content.get("type") != "Issue" or item.get("status") == "Done":
            continue
        if repo and not content.get("repository", "").endswith("/" + repo.split("/")[-1]):
            continue
        priority = item.get("priority") or ""
        rank = priorities.index(priority) if priority in priorities else len(priorities)
        rows.append((rank, item.get("status") == "In Progress", content.get("repository", ""),
                     content.get("number", 0), item))
    rows.sort(key=lambda r: (r[0], r[1], r[3], r[2]))
    return [r[4] for r in rows]


def cmd_sync(cfg: dict, args: argparse.Namespace) -> int:
    items = project_items(cfg)
    todo = missing({repo: open_issues(repo) for repo in cfg["repos"]}, items)
    for issue in todo:
        if not args.dry_run:
            gh("project", "item-add", str(cfg["number"]), "--owner", cfg["owner"], "--url", issue["url"])
        print(f"{'would add' if args.dry_run else 'added'}  {issue['repo'].split('/')[-1]}#{issue['number']}  {issue['title']}")
    print(f"{len(todo)} added, {len(items)} already on the list: {cfg['url']}")
    return 0


def cmd_next(cfg: dict, args: argparse.Namespace) -> int:
    rows = ordered(project_items(cfg), cfg["priorities"], args.repo)
    if args.json:
        print(json.dumps([{"repo": i["content"]["repository"], "number": i["content"]["number"],
                           "title": i["content"]["title"], "url": i["content"]["url"],
                           "priority": i.get("priority") or None, "status": i.get("status") or None}
                          for i in rows[:args.n]], indent=2))
        return 0
    for item in rows[:args.n]:
        c = item["content"]
        ref = f"{c['repository'].split('/')[-1]}#{c['number']}"
        print(f"{item.get('priority') or '--':3} {item.get('status') or '':12} {ref:20} {c['title']}")
    unset = sum(1 for i in rows if not i.get("priority"))
    print(f"{len(rows)} open, {unset} without a priority: {cfg['url']}")
    return 0


def cmd_set(cfg: dict, args: argparse.Namespace) -> int:
    repo, _, number = args.issue.partition("#")
    if not number.isdigit():
        sys.exit("expected REPO#N, for example robo-control#32")
    full = next((r for r in cfg["repos"] if r.split("/")[-1] == repo.split("/")[-1]), None)
    if not full:
        sys.exit(f"unknown repo '{repo}': {', '.join(r.split('/')[-1] for r in cfg['repos'])}")
    item = next((i for i in project_items(cfg) if (i.get("content") or {}).get("repository") == full
                 and i["content"].get("number") == int(number)), None)
    if not item:
        sys.exit(f"{args.issue} is not on the list: run `tools/project.py sync`")
    fields = json.loads(gh("project", "field-list", str(cfg["number"]), "--owner", cfg["owner"], "--format", "json"))
    field = next(f for f in fields["fields"] if f["name"] == "Priority")
    project_id = json.loads(gh("project", "view", str(cfg["number"]), "--owner", cfg["owner"], "--format", "json"))["id"]
    base = ["project", "item-edit", "--id", item["id"], "--project-id", project_id, "--field-id", field["id"]]
    if args.priority.lower() == "none":
        gh(*base, "--clear")
    else:
        option = next((o for o in field["options"] if o["name"] == args.priority.upper()), None)
        if not option:
            sys.exit(f"priority must be one of {', '.join(cfg['priorities'])} or none")
        gh(*base, "--single-select-option-id", option["id"])
    print(f"{args.issue}: priority {args.priority}")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("sync", help="add open issues that are not on the list")
    s.add_argument("--dry-run", action="store_true")
    n = sub.add_parser("next", help="open items in the order to take them")
    n.add_argument("-n", type=int, default=15)
    n.add_argument("--repo", help="only this repo (name, e.g. rover-bot)")
    n.add_argument("--json", action="store_true")
    p = sub.add_parser("set", help="set an issue's priority")
    p.add_argument("issue", metavar="REPO#N")
    p.add_argument("priority", metavar="P0|P1|P2|P3|none")
    args = ap.parse_args(argv)
    cfg = load_config()
    return {"sync": cmd_sync, "next": cmd_next, "set": cmd_set}[args.cmd](cfg, args)


if __name__ == "__main__":
    sys.exit(main())
