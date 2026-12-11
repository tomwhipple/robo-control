#!/usr/bin/env python3
"""Which pre-push gates a push needs: the rule applied, and what it skipped (robo-control#155).

    python3 tools/gate_plan.py [--base origin/main] <gate> [<gate> ...]

Prints the gates to run, one line, then a line `rule: <name>: <why>` and, when gates were skipped, a line
`skipped: <gates> (<why>)`; both go to stderr, so a script reads the first line alone. The decision is
`plan()`, a pure function of the changed paths.

One rule: a push whose diff against the base touches only documents (see is_document) skips the simulator gates
(wander-test, playback-test, parity-test): they run the simulated stack, and nothing in a document is read by
it. Everything else runs, host and pytest included, so a document that a test reads is still checked; and the
steps before the gates (common-rules, image-guard, generated, the robots' builds) are not this tool's to skip.
It fails safe: any file that is not a recognised document (a Makefile, mk/, tools/, schemas, anything under
robo/ or core/, a new directory or file type), a diff that cannot be read, an empty diff, or a base that is not
there all mean every gate. PREPUSH_ALL=1 (tools/prepush.sh) forces every gate.
"""
from __future__ import annotations

import argparse
import subprocess
import sys

SIMULATOR_GATES = ("wander-test", "playback-test", "parity-test")


DOC_SUFFIXES = (".md", ".png", ".jpg", ".jpeg", ".svg")
MANIFEST = "tools/tracked_images.tsv"      # the tracked-image manifest, which moves with the pictures in docs/


def is_document(path: str) -> bool:
    """A path the simulator gates never read, by an allowlist (anything not named here is not a document, so a
    new directory or file type runs everything): a Markdown, PNG, JPEG or SVG file under docs/, a Markdown file
    in the repository root, and the tracked-image manifest. `..`, an absolute path or a Markdown file anywhere
    else (robo/, core/, tools/, tests/, schemas/) is no document."""
    if path.startswith("/") or ".." in path.split("/"):
        return False
    if path == MANIFEST:
        return True
    if path.startswith("docs/"):
        return path.lower().endswith(DOC_SUFFIXES)
    return "/" not in path and path.endswith(".md")


def plan(changed: list[str] | None, gates: list[str]) -> tuple[list[str], str, list[str]]:
    """(gates to run, rule applied, gates skipped) for the changed paths (None: the diff could not be read)."""
    if changed is None:
        return list(gates), "full: the diff against the base could not be read", []
    changed = [p for p in changed if p]
    if not changed:
        return list(gates), "full: no changed file against the base", []
    if all(is_document(p) for p in changed):
        skipped = [g for g in gates if g in SIMULATOR_GATES]
        run = [g for g in gates if g not in SIMULATOR_GATES]
        why = f"docs-only: {len(changed)} changed file(s), all under docs/ or Markdown"
        return run, why, skipped
    other = [p for p in changed if not is_document(p)]
    return list(gates), f"full: {len(other)} changed file(s) are not documents (first: {other[0]})", []


def changed_paths(base: str) -> list[str] | None:
    """The files changed on this branch since it left `base`, with renames split into a delete and an add (a
    file moved into docs/ is still a file gone from where code is). None when git cannot say."""
    try:
        out = subprocess.run(["git", "diff", "--name-only", "--no-renames", f"{base}...HEAD"],
                             capture_output=True, text=True, timeout=60, check=True).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    return out.splitlines()


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base", default="origin/main")
    ap.add_argument("gates", nargs="+")
    args = ap.parse_args(argv)
    run, rule, skipped = plan(changed_paths(args.base), args.gates)
    print(" ".join(run))
    print(f"rule: {rule}", file=sys.stderr)
    if skipped:
        print(f"skipped: {' '.join(skipped)} (the simulator gates: nothing in a document reaches them)", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
