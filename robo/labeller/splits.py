"""The splits the labeller made itself (docs/labeller.md, "Splitting"; robo-control#99).

When the evidence contradicts a merge (`merge.Store.split_contradicted`: an object holds two sightings of one keyframe) the
object is split, and the split is kept so that the next pass, and a rebuild of the store from the history, do not merge it
again. It is kept exactly like the operator's SEPARATE (edits.py): a **`cannot` pair of sighting sets** (sightings are
`Sighting.ref` = (keyframe id, index), which survive a rebuild; object ids do not), in an append-only file beside the
operator's `edits.jsonl`, `<state dir>/<map>/splits.jsonl`:

    {"op": "split", "split_id": 3, "time_ns": ..., "reason": "same_keyframe", "keyframes": [41], "from": 17, "ids": [17, 52],
     "a": [[40, 1], [41, 0]], "b": [[41, 1]]}                          one line per pair of groups
    {"op": "undo", "split_id": 3, "time_ns": ...}                      takes the split back (written by a later console control)

What the operator's later Combine / Separate / Undo need of it:

  * A combine is a `must` set and **outranks** a split: a split with a `must` set holding sightings of both sides is dropped
    when the constraints are read (`SplitLog.cannot`), and `EditLog.plan` does not refuse a combine because of a split.
  * A separate is an `edits.jsonl` line, as before; it and a split are the same shape to the store.
  * An undo of a split is a line here (`undo`); a console control to send it needs a message in `schemas/` and is the later
    change. Until then the file can be edited by hand: remove the line.
"""
from __future__ import annotations

import json
import time
from pathlib import Path


class SplitLog:
    def __init__(self, directory: Path | None = None) -> None:
        self.dir = Path(directory) if directory is not None else None
        self.splits: list[dict] = []          # the "split" lines, in order
        self.undone: set[int] = set()
        self._next = 1
        if self.dir is not None:
            self._load()

    def _load(self) -> None:
        p = self.dir / "splits.jsonl"
        if not p.exists():
            return
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get("op") == "split":
                self.splits.append(d)
                self._next = max(self._next, int(d.get("split_id", 0)) + 1)
            elif d.get("op") == "undo":
                self.undone.add(int(d.get("split_id", 0)))

    def record(self, event: dict) -> None:
        """Keep the split `Store.drain_splits` returned: one line per pair of groups, all with one split id."""
        sid, self._next = self._next, self._next + 1
        now = time.time_ns()
        groups = event["groups"]
        for i in range(len(groups)):
            for j in range(i + 1, len(groups)):
                row = {"op": "split", "split_id": sid, "time_ns": now, "reason": event["reason"],
                       "keyframes": event["keyframes"], "from": event["from"], "ids": event["ids"],
                       "a": [list(r) for r in groups[i]], "b": [list(r) for r in groups[j]]}
                self.splits.append(row)
                self._append(row)

    def _append(self, row: dict) -> None:
        if self.dir is None:
            return
        with open(self.dir / "splits.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps(row, separators=(",", ":")) + "\n")

    def undo(self, split_id: int) -> bool:
        if split_id in self.undone or not any(s["split_id"] == split_id for s in self.splits):
            return False
        self.undone.add(split_id)
        self._append({"op": "undo", "split_id": split_id, "time_ns": time.time_ns()})
        return True

    def cannot(self, must: list[frozenset] | None = None) -> list[tuple[frozenset, frozenset]]:
        """The `cannot` pairs in force: not undone, and not outranked by a combine (a `must` set that holds sightings of
        both sides)."""
        out = []
        for s in self.splits:
            if s["split_id"] in self.undone:
                continue
            a = frozenset(tuple(r) for r in s["a"])
            b = frozenset(tuple(r) for r in s["b"])
            if any(not g.isdisjoint(a) and not g.isdisjoint(b) for g in (must or [])):
                continue
            out.append((a, b))
        return out
