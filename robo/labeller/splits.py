"""The splits the labeller made itself (docs/labeller.md, "Splitting"; robo-control#99).

When the evidence contradicts a merge (`merge.Store.split_contradicted`: an object holds two sightings of one keyframe) the
object is split, and the split is kept so that the next pass, and a rebuild of the store from the history, do not merge it
again. It is kept exactly like the operator's SEPARATE (edits.py): a **`cannot` pair of sighting sets** (sightings are
`Sighting.ref` = (keyframe id, index), which survive a rebuild; object ids do not), in an append-only file beside the
operator's `edits.jsonl`, `<state dir>/<map>/splits.jsonl`:

    {"op": "split", "split_id": 3, "time_ns": ..., "reason": "same_keyframe", "keyframes": [41], "from": 17, "ids": [17, 52],
     "a": [[40, 1], [41, 0]], "b": [[41, 1]]}                          one line per pair of groups

What the operator's edits have to do with it:

  * A combine is a `must` set and **outranks** a split: a split with a `must` set holding sightings of both sides is not in
    force (`SplitLog.cannot`), and `EditLog.plan` does not refuse a combine because of a split.
  * The undo of a split (OBJECT_EDIT_UNDO_SPLIT) is such a `must` set, a line of `edits.jsonl`, and nothing is written here.
    Taking the `cannot` pair away would not be enough: the parts share a keyframe, so consolidation would keep them apart
    all the same, and an object that held them both would be split again.
  * A separate is an `edits.jsonl` line, as before; it and a split are the same shape to the store.
"""
from __future__ import annotations

import collections
import json
import time
from pathlib import Path

import robo_v1_pb2 as pb


class SplitLog:
    def __init__(self, directory: Path | None = None) -> None:
        self.dir = Path(directory) if directory is not None else None
        self.splits: list[dict] = []          # the "split" lines, in order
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
                if self.dir is not None:
                    with open(self.dir / "splits.jsonl", "a", encoding="utf-8") as f:
                        f.write(json.dumps(row, separators=(",", ":")) + "\n")

    def _pairs(self, must: list[frozenset]) -> list[tuple[dict, frozenset, frozenset, bool]]:
        """(line, one side, the other, in force) of every line."""
        out = []
        for s in self.splits:
            a = frozenset(tuple(r) for r in s["a"])
            b = frozenset(tuple(r) for r in s["b"])
            out.append((s, a, b, not any(not g.isdisjoint(a) and not g.isdisjoint(b) for g in must)))
        return out

    def cannot(self, must: list[frozenset] | None = None, but: int = 0) -> list[tuple[frozenset, frozenset]]:
        """The `cannot` pairs in force: those not outranked by an operator's combine or undo (a `must` set that holds
        sightings of both sides). `but`: without those of this split."""
        return [(a, b) for s, a, b, on in self._pairs(must or []) if on and s["split_id"] != but]

    def parts(self, split_id: int, must: list[frozenset]) -> list[frozenset]:
        """The sighting sets a split in force keeps apart; [] when there is no such split or it is not in force."""
        mine = [(a, b) for s, a, b, on in self._pairs(must) if s["split_id"] == split_id and on]
        return sorted({g for pair in mine for g in pair}, key=min)

    def to_pb(self, must: list[frozenset], owner: dict[tuple, int]) -> list[pb.ObjectSplitRecord]:
        """The splits as a console is told of them; `owner` (sighting ref -> object id) is the store's, as it is now."""
        out: dict[int, pb.ObjectSplitRecord] = {}
        ids: dict[int, set[int]] = collections.defaultdict(set)
        for s, a, b, on in self._pairs(must):
            sid = s["split_id"]
            rec = out.setdefault(sid, pb.ObjectSplitRecord(split_id=sid, time_ns=s["time_ns"], keyframe_ids=s["keyframes"],
                                                           undone=True))
            rec.undone = rec.undone and not on
            ids[sid] |= {o for o in (holder(owner, a), holder(owner, b)) if o is not None}
        for sid, rec in out.items():
            rec.object_ids[:] = sorted(ids[sid])
        return list(out.values())


def join_sets(sets, cannot=()) -> list[frozenset]:
    """`must` sets that share a sighting as one set (A with B and B with C: A, B and C are one thing), except where that would
    put both sides of a `cannot` pair of the operator's in one: then they stay as they are."""
    out: list[frozenset] = []
    for g in sets:
        g, keep = frozenset(g), []
        for h in out:
            u = g | h
            if g.isdisjoint(h) or any(not u.isdisjoint(x) and not u.isdisjoint(y) for x, y in cannot):
                keep.append(h)
            else:
                g = u
        out = keep + [g]
    return out


def holder(owner: dict[tuple, int], refs) -> int | None:
    """The object that holds most of these sightings (the older one on a tie); None when none is in an object."""
    share = collections.Counter(owner[r] for r in refs if r in owner)
    return min(share, key=lambda o: (-share[o], o)) if share else None
