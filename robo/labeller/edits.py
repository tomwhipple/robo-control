"""The operator's edits of the labelled objects (docs/labeller.md, "Operator edits"; robo-control#99).

An edit is kept as a constraint on **sightings** (`Sighting.ref` = (keyframe id, index)), not on object ids, because ids
change when the store is rebuilt from the history:

  COMBINE   the sightings of the named objects are one object            -> a `must` set
  SEPARATE  the sightings from some keyframes leave the object and the two parts are never merged again
                                                                          -> a `cannot` pair of sets
  UNDO      takes an earlier edit back (it stays in the log, marked undone)
  UNDO_SPLIT  takes back a split the labeller made itself (splits.py): the sightings of its parts are one object,
            a `must` set like a combine's, so no later pass separates them again

The log is append-only (`edits.jsonl` in the map's history directory); the constraints in force are those of the
edits not undone. Every combine and separate is also a hand-checked pair for the ground truth: `verdicts.jsonl`
(same refs as tests/data/consolidation: S one thing, D two things; an undo withdraws its edit's line).
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from pathlib import Path

import robo_v1_pb2 as pb
from robo.labeller.splits import SplitLog, holder, join_sets

K = pb.ObjectEditKind
R = pb.ObjectEditRefusal
JOINS = (K.OBJECT_EDIT_COMBINE, K.OBJECT_EDIT_UNDO_SPLIT)      # the kinds that make objects one: a `must` set


@dataclass
class Edit:
    sender: str
    edit_id: int
    kind: int
    object_ids: list[int] = field(default_factory=list)
    keyframe_ids: list[int] = field(default_factory=list)
    undo_edit_id: int = 0
    time_ns: int = 0
    undone: bool = False
    result_ids: list[int] = field(default_factory=list)
    must: list[list[tuple]] = field(default_factory=list)                    # refs of each set
    cannot: list[tuple[list[tuple], list[tuple]]] = field(default_factory=list)
    parts: list[tuple[int, list[tuple]]] = field(default_factory=list)       # JOINS: each object's id and refs before
    undo_split_id: int = 0
    was: list[tuple[int, list[tuple]]] = field(default_factory=list)         # the ids the edit took from sightings: an undo gives them back

    @property
    def key(self) -> tuple[str, int]:
        return (self.sender, self.edit_id)

    def to_json(self) -> dict:
        return {"op": "edit", "sender": self.sender, "edit_id": self.edit_id, "kind": self.kind,
                "object_ids": self.object_ids, "keyframe_ids": self.keyframe_ids, "undo_edit_id": self.undo_edit_id,
                "time_ns": self.time_ns, "result_ids": self.result_ids,
                "must": [[list(r) for r in g] for g in self.must],
                "cannot": [[[list(r) for r in a], [list(r) for r in b]] for a, b in self.cannot],
                "parts": [[i, [list(r) for r in refs]] for i, refs in self.parts], "undo_split_id": self.undo_split_id,
                "was": [[i, [list(r) for r in refs]] for i, refs in self.was]}

    @classmethod
    def from_json(cls, d: dict) -> "Edit":
        return cls(d["sender"], d["edit_id"], d["kind"], d.get("object_ids", []), d.get("keyframe_ids", []),
                   d.get("undo_edit_id", 0), d.get("time_ns", 0), False, d.get("result_ids", []),
                   [[tuple(r) for r in g] for g in d.get("must", [])],
                   [([tuple(r) for r in a], [tuple(r) for r in b]) for a, b in d.get("cannot", [])],
                   [(i, [tuple(r) for r in refs]) for i, refs in d.get("parts", [])], d.get("undo_split_id", 0),
                   [(i, [tuple(r) for r in refs]) for i, refs in d.get("was", [])])

    def to_pb(self) -> pb.ObjectEditRecord:
        return pb.ObjectEditRecord(sender=self.sender, edit_id=self.edit_id, kind=self.kind, object_ids=self.object_ids,
                                   keyframe_ids=self.keyframe_ids, undo_edit_id=self.undo_edit_id, time_ns=self.time_ns,
                                   undone=self.undone, result_ids=self.result_ids, undo_split_id=self.undo_split_id)


@dataclass
class Refusal:
    code: int
    detail: str


class EditLog:
    """The edits of one map, in order; kept in `<history dir>/edits.jsonl` when there is a directory."""

    def __init__(self, directory: Path | None = None) -> None:
        self.dir = Path(directory) if directory is not None else None
        self.edits: list[Edit] = []
        self.acks: dict[tuple[str, int], pb.ObjectEditAck] = {}
        if self.dir is not None:
            self._load()

    # -- persistence -------------------------------------------------------------------------------------
    def _append(self, name: str, row: dict) -> None:
        if self.dir is None:
            return
        with open(self.dir / name, "a", encoding="utf-8") as f:
            f.write(json.dumps(row, separators=(",", ":")) + "\n")

    def _load(self) -> None:
        p = self.dir / "edits.jsonl"
        if not p.exists():
            return
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get("op") == "edit":
                e = Edit.from_json(d)
                self.edits.append(e)
                self._apply_undo(e)

    def _apply_undo(self, e: Edit) -> None:
        if e.kind == K.OBJECT_EDIT_UNDO:
            t = self.find_id(e.undo_edit_id)
            if t is not None:
                t.undone = True

    # -- queries -----------------------------------------------------------------------------------------
    def find(self, sender: str, edit_id: int) -> Edit | None:
        return next((e for e in self.edits if e.key == (sender, edit_id)), None)

    def find_id(self, edit_id: int) -> Edit | None:
        """By edit id alone (ids are the sender's microsecond clock: one sender at a time in practice); the newest."""
        return next((e for e in reversed(self.edits) if e.edit_id == edit_id), None)

    def in_force(self) -> list[Edit]:
        return [e for e in self.edits if e.kind != K.OBJECT_EDIT_UNDO and not e.undone]

    def constraints(self) -> tuple[list[frozenset], list[tuple[frozenset, frozenset]]]:
        must, cannot = [], []
        for e in self.in_force():
            must += [frozenset(g) for g in e.must]
            cannot += [(frozenset(a), frozenset(b)) for a, b in e.cannot]
        return join_sets(must, cannot), cannot

    def id_hints(self) -> dict[tuple, int]:
        """ref -> the id an object had before a combine took it over (so an undo gives the ids back)."""
        out: dict[tuple, int] = {}
        for e in self.edits:
            for oid, refs in e.parts:
                for r in refs:
                    out[r] = oid
        return out

    # -- planning ----------------------------------------------------------------------------------------
    def plan(self, store, msg: pb.ObjectEdit, splits: SplitLog | None = None) -> Edit | Refusal:
        """The edit a message asks for, with its constraints worked out against the store as it is now (`splits`: those the
        labeller made of this map); or why not."""
        e = Edit(msg.sender, msg.edit_id, msg.kind, list(msg.object_ids), list(msg.keyframe_ids), msg.undo_edit_id,
                 time.time_ns())
        if msg.kind in JOINS:
            ids = sorted(set(msg.object_ids))
            said = {i: store.tracks[i].refs for i in ids if i in store.tracks}     # what the edit says is one thing, by object
            if msg.kind == K.OBJECT_EDIT_UNDO_SPLIT:
                must, cannot = self.constraints()
                parts = splits.parts(msg.undo_split_id, must) if splits is not None else []
                if not parts:
                    return Refusal(R.OBJECT_EDIT_REFUSAL_UNKNOWN_EDIT, "no such automatic split in force")
                # the parts as the split made them, not all that their objects hold by now; of a part that was itself cut
                # since (by the operator, or by another split in force), the piece most of it is in
                held = [(holder(store._owner, g), g) for g in parts]
                said = {h: set() for h, _ in held if h in store.tracks}
                for h, g in held:
                    if h in said:
                        said[h] |= g & store.tracks[h].refs
                core = set().union(*said.values())
                cuts = cannot + splits.cannot(must, but=msg.undo_split_id)
                for h, g in held:
                    if h in said:
                        said[h] |= {r for r in g - core if not any(r in x and not y.isdisjoint(core) or r in y and not x.isdisjoint(core)
                                                                   for x, y in cuts)}
                e.undo_split_id = msg.undo_split_id
                e.object_ids = ids = sorted(said)
                if len(ids) < 2:
                    return Refusal(R.OBJECT_EDIT_REFUSAL_BAD_REQUEST, "the parts of that split are not two objects on the map now")
            if len(ids) < 2:
                return Refusal(R.OBJECT_EDIT_REFUSAL_BAD_REQUEST, "a combine names two or more objects")
            missing = [i for i in ids if i not in store.tracks]
            if missing:
                return Refusal(R.OBJECT_EDIT_REFUSAL_UNKNOWN_OBJECT, f"no object {missing[0]} on the map")
            for i in ids:
                for j in ids:
                    if i < j and store._blocked(store.tracks[i].refs, store.tracks[j].refs, operator_only=True):
                        return Refusal(R.OBJECT_EDIT_REFUSAL_BAD_REQUEST,
                                       f"objects {i} and {j} were separated by an edit still in force; undo it first")
            e.must = [sorted(set().union(*said.values()))]
            e.parts = [(i, sorted(said[i])) for i in ids]
            return e
        if msg.kind == K.OBJECT_EDIT_SEPARATE:
            if len(set(msg.object_ids)) != 1 or not msg.keyframe_ids:
                return Refusal(R.OBJECT_EDIT_REFUSAL_BAD_REQUEST, "a separate names one object and the keyframes that leave it")
            t = store.tracks.get(msg.object_ids[0])
            if t is None:
                return Refusal(R.OBJECT_EDIT_REFUSAL_UNKNOWN_OBJECT, f"no object {msg.object_ids[0]} on the map")
            kfs = set(msg.keyframe_ids)
            part = sorted(r for r in t.refs if r[0] in kfs)
            rest = sorted(r for r in t.refs if r[0] not in kfs)
            if not part or not rest:
                return Refusal(R.OBJECT_EDIT_REFUSAL_BAD_REQUEST,
                               "those keyframes hold none of its sightings" if not part else
                               "those keyframes hold all of its sightings: nothing would stay")
            e.cannot = [(part, rest)]
            return e
        if msg.kind == K.OBJECT_EDIT_UNDO:
            if msg.undo_edit_id:
                t = self.find_id(msg.undo_edit_id)
            else:
                ins = self.in_force()
                t = ins[-1] if ins else None
            if t is None or t.undone or t.kind == K.OBJECT_EDIT_UNDO:
                return Refusal(R.OBJECT_EDIT_REFUSAL_UNKNOWN_EDIT, "no such edit in force")
            e.undo_edit_id = t.edit_id
            return e
        return Refusal(R.OBJECT_EDIT_REFUSAL_BAD_REQUEST, "unknown kind of edit")

    def commit(self, e: Edit) -> None:
        """Take a planned edit into the log in memory (and, for an undo, mark its target); `persist` keeps it."""
        self.edits.append(e)
        self._apply_undo(e)

    def persist(self, e: Edit) -> None:
        self._append("edits.jsonl", e.to_json())

    def discard(self, e: Edit) -> None:
        """Take back a `commit` that was not kept (the rebuild failed)."""
        if e in self.edits:
            self.edits.remove(e)
        if e.kind == K.OBJECT_EDIT_UNDO:
            t = self.find_id(e.undo_edit_id)
            if t is not None:
                t.undone = False

    def ids_before(self, e: Edit, owner: dict[tuple, int]) -> dict[tuple, int]:
        """`owner` (ref -> object id) as the rebuild for `e` should find it: for an undo, with the ids its edit took."""
        t = self.find_id(e.undo_edit_id) if e.kind == K.OBJECT_EDIT_UNDO else None
        return {**owner, **{r: i for i, refs in (t.was if t else []) for r in refs}}

    def set_result(self, e: Edit, ids: list[int], before: dict[tuple, int], after: dict[tuple, int]) -> None:
        """What the edit did: the ids it made or changed, and (`before`, `after`: ref -> object id) those it took."""
        took: dict[int, list[tuple]] = {}
        for r, i in sorted(before.items()):
            if after.get(r) != i:
                took.setdefault(i, []).append(r)
        e.was = sorted(took.items())
        e.result_ids = ids
        # (result ids are for the console's status line; they are not needed to rebuild, so not rewritten)

    def verdicts(self, e: Edit, map_id: str) -> None:
        """Append the edit to the ground truth: a combine, or the undo of an automatic split, says S, a separate D; an undo
        withdraws its edit's lines."""
        if self.dir is None:
            return
        base = {"map": map_id, "sender": e.sender, "edit_id": e.edit_id, "time_ns": e.time_ns}
        if e.kind in JOINS:
            self._append("verdicts.jsonl", dict(base, verdict="S", objects=e.object_ids, refs=[list(r) for r in e.must[0]]))
        elif e.kind == K.OBJECT_EDIT_SEPARATE:
            a, b = e.cannot[0]
            self._append("verdicts.jsonl", dict(base, verdict="D", refs_a=[list(r) for r in a], refs_b=[list(r) for r in b]))
        elif e.kind == K.OBJECT_EDIT_UNDO:
            self._append("verdicts.jsonl", dict(base, withdrawn=e.undo_edit_id))

    def to_pb(self, map_id: str) -> pb.ObjectEditLog:
        return pb.ObjectEditLog(map_id=map_id, edits=[e.to_pb() for e in self.edits])
