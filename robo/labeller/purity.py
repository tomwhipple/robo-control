"""How good the objects are, measured against the hand-checked pairs (robo-control#99; docs/labeller.md, "Object purity").

A hand-checked pair (tests/data/consolidation, `fixture.Pair`) says that two *sides*, each a set of sighting refs
(keyframe id, index) that the recorded legacy replay had made one object, are the same physical thing (S) or two (D).
From the whole list:

  * a **thing** is a set of sides joined by S pairs (union-find); the sightings of one thing are one thing;
  * two things are **different** when a D pair joins a side of one to a side of the other (a pair that was checked);
    other pairs of things were never looked at and are *unchecked*, not assumed different;
  * a U pair (could not tell) says nothing and is left out.

Sightings of the *same side* are not compared: that they are one thing is the legacy replay's doing, not a hand check
(the measure would reward a rule for keeping what the legacy rule had kept, and a side may itself be impure).

The measure, for the objects a replay made (`owner`: ref -> object id), over pairs of sightings from different sides:

  purity        of the checked pairs that ended in one object, the share that are the same thing
                (same / (same + different)); 'unchecked' pairs that ended in one object are counted apart
  completeness  of the pairs of sightings of one thing, from different sides, the share that ended in one object
  objects       the objects that hold a sighting of a hand-checked side, against the number of things

A sighting a rule dropped (the driving contradicts it, a clutter thinning) is in no object: it counts against
completeness and nowhere in purity.
"""
from __future__ import annotations

import collections
import math
from dataclasses import dataclass, field

Ref = tuple[int, int]


@dataclass
class Things:
    side_of: dict[Ref, int]                 # ref -> side index
    thing_of_side: dict[int, int]           # side index -> thing index
    sides: list[frozenset]                  # the refs of each side
    different: set[frozenset]               # {thing, thing} pairs a D verdict joins
    conflicts: int = 0                      # D pairs whose two sides S pairs put in one thing (the hand checks disagree)

    def thing(self, ref: Ref) -> int | None:
        s = self.side_of.get(ref)
        return None if s is None else self.thing_of_side[s]

    @property
    def n_things(self) -> int:
        return len(set(self.thing_of_side.values()))


def things(pairs) -> Things:
    """The things and the checked differences of a map's hand-checked pairs (objects with `refs_a`, `refs_b`, `verdict`)."""
    index: dict[frozenset, int] = {}
    sides: list[frozenset] = []

    def side(refs) -> int:
        k = frozenset(tuple(r) for r in refs)
        if k not in index:
            index[k] = len(sides)
            sides.append(k)
        return index[k]

    edges = [(side(p.refs_a), side(p.refs_b), p.verdict) for p in pairs]
    parent = list(range(len(sides)))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for a, b, v in edges:
        if v == "S":
            parent[find(a)] = find(b)
    roots = sorted({find(i) for i in range(len(sides))})
    num = {r: n for n, r in enumerate(roots)}
    tos = {i: num[find(i)] for i in range(len(sides))}
    diff, conflicts = set(), 0
    for a, b, v in edges:
        if v == "D":
            if tos[a] == tos[b]:
                conflicts += 1
            else:
                diff.add(frozenset((tos[a], tos[b])))
    side_of = {r: i for i, s in enumerate(sides) for r in s}
    return Things(side_of, tos, sides, diff, conflicts)


@dataclass
class Measure:
    same: int = 0               # pairs of sightings (different sides) in one object that are one thing
    different: int = 0          # ... that are two things by a D pair
    unchecked: int = 0          # ... of two things nobody compared
    same_total: int = 0         # pairs of sightings of one thing, different sides
    objects: int = 0            # objects holding a sighting of a hand-checked side
    things: int = 0
    impure: int = 0             # objects that hold sightings of two things a D pair separates
    split_things: int = 0       # things whose sightings are in more than one object
    dropped: int = 0            # hand-checked sightings in no object
    labelled: int = 0
    conflicts: int = 0
    impure_ids: list[int] = field(default_factory=list)

    @property
    def purity(self) -> float:
        n = self.same + self.different
        return self.same / n if n else 1.0

    @property
    def completeness(self) -> float:
        return (self.same_total - self.missed) / self.same_total if self.same_total else 1.0

    @property
    def missed(self) -> int:
        return self.same_total - self.same

    def row(self) -> dict:
        return dict(purity=round(self.purity, 4), completeness=round(self.completeness, 4), same=self.same,
                    different=self.different, unchecked=self.unchecked, same_total=self.same_total,
                    objects=self.objects, things=self.things, impure=self.impure, split_things=self.split_things,
                    dropped=self.dropped)


def measure(th: Things, owner: dict[Ref, int]) -> Measure:
    """The measure of the objects `owner` (ref -> object id) against `th`."""
    m = Measure(things=th.n_things, conflicts=th.conflicts)
    by_obj: dict[int, collections.Counter] = collections.defaultdict(collections.Counter)    # object -> side -> n
    for ref, s in th.side_of.items():
        m.labelled += 1
        o = owner.get(ref)
        if o is None:
            m.dropped += 1
        else:
            by_obj[o][s] += 1
    for o, c in by_obj.items():
        sides = list(c)
        bad = False
        for i, a in enumerate(sides):
            for b in sides[i + 1:]:
                ta, tb = th.thing_of_side[a], th.thing_of_side[b]
                n = c[a] * c[b]
                if ta == tb:
                    m.same += n
                elif frozenset((ta, tb)) in th.different:
                    m.different += n
                    bad = True
                else:
                    m.unchecked += n
        m.impure += bad
        if bad:
            m.impure_ids.append(o)
    m.objects = len(by_obj)
    per_thing: dict[int, list[int]] = collections.defaultdict(list)
    for s, t in th.thing_of_side.items():
        per_thing[t].append(len(th.sides[s]))
    for t, sizes in per_thing.items():
        tot = sum(sizes)
        m.same_total += (tot * tot - sum(x * x for x in sizes)) // 2
    where: dict[int, set[int]] = collections.defaultdict(set)
    for o, c in by_obj.items():
        for s in c:
            where[th.thing_of_side[s]].add(o)
    m.split_things = sum(1 for t in per_thing if len(where.get(t, ())) > 1)
    return m


def owner_of(store) -> dict[Ref, int]:
    """ref -> object id, from a merge.Store's objects."""
    return {r: t.id for t in store.tracks.values() for r in t.refs}


def well_observed(fm, keyframes: int = 4, apart_m: float = 0.5) -> tuple[list[set[Ref]], list[set[Ref]]]:
    """(every hand-checked thing of a `fixture.FixtureMap`, those well observed), each as its hand-checked sightings. Well
    observed: named in at least `keyframes` keyframes, two of them taken at least `apart_m` from each other."""
    th = things(fm.pairs)
    by: dict[int, set[Ref]] = collections.defaultdict(set)
    for r in th.side_of:
        by[th.thing(r)].add(r)
    at = {(k, i): (s.cam_x, s.cam_y) for k, ss in fm.sightings.items() for i, s in enumerate(ss)}
    every = list(by.values())
    return every, [refs for refs in every if len({r[0] for r in refs}) >= keyframes
                   and max(math.dist(at[a], at[b]) for a in refs for b in refs) >= apart_m]


def impure_members(th: Things, owner: dict[Ref, int]) -> dict[int, dict[int, int]]:
    """For each object holding things a D pair separates: {thing: sightings}. For the analysis and for the split."""
    by: dict[int, collections.Counter] = collections.defaultdict(collections.Counter)
    for ref, o in owner.items():
        t = th.thing(ref)
        if t is not None:
            by[o][t] += 1
    out = {}
    for o, c in by.items():
        ts = list(c)
        if any(frozenset((a, b)) in th.different for i, a in enumerate(ts) for b in ts[i + 1:]):
            out[o] = dict(c)
    return out
