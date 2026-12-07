"""Sightings into objects with stable ids (docs/labeller.md, "Merging").

**Names, without a model.** The model's words vary from frame to frame ("box", "cardboard box", "boxes",
"carton"). Two labels are *compatible* when, after `normalise` (lower case, letters and digits only, articles
dropped, each word singular), either

  1. their head nouns (the last word, through the small `SYNONYMS` table: carton and crate to box, tub, bucket,
     basket, tote and container to bin, table to desk, cupboard to cabinet) are the same, or
  2. the words of one are among the words of the other ("cardboard" and "cardboard box").

Different labels at one place are different objects ("chair" next to "desk"), compatible ones are one. An
object's name is the normalised label most often given to it (the longer one on a tie, then the earlier), and it
changes only when another label has strictly more votes. `Store.reconciled` counts the sightings that merged
into an object whose name was written differently (the rule firing); `Store.exact` those with the same words.

**Where.** A sighting merges into the nearest compatible object whose position is within
`max(GATE_MIN_M, GATE_SIGMAS * hypot(sigma_object, sigma_sighting))`, at most `GATE_MAX_M`; each object takes at
most one sighting per keyframe. Position and size are inverse-variance averages (a better placed sighting counts
for more); two things of one kind closer together than the gate become one object, which is a limit of this rule.

**Confidence and fading.** With `hits` sightings and `misses` (keyframes that should have shown the object, by
`in_view`, and did not name it), `n = max(0, hits - MISS_WEIGHT * misses)` and `confidence = 1 - CONF_BASE ** n`:
0.4 after one sighting, 0.64 after two, 0.78 after three, and falling when the object is looked for and not found.
An object under `PUBLISH_MIN` is not published (it keeps its id, and is published again if it is seen again).

**Ids** rise from 1 within a map, are never reused, and never change; a new map starts again.
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field

import robo_v1_pb2 as pb

GATE_MIN_M = 0.30
GATE_SIGMAS = 2.5
GATE_MAX_M = 1.2
SIGMA_FLOOR_M = 0.03
CONF_BASE = 0.6
MISS_WEIGHT = 0.5
PUBLISH_MIN = 0.15
MAX_OBJECTS = 300
MAX_KEYFRAME_IDS = 12

ARTICLES = frozenset({"a", "an", "the"})
SYNONYMS = {"carton": "box", "crate": "box", "tub": "bin", "bucket": "bin", "basket": "bin", "tote": "bin",
            "container": "bin", "table": "desk", "cupboard": "cabinet"}
_IRREGULAR = {"shelves": "shelf", "boxes": "box", "glasses": "glass", "couches": "couch"}


def _singular(w: str) -> str:
    if w in _IRREGULAR:
        return _IRREGULAR[w]
    if len(w) > 3 and w.endswith("ies"):
        return w[:-3] + "y"
    if len(w) > 3 and w.endswith(("ses", "xes", "ches", "shes")):
        return w[:-2]
    if len(w) > 2 and w.endswith("s") and not w.endswith(("ss", "us", "is")):
        return w[:-1]
    return w


def normalise(label: str) -> tuple[str, ...]:
    """A label as its words: lower case, letters and digits, no articles, each singular."""
    words = [_singular(w) for w in re.findall(r"[a-z0-9]+", label.lower()) if w not in ARTICLES]
    return tuple(words)


def head(words: tuple[str, ...]) -> str:
    return SYNONYMS.get(words[-1], words[-1]) if words else ""


def compatible(a: tuple[str, ...], b: tuple[str, ...]) -> bool:
    if not a or not b:
        return False
    if head(a) == head(b):
        return True
    return set(a) <= set(b) or set(b) <= set(a)


@dataclass
class Sighting:
    label: str
    x_m: float
    y_m: float
    sigma_m: float
    width_m: float
    depth_m: float
    height_m: float
    yaw_rad: float
    keyframe_id: int
    t_ns: int


@dataclass
class Track:
    id: int
    x_m: float
    y_m: float
    sigma_m: float
    width_m: float
    depth_m: float
    height_m: float
    yaw_rad: float
    first_seen_ns: int
    last_seen_ns: int
    hits: int = 0
    misses: int = 0
    names: dict[tuple[str, ...], int] = field(default_factory=dict)
    name_order: list[tuple[str, ...]] = field(default_factory=list)
    display: dict[tuple[str, ...], str] = field(default_factory=dict)   # the words as the model first wrote them
    name: tuple[str, ...] = ()
    keyframe_ids: list[int] = field(default_factory=list)
    dirty: bool = True

    @property
    def confidence(self) -> float:
        n = max(0.0, self.hits - MISS_WEIGHT * self.misses)
        return 1.0 - CONF_BASE ** n

    def best_name(self) -> tuple[str, ...]:
        best = self.name
        for w in self.name_order:
            if not best or (self.names[w], len(w)) > (self.names[best], len(best)):
                best = w
        return best


class Store:
    """The objects of one map."""

    def __init__(self, map_id: str = "") -> None:
        self.map_id = map_id
        self.tracks: dict[int, Track] = {}
        self._next = 1
        self.reconciled = 0       # sightings merged under a differently written, compatible name
        self.exact = 0            # merged under the same words
        self.created = 0

    def _gate(self, t: Track, s: Sighting) -> float:
        return min(GATE_MAX_M, max(GATE_MIN_M, GATE_SIGMAS * math.hypot(t.sigma_m, s.sigma_m)))

    def add_keyframe(self, sightings: list[Sighting], t_ns: int, keyframe_id: int,
                     visible=lambda track: False) -> dict[int, str]:
        """Merge one keyframe's sightings; objects that `visible(track)` says the keyframe should have shown and
        that no sighting named take a miss. Returns {track id: "new" | "merged"} for the objects the sightings
        went to."""
        taken: dict[int, str] = {}
        for s in sightings:
            words = normalise(s.label)
            if not words:
                continue
            best, best_d = None, 0.0
            for t in self.tracks.values():
                if t.id in taken or not compatible(words, t.name):
                    continue
                d = math.hypot(t.x_m - s.x_m, t.y_m - s.y_m)
                if d <= self._gate(t, s) and (best is None or d < best_d):
                    best, best_d = t, d
            if best is None:
                best = self._new(s, words)
                taken[best.id] = "new"
                self.created += 1
            else:
                if words == best.name:
                    self.exact += 1
                elif words in best.names or compatible(words, best.name):
                    self.reconciled += 1
                self._merge(best, s, words)
                taken[best.id] = "merged"
        for t in self.tracks.values():
            if t.id not in taken and visible(t):
                before = t.confidence
                t.misses += 1
                if abs(before - t.confidence) > 1e-9:
                    t.dirty = True
        self._trim()
        return taken

    def _new(self, s: Sighting, words: tuple[str, ...]) -> Track:
        t = Track(id=self._next, x_m=s.x_m, y_m=s.y_m, sigma_m=max(SIGMA_FLOOR_M, s.sigma_m), width_m=s.width_m,
                  depth_m=s.depth_m, height_m=s.height_m, yaw_rad=s.yaw_rad, first_seen_ns=s.t_ns,
                  last_seen_ns=s.t_ns, hits=1, names={words: 1}, name_order=[words], name=words,
                  display={words: " ".join(s.label.lower().split())}, keyframe_ids=[s.keyframe_id])
        self._next += 1
        self.tracks[t.id] = t
        return t

    def _merge(self, t: Track, s: Sighting, words: tuple[str, ...]) -> None:
        wo, wn = 1.0 / t.sigma_m ** 2, 1.0 / max(SIGMA_FLOOR_M, s.sigma_m) ** 2
        t.x_m = (wo * t.x_m + wn * s.x_m) / (wo + wn)
        t.y_m = (wo * t.y_m + wn * s.y_m) / (wo + wn)
        t.sigma_m = max(SIGMA_FLOOR_M, 1.0 / math.sqrt(wo + wn))
        n = t.hits
        t.width_m = (t.width_m * n + s.width_m) / (n + 1)
        t.depth_m = (t.depth_m * n + s.depth_m) / (n + 1)
        if s.height_m > 0:
            t.height_m = s.height_m if t.height_m <= 0 else (t.height_m * n + s.height_m) / (n + 1)
        t.yaw_rad = s.yaw_rad
        t.hits += 1
        t.last_seen_ns = max(t.last_seen_ns, s.t_ns)
        if words not in t.names:
            t.name_order.append(words)
            t.display[words] = " ".join(s.label.lower().split())
        t.names[words] = t.names.get(words, 0) + 1
        t.name = t.best_name()
        if s.keyframe_id not in t.keyframe_ids:
            t.keyframe_ids.append(s.keyframe_id)
            del t.keyframe_ids[:-MAX_KEYFRAME_IDS]
        t.dirty = True

    def _trim(self) -> None:
        if len(self.tracks) <= MAX_OBJECTS:
            return
        dead = sorted(self.tracks.values(), key=lambda t: (t.confidence, t.last_seen_ns))
        for t in dead[:len(self.tracks) - MAX_OBJECTS]:
            del self.tracks[t.id]

    def snapshot(self) -> list[pb.MapObject]:
        """The published objects: those at or above PUBLISH_MIN, by id."""
        out = []
        for t in sorted(self.tracks.values(), key=lambda t: t.id):
            if t.confidence < PUBLISH_MIN:
                continue
            out.append(pb.MapObject(id=t.id, label=t.display[t.name], confidence=round(t.confidence, 3), x_m=t.x_m,
                                    y_m=t.y_m, size_x_m=t.depth_m, size_y_m=t.width_m, yaw_rad=t.yaw_rad,
                                    height_m=t.height_m, keyframe_ids=t.keyframe_ids, first_seen_ns=t.first_seen_ns,
                                    last_seen_ns=t.last_seen_ns))
        return out

    def take_dirty(self) -> bool:
        changed = any(t.dirty for t in self.tracks.values())
        for t in self.tracks.values():
            t.dirty = False
        return changed
