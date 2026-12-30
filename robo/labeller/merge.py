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

**Where, a sighting with no camera (the old rule, kept for callers that have none).** It merges into the nearest
compatible object whose position is within `max(GATE_MIN_M, GATE_SIGMAS * hypot(sigma_object, sigma_sighting))`, at
most `GATE_MAX_M`; each object takes at most one sighting per keyframe. Position and size are inverse-variance
averages (a better placed sighting counts for more).

**Where, a sighting with its camera position and bearing (the labeller's).** Geometry, appearance and names decide
together (docs/labeller.md, "Seeing the same thing twice"; geometry.py, appearance.py):

  * *Geometry.* The sighting's position and the object's are compared in units of their combined covariance
    (anisotropic: the bearing is good, the range is not), plus a slack for the object's size: a squared distance of
    at most `NARROW_D2` (3.5 sigma) passes, up to `MID_D2` / `WIDE_D2` (4.5 / 5.5 sigma) when the crops match by
    features. An object never takes two sightings of one keyframe, so things seen together stay apart.
  * *Appearance.* The sighting's crop against the object's stored views: features (SIFT, ratio test, RANSAC
    homography; `SAME_INLIERS` = 12) or, when the features are silent, the colour signature.
  * *Decision.* Features say same (and the names are compatible, or the inliers are `SAME_INLIERS_CONFIDENT` = 15):
    merged *by appearance*. Features or colours say different: kept apart whatever the names. Otherwise compatible
    names and the narrow geometry: merged *by ray*. Incompatible names with a similar colour inside the narrow
    geometry go to the pair check (a yes/no question to the local model) when one is configured and has budget.
  * The object's position is the intersection of its rays when it has two that cross by 8 degrees or more
    (geometry.triangulate), else the information-form average of the single-view placements.

`Store.consolidate` runs the same decision over pairs of existing objects (not co-seen in one keyframe); the older id
survives and the other is *retired*: gone from `snapshot()` (so from `MapObjects`), never reused, listed in
`Store.retired` with the id that took its place.

**Confidence and fading.** With `hits` sightings and `misses` (keyframes that should have shown the object, by
`in_view`, and did not name it), `n = max(0, hits - MISS_WEIGHT * misses)` and `confidence = 1 - CONF_BASE ** n`:
0.4 after one sighting, 0.64 after two, 0.78 after three, and falling when the object is looked for and not found.
An object under `PUBLISH_MIN` is not published (it keeps its id, and is published again if it is seen again).

**Ids** rise from 1 within a map, are never reused, and never change; a new map starts again.
"""
from __future__ import annotations

import collections
import dataclasses
import functools
import math
import re
import time
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

import robo_v1_pb2 as pb
from robo import slam
from robo.labeller import appearance, geometry, pairscore
from robo.labeller import judge as judge_mod
from robo.labeller.splits import join_sets

GATE_MIN_M = 0.30
GATE_SIGMAS = 2.5
GATE_MAX_M = 1.2
SIGMA_FLOOR_M = 0.03
CONF_BASE = 0.6
MISS_WEIGHT = 0.5
PUBLISH_MIN = 0.15
MAX_OBJECTS = 300
MAX_KEYFRAME_IDS = 12
NARROW_D2 = 3.5 ** 2          # squared Mahalanobis gate, geometry alone
MID_D2 = 4.5 ** 2             # with features matching (12 to 14 inliers)
WIDE_D2 = 5.5 ** 2            # with features matching confidently (15 or more)
FEATURE_REACH_M = 1.3         # two crops that match by features (15 or more inliers; 0.9 m at 12 to 14) are one thing
                              # (was 1.0 and 0.7: a box seen from two stations that matched by 12 features was 0.8 m
                              # apart and stayed two objects, map-20261210-222933)
                              # if the places are this near, whatever the covariances (which are overconfident
                              # when a pose has drifted)
MAX_SEPARATION_M = 1.5       # whatever the covariance says, two sightings further apart than this are two things
COSEEN_VETO = 1               # objects that share this many keyframes (0: no limit) are two things: consolidation never merges them
AUTO_SPLIT = True            # an object that holds two sightings of one keyframe is split (Store.split_contradicted)
MAX_CANDIDATES = 5            # appearance is compared with the nearest this many objects of a compatible name ...
MAX_OTHER_NAMES = 2           # ... and this many of other names
CONSOLIDATE_PAIRS = 60        # the legacy rule: appearance comparisons of one consolidation pass, at most
CONSOLIDATE_NEW_PAIRS = 200   # pairs newly scored in one pass of the calibrated rule, at most (the rest wait)
MERGE_P = 0.9           # a pair scored at or over this probability is one thing (fitted: docs/2026-12-11-...)
JUDGE_BAND = (0.15, 0.5)      # pairs the scorers cannot settle (below MERGE_P, over this) go to the judge
JUDGE_MAX_M = 1.2             # and only when they are this near (the model is never asked about things 3 m apart)

RANGE_SIGMA_SCALE = 2.0       # the single-view range's sigma as placement states it is too small by this much, measured
                              # on map-20261210-222933 (docs/labeller.md, "Placement error, measured")
RANGE_SIGMA_MIN_M = 0.10
COLOUR_EXEMPT_D2 = 1.5 ** 2   # inside this (squared sigmas) the positions agree so well that a colour objection is ignored
CLUTTER = frozenset({"cable", "tag", "paper", "tape"})   # flat or thin things: parts, background colour, one crop per segment
CLUTTER_JOIN_M = 0.6          # clutter of one kind in one keyframe this near each other is one thing
CLUTTER_PER_KEYFRAME = 3      # and at most this many of one kind are taken from one keyframe
ESTABLISH_KEYFRAMES = 3       # sightings (in different keyframes) before an object is established: chosen on the hand-checked
                              # maps (docs/2026-12-18-object-marks.md); triangulation is no part of it, it decided nothing there
ESTABLISH_STATIONS = 2        # ... and from this many different stations when the keyframes say which (Keyframe.station_id)
VIEW_STATION = 0xFFFFFFFF     # Keyframe.station_id of a view keyframe: taken on the way, at no station (rover-bot view_keyframe.hpp)
VIEW_APART_M = 0.4            # a view stands for a second station when its camera was this far from another sighting's (as
                              # pairscore.STITCH_CAMERA_M; turning on the spot moves the rover's camera by 0.26 m at most)
TENTATIVE_MAX_CONF = 0.4      # a tentative object is published with at most this confidence
ESTABLISHED_MIN_CONF = slam.ESTABLISHED_MIN_CONF      # and an established one with at least this: what a reader goes by (slam.established)
DRIVEN_CLEAR_M = 0.20         # an object this near the line the robot drove is contradicted by the driving
DRIVEN_MAX_STEP_M = 1.2       # two consecutive keyframe poses further apart than this are a jump, not a drive
SNAP_STEP_M = 0.05
MAX_OBS = 40

ARTICLES = frozenset({"a", "an", "the"})
SYNONYMS = {"carton": "box", "crate": "box", "tub": "bin", "bucket": "bin", "basket": "bin", "tote": "bin",
            "container": "bin", "table": "desk", "cupboard": "cabinet",
            "cord": "cable", "wire": "cable", "lead": "cable", "cabling": "cable",
            "document": "paper", "envelope": "paper", "magazine": "paper", "sheet": "paper", "note": "paper",
            "sticker": "tag", "label": "tag", "sofa": "couch", "rack": "shelf"}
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
    # What the labeller adds: where the bearing started, the range's own sigma, what the box looked like. None: the old rule.
    cam_x: float | None = None
    cam_y: float | None = None
    sigma_range_m: float = 0.0
    view: "appearance.View | None" = None
    station: int = -1             # the station the keyframe was taken at (-1: not known; VIEW_STATION: at none)
    box: tuple | None = None      # the box in the keyframe's pixels (u1, v1, u2, v2), where the sender has it
    bearing_a: float = 0.0        # the map bearings of the box's left and right columns (with `box`)
    bearing_b: float = 0.0
    ref: tuple | None = None      # (keyframe id, index in that keyframe's list): Store.add_keyframe sets it; stable across a rebuild

    @property
    def at_station(self) -> bool:
        return 0 <= self.station != VIEW_STATION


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
    cov: np.ndarray = field(default=None)                     # of (x, y); isotropic sigma_m**2 unless triangulated
    fused: tuple = field(default=None)                        # (point, covariance) of the single-view average
    rays: list = field(default_factory=list)                  # geometry.Ray, at most MAX_RAYS
    views: list = field(default_factory=list)                 # appearance.View, at most MAX_VIEWS
    kfs: set = field(default_factory=set)                     # every keyframe that named it
    triangulated: bool = False
    stations: set = field(default_factory=set)                # the stations of the keyframes that named it (a view has none)
    contradicted: bool = False                                # the driven line passes through it: not published
    use_stations: bool = False                                # the keyframes say where they were taken (Store._places_told)
    obs: list = field(default_factory=list)                   # Store._obs of the sightings (at most MAX_OBS)
    rev: int = 0                                              # rises whenever the object changes (pair verdict cache)
    refs: set = field(default_factory=set)                    # the Sighting.ref of every sighting it took
    edited: bool = False                                      # an operator's edit in force touches it
    merged_from: list = field(default_factory=list)           # ids an operator's combine folded into it
    members: dict = field(default_factory=dict)               # ref -> the sighting as it was taken (no view): what a split rebuilds from

    def __post_init__(self) -> None:
        if self.cov is None:
            self.cov = geometry.isotropic_cov(self.sigma_m)
        if self.fused is None:
            self.fused = (np.array([self.x_m, self.y_m]), self.cov.copy())

    @property
    def raw_confidence(self) -> float:
        n = max(0.0, self.hits - MISS_WEIGHT * self.misses)
        return 1.0 - CONF_BASE ** n

    @property
    def clutter(self) -> bool:
        return head(self.name) in CLUTTER

    @property
    def from_two_places(self) -> bool:
        """Seen from ESTABLISH_STATIONS stations, or by a view keyframe taken VIEW_APART_M or more from where another
        sighting of it was: a view is no station, but one taken elsewhere is as good as a second one."""
        if len(self.stations) >= ESTABLISH_STATIONS:
            return True
        placed = [s for s in self.members.values() if s.station >= 0 and s.cam_x is not None and s.cam_y is not None]
        return any(math.hypot(v.cam_x - s.cam_x, v.cam_y - s.cam_y) >= VIEW_APART_M
                   for v in placed if not v.at_station for s in placed)

    @property
    def established(self) -> bool:
        """Seen in enough different keyframes (and from two places, where the keyframes say where they were taken)
        and not lost again since."""
        if len(self.kfs) < ESTABLISH_KEYFRAMES:
            return False
        if self.use_stations and not self.from_two_places:
            return False
        return self.raw_confidence >= ESTABLISHED_MIN_CONF

    @property
    def confidence(self) -> float:
        """What is published: the sightings' confidence, but at most TENTATIVE_MAX_CONF until the object is
        established (a reader tells the two apart with `slam.established`)."""
        c = self.raw_confidence
        return c if self.established else min(c, TENTATIVE_MAX_CONF)

    def best_name(self) -> tuple[str, ...]:
        best = self.name
        for w in self.name_order:
            if not best or (self.names[w], len(w)) > (self.names[best], len(best)):
                best = w
        return best


class Store:
    """The objects of one map."""

    def __init__(self, map_id: str = "", *,
                 pair_check: "Callable[[appearance.View, appearance.View], bool | None] | None" = None,
                 rule: str = "calibrated", calibrator: "pairscore.Calibrator | None" = None,
                 judge: "judge_mod.SameItemJudge | None" = None, judge_per_pass: int = 0,
                 merge_p: float | None = None, coseen_veto: int | None = None, auto_split: bool | None = None) -> None:
        self.map_id = map_id
        self.coseen_veto = COSEEN_VETO if coseen_veto is None else coseen_veto
        self.auto_split = AUTO_SPLIT if auto_split is None else auto_split
        # What the store decided itself, kept like an operator's separate (docs/labeller.md, "Splitting"): `cannot` holds
        # these pairs too (the same tuple objects, so `_blocked` can tell them apart); `split_events` waits for whoever
        # persists them (`drain_splits`).
        self.auto_cannot: list[tuple[frozenset, frozenset]] = []
        self.split_events: list[dict] = []
        self._split_checked: dict[int, int] = {}          # object id -> the `rev` at which its members were last checked
        self.rule = rule                                   # "calibrated" (consolidation by scores) or "legacy"
        self.calibrator = calibrator or pairscore.Calibrator()
        self.judge = judge
        self.judge_budget = judge_mod.Budget(judge_per_pass)
        self.merge_p = MERGE_P if merge_p is None else merge_p
        # What an operator said, as sets of sighting refs (not object ids: ids change when the store is rebuilt):
        # `must`: the sightings of each set are one object; `cannot`: no object holds sightings of both sets of a pair.
        self.must: list[frozenset] = []
        self.cannot: list[tuple[frozenset, frozenset]] = []
        self._owner: dict[tuple, int] = {}                 # sighting ref -> the id of the object that holds it
        self._verdicts: dict[tuple[int, int], tuple[int, int, float, bool]] = {}   # (a, b) -> revs, p, undecided
        self.last_pass: dict = {}
        self.tracks: dict[int, Track] = {}
        self._next = 1
        self.reconciled = 0       # sightings merged under a differently written, compatible name
        self.exact = 0            # merged under the same words
        self.created = 0
        self.pair_check = pair_check      # (view, view) -> same? | None when it has no budget; asked of the local model
        self.retired: dict[int, int] = {}                  # retired id -> the id that took its place
        self.stats: collections.Counter = collections.Counter()   # merged_by_*, kept_apart_*, triangulated, ...
        self.paths: collections.Counter = collections.Counter()   # what the appearance said, per candidate looked at
        self.cons_paths: collections.Counter = collections.Counter()   # the same, for consolidation's pairs
        self.merge_ms: list[float] = []                    # per keyframe, the last 200
        self.path: list[tuple[float, float]] = []          # the robot's poses at the keyframes, in order
        self.posed: set[int] = set()                       # the keyframes whose pose is in `path`
        self.gaps: set[int] = set()                        # indices in `path` the robot did not drive to from the one before
        # keyframe id -> the saved maps it came through, outermost first, for those carried into a joined map (joined.py)
        self.blocks: dict[int, tuple[str, ...]] = {}
        self._through: set[tuple[str, ...]] = set()        # the different ones
        self.seen_stations: set[int] = set()               # real ones; `_seen_view`: a view keyframe came too
        self._seen_view = False
        self._segs: np.ndarray | None = None               # (n, 4) the driven segments, rebuilt when the path grew

    def _gate(self, t: Track, s: Sighting) -> float:
        return min(GATE_MAX_M, max(GATE_MIN_M, GATE_SIGMAS * math.hypot(t.sigma_m, s.sigma_m)))

    # -- what the driving says ---------------------------------------------------------------------------
    def note_pose(self, keyframe_id: int, x: float, y: float, gap: bool = False) -> None:
        """The robot was at (x, y) when keyframe `keyframe_id` was taken (keyframes come in the order they were
        taken; one that is noted twice counts once). `gap`: it did not drive there from the pose before (another map's
        first pose, in a joined map)."""
        if keyframe_id in self.posed:
            return
        self.posed.add(keyframe_id)
        if gap:
            self.gaps.add(len(self.path))
        self.path.append((x, y))
        self._segs = None

    def _segments(self) -> np.ndarray:
        if self._segs is None:
            pts = self.path
            segs = [(a[0], a[1], b[0], b[1]) for i, (a, b) in enumerate(zip(pts, pts[1:]), 1)
                    if i not in self.gaps and math.hypot(a[0] - b[0], a[1] - b[1]) <= DRIVEN_MAX_STEP_M]
            segs += [(p[0], p[1], p[0], p[1]) for p in pts]          # a pose alone is a place the robot stood
            self._segs = np.array(segs, dtype=float).reshape(-1, 4)
        return self._segs

    def driven_clearance(self, x: float, y: float) -> float:
        """The distance from (x, y) to the line the robot has driven (consecutive keyframe poses not further apart
        than DRIVEN_MAX_STEP_M, and every pose it stood at); infinity when there is no path."""
        segs = self._segments()
        if segs.size == 0:
            return float("inf")
        ax, ay, bx, by = segs[:, 0], segs[:, 1], segs[:, 2], segs[:, 3]
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        t = np.where(l2 > 0, np.clip(((x - ax) * dx + (y - ay) * dy) / np.where(l2 > 0, l2, 1.0), 0.0, 1.0), 0.0)
        return float(np.min(np.hypot(x - (ax + t * dx), y - (ay + t * dy))))

    def _off_path(self, s: Sighting) -> Sighting | None:
        """The sighting where the driving allows it: as it is when the line the robot drove is far enough from it,
        else moved along its own bearing (the range is the weak part) by at most twice the range's sigma to the
        nearest place that is, else None (the driving contradicts it)."""
        if self.driven_clearance(s.x_m, s.y_m) >= DRIVEN_CLEAR_M:
            return s
        if s.cam_x is None or s.cam_y is None:
            return None
        reach = max(0.3, RANGE_SIGMA_SCALE * s.sigma_range_m)
        c, sn = math.cos(s.yaw_rad), math.sin(s.yaw_rad)
        k = 1
        while k * SNAP_STEP_M <= reach:
            for sign in (1.0, -1.0):
                off = sign * k * SNAP_STEP_M
                x, y = s.x_m + off * c, s.y_m + off * sn
                if (x - s.cam_x) * c + (y - s.cam_y) * sn > 0.1 and self.driven_clearance(x, y) >= DRIVEN_CLEAR_M:
                    self.stats["snapped_off_path"] += 1
                    return dataclasses.replace(s, x_m=x, y_m=y)
            k += 1
        return None

    def _thin_clutter(self, sightings: list[Sighting]) -> list[Sighting]:
        """One keyframe's flat or thin things: a long cable is boxed in several pieces and one bundle in several
        boxes. Clutter of one kind within CLUTTER_JOIN_M of one already taken is the same thing (the better placed
        one stays), and at most CLUTTER_PER_KEYFRAME of a kind are taken."""
        out: list[Sighting] = []
        taken: dict[str, list[Sighting]] = {}
        order = sorted(range(len(sightings)), key=lambda i: sightings[i].sigma_m)
        for i in order:
            s = sightings[i]
            h = head(normalise(s.label))
            if h in CLUTTER:
                group = taken.setdefault(h, [])
                if any(math.hypot(g.x_m - s.x_m, g.y_m - s.y_m) <= CLUTTER_JOIN_M for g in group):
                    self.stats["clutter_joined"] += 1
                    continue
                if len(group) >= CLUTTER_PER_KEYFRAME:
                    self.stats["clutter_capped"] += 1
                    continue
                group.append(s)
            out.append(s)
        out.sort(key=sightings.index)
        return out

    def _in_block(self, t: Track, block: tuple[str, ...]) -> bool:
        """Whether a keyframe that came through the saved maps `block` has a say about this object: only when all of the
        object did too. So each map's objects come back as that map had them, and what is one thing in two maps is
        decided by `consolidate`, whose rule is the stricter one. A keyframe of the map itself (no block) has a say about all."""
        return not block or all(self.blocks.get(k, ())[:len(block)] == block for k in t.kfs)

    def add_keyframe(self, sightings: list[Sighting], t_ns: int, keyframe_id: int,
                     visible=lambda track: False, block: tuple[str, ...] = ()) -> dict[int, str]:
        """Merge one keyframe's sightings; objects that `visible(track)` says the keyframe should have shown and
        that no sighting named take a miss. Returns {track id: "new" | "merged"} for the objects the sightings
        went to. `block`: for a keyframe carried into a joined map, the maps it came through (`_in_block`)."""
        t0 = time.monotonic()
        if block:
            self.blocks[keyframe_id] = block
            self._through.add(block)
        taken: dict[int, str] = {}
        self.seen_stations |= {s.station for s in sightings if s.at_station}
        self._seen_view |= any(s.station == VIEW_STATION for s in sightings)
        for i, s in enumerate(sightings):
            s.ref = (keyframe_id, i)
        for t in self.tracks.values():
            t.use_stations = self._places_told
        if any(s.cam_x is not None for s in sightings):          # the labeller's, with cameras
            sightings = self._thin_clutter(sightings)
            moved = []
            for s in sightings:
                s2 = self._off_path(s)
                if s2 is None:
                    self.stats["rejected_on_driven_path"] += 1
                else:
                    moved.append(s2)
            sightings = moved
        if self.must:         # those an operator placed go first: another sighting of this keyframe cannot take their object
            sightings = sorted(sightings, key=lambda s: not any(s.ref in g for g in self.must))
        for s in sightings:
            words = normalise(s.label)
            if not words:
                continue
            best = self._best_track(s, words, taken)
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
            if t.id not in taken and self._in_block(t, block) and visible(t):
                before = t.confidence
                t.misses += 1
                if abs(before - t.confidence) > 1e-9:
                    t.dirty = True
        self._trim(block)
        self.merge_ms = (self.merge_ms + [(time.monotonic() - t0) * 1000.0])[-200:]
        return taken

    @property
    def _places_told(self) -> bool:
        """Whether the keyframes say where they were taken. A sender that does not leaves station 0 in every one: then
        stations tell nothing, and an object is established by its keyframes alone."""
        return len(self.seen_stations) > 1 or self._seen_view

    # -- deciding ----------------------------------------------------------------------------------------
    @staticmethod
    def _sighting_cov(s: Sighting) -> np.ndarray:
        if s.cam_x is None or s.cam_y is None:
            return geometry.isotropic_cov(max(SIGMA_FLOOR_M, s.sigma_m))
        r = math.hypot(s.x_m - s.cam_x, s.y_m - s.cam_y)
        sa = max(SIGMA_FLOOR_M, RANGE_SIGMA_MIN_M, math.hypot(RANGE_SIGMA_SCALE * s.sigma_range_m, s.depth_m / 4.0))
        # a pose that has drifted (a few centimetres to a few decimetres between keyframes) moves everything it placed
        return geometry.anisotropic_cov(s.yaw_rad, sa, geometry.perp_sigma(r)) + geometry.POSE_DRIFT_M ** 2 * np.eye(2)

    @staticmethod
    def _d2(ax: float, ay: float, ca: np.ndarray, wa: float, bx: float, by: float, cb: np.ndarray,
            wb: float) -> tuple[float, float]:
        """(squared distance of two estimates of one place in units of their covariances and the objects' size, the
        plain distance in metres)."""
        dist = math.hypot(ax - bx, ay - by)
        if dist > MAX_SEPARATION_M:
            return float("inf"), dist
        slack = geometry.extent_slack(wa, wb)
        return geometry.mahalanobis2(ax - bx, ay - by, ca + cb + slack ** 2 * np.eye(2)), dist

    def _decide(self, d2: float, dist: float, names_ok: bool, v: appearance.Verdict, ask,
                counts: collections.Counter, prefix: str, clutter: bool = False) -> tuple[str, tuple] | None:
        """Whether two things are one: (path, rank) to merge, None to keep apart (module docstring)."""
        counts[v.kind] += 1
        kind = v.kind
        if kind == appearance.FEATURES_SAME:
            need = appearance.SAME_INLIERS if names_ok else appearance.SAME_INLIERS_CONFIDENT
            confident = v.inliers >= appearance.SAME_INLIERS_CONFIDENT
            limit = WIDE_D2 if confident else MID_D2
            reach = FEATURE_REACH_M if confident else FEATURE_REACH_M * 0.7
            if v.inliers >= need and (d2 <= limit or dist <= reach):
                return "appearance", (0, -v.inliers, d2)
            if names_ok and d2 <= NARROW_D2:
                return "ray", (1, d2, 0)
            return None
        if kind in (appearance.FEATURES_DIFFERENT, appearance.COLOUR_DIFF):
            if names_ok and d2 <= NARROW_D2:
                self.stats[prefix + "kept_apart_by_appearance"] += 1
            return None
        if d2 > NARROW_D2:
            return None
        if (kind == appearance.NEUTRAL and v.colour > appearance.COLOUR_NEUTRAL_MAX
                and not (clutter or d2 <= COLOUR_EXEMPT_D2)):
            # (A thin or flat thing's crop is mostly what is behind it, so its colours say nothing about it; and two
            # sightings that agree this well on where it is are one thing whatever the colours.)
            if names_ok:
                self.stats[prefix + "kept_apart_by_colour"] += 1
            return None
        if names_ok:
            return "ray", (1, d2, 0)
        if kind == appearance.COLOUR_SIMILAR and ask is not None:
            got = ask()
            if got is True:
                counts["model_same"] += 1
                return "model", (0.5, d2, 0)
            counts["model_different" if got is False else "model_skipped"] += 1
        return None

    # -- what an operator said ---------------------------------------------------------------------------
    def _blocked(self, refs_a, refs_b, operator_only: bool = False) -> bool:
        """Whether a `cannot` pair puts one side's sightings in `refs_a` and the other's in `refs_b`. `operator_only`
        leaves out the splits the store made itself (`auto_cannot`): an operator's combine outranks them."""
        for pair in self.cannot:
            if operator_only and any(pair is p for p in self.auto_cannot):
                continue
            x, y = pair
            if (not x.isdisjoint(refs_a) and not y.isdisjoint(refs_b)) or (not y.isdisjoint(refs_a) and not x.isdisjoint(refs_b)):
                return True
        return False

    def _forced(self, s: Sighting) -> Track | None:
        """The object a `must` set says this sighting belongs to: the one holding the set's other sightings, also when that
        one has a sighting of this keyframe already (what the operator made one, a keyframe may name twice). Left to the
        free choice instead, the second sighting could go to a bystander, and `apply_must` would fold that in whole."""
        if s.ref is None or not self.must:
            return None
        for g in self.must:
            if s.ref in g:
                owners = sorted({self._owner[r] for r in g if r in self._owner})
                for o in owners:
                    t = self.tracks.get(o)
                    if t is not None and not self._blocked({s.ref}, t.refs, operator_only=True):
                        return t
        return None

    def apply_must(self) -> list[tuple[int, int]]:
        """Merge the objects that hold sightings of one `must` set (the lowest id survives); [(survivor, retired)]."""
        done = []
        for g in self.must:
            while True:
                owners = sorted({self._owner[r] for r in g if r in self._owner and self._owner[r] in self.tracks})
                if len(owners) < 2:
                    break
                a, b = self.tracks[owners[0]], self.tracks[owners[1]]
                if self._blocked(a.refs, b.refs, operator_only=True):
                    break
                self.stats["merged_by_operator"] += 1
                self._absorb(a, b)
                done.append((a.id, b.id))
        return done

    def mark_edited(self) -> None:
        sets = list(self.must) + [x for p in self.cannot for x in p]
        for t in self.tracks.values():
            e = any(not g.isdisjoint(t.refs) for g in sets)
            if e != t.edited:
                t.edited, t.dirty = e, True

    def adopt_ids(self, previous: dict[tuple, int], next_id: int, hints: dict[tuple, int] | None = None) -> dict[int, int]:
        """After a rebuild: give the objects the ids their sightings had before (`previous`: ref -> old id), so a
        console that holds an id still holds the same thing. An object takes the lowest old id among those its sightings
        had, that no larger share has taken; an object with none free gets a new id from `next_id` on. Returns
        {old id: the id that took over most of its sightings} for the ids that went."""
        if hints:       # an id a combine took over (it is in no object now) goes back to the sightings it had
            gone = {i for i in hints.values() if i not in set(previous.values())}
            previous = {**previous, **{r: i for r, i in hints.items() if i in gone}}
        order = sorted(self.tracks.values(), key=lambda t: (-len(t.refs), t.id))
        claimed: dict[int, int] = {}            # old id -> the track (by temporary key) that took it
        mapping: dict[int, int] = {}
        nxt = next_id
        for t in order:
            olds = sorted({previous[r] for r in t.refs if r in previous})
            free = [o for o in olds if o not in claimed]
            if free:
                mapping[t.id] = free[0]
                claimed[free[0]] = t.id
            else:
                back = collections.Counter(hints[r] for r in t.refs if hints and r in hints and hints[r] not in claimed)
                if back:                         # an id an undone combine had taken over: it comes back
                    mapping[t.id] = back.most_common(1)[0][0]
                    claimed[mapping[t.id]] = t.id
                else:
                    mapping[t.id] = nxt
                    nxt += 1
        tracks = {}
        for t in self.tracks.values():
            t.id = mapping[t.id]
            tracks[t.id] = t
        self.tracks = tracks
        self._owner = {r: t.id for t in tracks.values() for r in t.refs}
        self._next = nxt
        self._verdicts.clear()
        self._split_checked.clear()         # (keyed by object id: the ids are others now)
        went = {}
        for old in {o for o in previous.values()} - set(tracks):
            share = collections.Counter(self._owner[r] for r, o in previous.items() if o == old and r in self._owner)
            if share:
                went[old] = share.most_common(1)[0][0]
        self.retired.update(went)
        return went

    def _best_track(self, s: Sighting, words: tuple[str, ...], taken: dict[int, str]) -> Track | None:
        forced = self._forced(s)
        if forced is not None:
            self.stats["merged_by_operator"] += 1
            return forced
        got = self._best_track_free(s, words, taken)
        if got is not None and self.cannot and s.ref is not None and self._blocked({s.ref}, got.refs):
            self.stats["kept_apart_by_operator"] += 1
            return None
        return got

    def _best_track_free(self, s: Sighting, words: tuple[str, ...], taken: dict[int, str]) -> Track | None:
        block = self.blocks.get(s.keyframe_id, ())
        if s.cam_x is None or s.cam_y is None:        # the old rule
            best, best_d = None, 0.0
            for t in self.tracks.values():
                if t.id in taken or not compatible(words, t.name) or not self._in_block(t, block):
                    continue
                d = math.hypot(t.x_m - s.x_m, t.y_m - s.y_m)
                if d <= self._gate(t, s) and (best is None or d < best_d):
                    best, best_d = t, d
            if best is not None:
                self.stats["merged_by_position"] += 1
            return best
        cs = self._sighting_cov(s)
        cands = []
        for t in self.tracks.values():
            if t.id in taken or s.keyframe_id in t.kfs or not self._in_block(t, block):
                continue
            d2, dist = self._d2(t.x_m, t.y_m, t.cov, t.width_m, s.x_m, s.y_m, cs, s.width_m)
            if d2 <= WIDE_D2 or dist <= FEATURE_REACH_M:
                cands.append((d2, dist, t, compatible(words, t.name)))
        # The nearest in metres, not in sigmas (an object with a wide covariance is "near" everything): up to
        # MAX_CANDIDATES with compatible names, and a few with other names (only a confident match joins those).
        cands.sort(key=lambda c: c[1])
        cands = ([c for c in cands if c[3]][:MAX_CANDIDATES] + [c for c in cands if not c[3]][:MAX_OTHER_NAMES])
        accepted = []
        for d2, dist, t, names_ok in cands:
            v = appearance.compare(s.view, t.views)
            ask = None
            if self.pair_check is not None and s.view is not None and t.views:
                ask = functools.partial(self.pair_check, s.view, v.best or t.views[-1])
            got = self._decide(d2, dist, names_ok, v, ask, self.paths, "", head(words) in CLUTTER)
            if got is not None:
                accepted.append((got[1], got[0], t))
        if not accepted:
            return None
        accepted.sort(key=lambda a: a[0])
        _, path, t = accepted[0]
        self.stats["merged_by_" + path] += 1
        return t

    def _refit(self, t: Track) -> None:
        """Position from the rays when they pin it down, else from the single-view average."""
        point, cov = t.fused
        fix = geometry.triangulate(t.rays, float(point[0]), float(point[1]), geometry.sigma_of(cov))
        if fix is not None:
            t.x_m, t.y_m, t.cov = fix
            if not t.triangulated:
                self.stats["triangulated"] += 1
            t.triangulated = True
        else:
            t.x_m, t.y_m, t.cov = float(point[0]), float(point[1]), cov
            t.triangulated = False
        t.sigma_m = max(SIGMA_FLOOR_M, geometry.sigma_of(t.cov))

    def _take_view(self, t: Track, s: Sighting) -> None:
        if s.view is None:
            return
        v = s.view
        v._sift_inliers.clear()
        gap = min((appearance._angle_gap(appearance.azimuth(v, t.x_m, t.y_m), appearance.azimuth(o, t.x_m, t.y_m))
                   for o in t.views), default=math.pi)
        if gap < appearance.MIN_AZIMUTH_GAP_RAD and len(t.views) >= appearance.MAX_VIEWS:
            near = min(t.views, key=lambda o: appearance._angle_gap(appearance.azimuth(v, t.x_m, t.y_m),
                                                                    appearance.azimuth(o, t.x_m, t.y_m)))
            if v.area <= near.area:
                return
        t.views.append(v)
        t.views = appearance.keep_diverse(t.views, t.x_m, t.y_m)

    @staticmethod
    def _ray(s: Sighting) -> geometry.Ray:
        return geometry.Ray(s.cam_x, s.cam_y, s.yaw_rad, max(SIGMA_FLOOR_M, s.sigma_range_m), s.keyframe_id,
                            r_m=math.hypot(s.x_m - s.cam_x, s.y_m - s.cam_y), depth_m=s.depth_m)

    @staticmethod
    def _obs(s: Sighting) -> tuple:
        """What the same-station rule needs of a sighting: (station, keyframe, bearing interval, box rows, box width,
        camera x, camera y). A view's station is -1, not known: two views are not from one station."""
        u1, v1, u2, v2 = s.box
        lo, hi = sorted((s.bearing_a, s.bearing_b))
        return (s.station if s.at_station else -1, s.keyframe_id, lo, hi, v1, v2, u2 - u1, s.cam_x, s.cam_y)

    def _new(self, s: Sighting, words: tuple[str, ...]) -> Track:
        t = Track(id=self._next, x_m=s.x_m, y_m=s.y_m, sigma_m=max(SIGMA_FLOOR_M, s.sigma_m), width_m=s.width_m,
                  depth_m=s.depth_m, height_m=s.height_m, yaw_rad=s.yaw_rad, first_seen_ns=s.t_ns,
                  last_seen_ns=s.t_ns, hits=1, names={words: 1}, name_order=[words], name=words,
                  display={words: " ".join(s.label.lower().split())}, keyframe_ids=[s.keyframe_id],
                  kfs={s.keyframe_id}, stations={s.station} if s.at_station else set(),
                  use_stations=self._places_told)
        if s.cam_x is not None and s.cam_y is not None:
            t.cov = self._sighting_cov(s)
            t.fused = (np.array([s.x_m, s.y_m]), t.cov.copy())
            t.sigma_m = max(SIGMA_FLOOR_M, geometry.sigma_of(t.cov))
            t.rays = [self._ray(s)]
            t.obs = [self._obs(s)] if s.box is not None else []
            if s.view is not None:
                t.views = [s.view]
        self._next += 1
        self.tracks[t.id] = t
        if s.ref is not None:
            t.refs.add(s.ref)
            t.members[s.ref] = dataclasses.replace(s, view=None)
            self._owner[s.ref] = t.id
        return t

    def _merge(self, t: Track, s: Sighting, words: tuple[str, ...]) -> None:
        if s.cam_x is None or s.cam_y is None:
            wo, wn = 1.0 / t.sigma_m ** 2, 1.0 / max(SIGMA_FLOOR_M, s.sigma_m) ** 2
            t.x_m = (wo * t.x_m + wn * s.x_m) / (wo + wn)
            t.y_m = (wo * t.y_m + wn * s.y_m) / (wo + wn)
            t.sigma_m = max(SIGMA_FLOOR_M, 1.0 / math.sqrt(wo + wn))
            t.cov = geometry.isotropic_cov(t.sigma_m)
            t.fused = (np.array([t.x_m, t.y_m]), t.cov.copy())
        else:
            p, c = geometry.fuse(t.fused[0], t.fused[1], np.array([s.x_m, s.y_m]), self._sighting_cov(s))
            t.fused = (p, c)
            t.rays = geometry.thin_rays(t.rays + [self._ray(s)])
            if s.box is not None:
                t.obs = (t.obs + [self._obs(s)])[-MAX_OBS:]
            self._refit(t)
            self._take_view(t, s)
        t.kfs.add(s.keyframe_id)
        if s.at_station:
            t.stations.add(s.station)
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
        t.rev += 1
        if s.ref is not None:
            t.refs.add(s.ref)
            t.members[s.ref] = dataclasses.replace(s, view=None)
            self._owner[s.ref] = t.id

    # -- consolidating what is there ---------------------------------------------------------------------
    def _pair_verdict(self, a: Track, b: Track) -> appearance.Verdict:
        """b's views against a's: the strongest thing any pair of them says."""
        verdicts = [appearance.compare(vb, a.views) for vb in b.views] if a.views else []
        same = [v for v in verdicts if v.kind == appearance.FEATURES_SAME]
        if same:
            return max(same, key=lambda v: v.inliers)
        for kind in (appearance.FEATURES_DIFFERENT,):
            for v in verdicts:
                if v.kind == kind:
                    return v
        real = [v for v in verdicts if v.kind != appearance.NO_CROP]
        if real and all(v.kind == appearance.COLOUR_DIFF for v in real):
            return real[0]
        for v in real:
            if v.kind == appearance.COLOUR_SIMILAR:
                return v
        return real[0] if real else appearance.Verdict(appearance.NO_CROP)

    def evidence(self, a: Track, b: Track) -> pairscore.PairEvidence:
        """Everything the scorers need to know about a pair of objects (not the model's answer)."""
        d2, dist, chi2 = pairscore.geometry_of(a, b, MAX_SEPARATION_M)
        both = len(a.kfs & b.kfs)
        return pairscore.PairEvidence(a, b, self._pair_verdict(a, b), compatible(a.name, b.name), d2, dist, chi2,
                                      pairscore.stitch_count(a, b), both / max(1, min(len(a.kfs), len(b.kfs))))

    # -- consolidating, the calibrated rule ----------------------------------------------------------------
    def _candidate_pairs(self) -> list[tuple[float, Track, Track]]:
        """Pairs of objects of compatible names less than MAX_SEPARATION_M apart (by their positions), found through a
        grid of that cell size, nearest first: no all-pairs scan."""
        cell = MAX_SEPARATION_M + 0.5
        grid: dict[tuple[int, int], list[Track]] = collections.defaultdict(list)
        for t in self.tracks.values():
            grid[(math.floor(t.x_m / cell), math.floor(t.y_m / cell))].append(t)
        out = []
        for (cx, cy), here in grid.items():
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    there = grid.get((cx + dx, cy + dy))
                    if not there:
                        continue
                    for a in here:
                        for b in there:
                            if a.id >= b.id or not compatible(a.name, b.name) or self._coseen_vetoed(a, b):
                                continue
                            if self.cannot and self._blocked(a.refs, b.refs):
                                continue
                            d = math.hypot(a.x_m - b.x_m, a.y_m - b.y_m)
                            if d <= MAX_SEPARATION_M + 0.3:
                                out.append((d, a, b))
        out.sort(key=lambda c: (c[0], c[1].id, c[2].id))
        return out

    def pair_probability(self, a: Track, b: Track, ask: bool = True) -> tuple[float, bool, dict]:
        """(probability that a and b are one thing, undecided, scores): the scorers through the calibrator; a pair
        that lies in the band `JUDGE_BAND` and is near enough is put to the judge (when there is one and the pass has
        budget left) and the model's log-odds join the scores. `undecided` is True when the judge was wanted and
        could not be asked."""
        e = self.evidence(a, b)
        sc = pairscore.scores(e)
        p = self.calibrator.probability(sc)
        undecided = False
        if (self.judge is not None and ask and e.names_ok and a.views and b.views and e.dist <= JUDGE_MAX_M
                and JUDGE_BAND[0] <= p < self.merge_p):
            j = self.judge.judge_tracks(a.views, b.views, self.judge_budget)
            if j is None:
                undecided = True
            elif j.same is not None:
                e.vlm = j.logit
                sc = pairscore.scores(e)
                p = self.calibrator.probability(sc)
                self.stats["judge_yes" if j.same else "judge_no"] += 1
        return p, undecided, sc

    def consolidate(self, max_pairs: int | None = None) -> list[tuple[int, int]]:
        """One consolidation pass (docs/labeller.md, "Consolidation"): every pair of objects of compatible names within
        MAX_SEPARATION_M (a grid finds them) whose verdict is not already known for the objects as they are now gets
        scored (scorers, calibrator, and the judge for pairs in the band); pairs at or over `merge_p` are merged,
        the most probable first, the older id surviving. At most `max_pairs` (CONSOLIDATE_NEW_PAIRS) pairs are newly
        scored in one pass, nearest first, and the rest wait for the next: nothing starves, because pairs already
        scored are skipped until one of the two changes. Returns [(survivor, retired)]."""
        if self.rule == "legacy":
            return self._consolidate_legacy(CONSOLIDATE_PAIRS if max_pairs is None else max_pairs)
        t0 = time.monotonic()
        self.stats["consolidation_passes"] += 1
        forced = self.apply_must() if self.must else []
        budget = CONSOLIDATE_NEW_PAIRS if max_pairs is None else max_pairs
        if self.judge is not None:
            self.judge_budget.reset()
        cands = self._candidate_pairs()
        want = []
        fresh = deferred = 0
        for d, a, b in cands:
            key = (a.id, b.id)
            ent = self._verdicts.get(key)
            if ent is not None and ent[0] == a.rev and ent[1] == b.rev and not (ent[3] and self.judge is not None):
                p = ent[2]
            else:
                if fresh >= budget:
                    deferred += 1
                    continue
                fresh += 1
                p, undecided, _ = self.pair_probability(a, b)
                self._verdicts[key] = (a.rev, b.rev, p, undecided)
            if p >= self.merge_p:
                want.append((-p, a.id, b.id, a.rev, b.rev))
        want.sort()
        done: list[tuple[int, int]] = list(forced)
        for _, ia, ib, ra, rb in want:
            a, b = self.tracks.get(ia), self.tracks.get(ib)
            if a is None or b is None:
                continue
            if (a.rev, b.rev) != (ra, rb):         # one of them took part in a merge earlier in this pass
                p, _, _ = self.pair_probability(a, b, ask=False)
                self._verdicts[(ia, ib)] = (a.rev, b.rev, p, False)
                if p < self.merge_p:
                    continue
            if (self.cannot and self._blocked(a.refs, b.refs)) or self._coseen_vetoed(a, b):
                continue
            self.stats["consolidated_by_score"] += 1
            self._absorb(a, b)
            done.append((a.id, b.id))
        ms = (time.monotonic() - t0) * 1000.0
        self.last_pass = {"ms": round(ms, 1), "candidates": len(cands), "scored": fresh, "deferred": deferred,
                          "merged": len(done)}
        self.stats["consolidation_ms"] += int(ms)
        self.stats["consolidation_deferred"] += deferred
        if self.auto_split:
            self.split_contradicted()
        return done

    # -- splitting what the evidence contradicts -------------------------------------------------------------
    def _coseen_vetoed(self, a: Track, b: Track) -> bool:
        """Two objects named in `coseen_veto` or more of the same keyframes are two things: a keyframe names a thing once,
        and the incremental rule never gives an object two sightings of one keyframe. (A veto of 0 is off.)"""
        return bool(self.coseen_veto) and len(a.kfs & b.kfs) >= self.coseen_veto

    def _atoms(self, refs) -> dict[tuple, int]:
        """What an operator made one among `refs`, which no split cuts: ref -> a number shared by the sightings of one `must`
        set (or of sets that overlap). A sighting no operator placed is not in it."""
        return {r: i for i, g in enumerate(join_sets([g.intersection(refs) for g in self.must])) for r in g}

    def split_contradicted(self) -> list[tuple[int, list[int]]]:
        """The purity check of an object's own members: an object that holds two sightings of one keyframe is two things
        (the same contradiction `_best_track` refuses at the incremental step, which a consolidation chain A~C, C~B can
        still produce when A and B were named together), unless an operator's combine says otherwise. It is split into one
        object per group; the group with most sightings keeps the id, the others get new ones. Each pair of groups becomes
        a `cannot` pair (kept in `auto_cannot`, and as an event for `drain_splits`), so no later pass merges them again.
        Returns [(old id, [the ids it became])]."""
        out = []
        for t in list(self.tracks.values()):
            if self._split_checked.get(t.id) == t.rev:
                continue
            self._split_checked[t.id] = t.rev
            groups = self._contradiction_groups(t)
            if len(groups) > 1:
                out.append((t.id, self._split(t, groups)))
        return out

    def _contradiction_groups(self, t: Track) -> list[list[tuple]]:
        """[refs of each group] when `t` holds two sightings of one keyframe that no operator made one, else [t's refs].
        The sightings of the first such keyframe start a group each (those of one `must` set start one together); every
        other member joins the group of the nearest of them (a `must` set's sightings stay together); a group that still
        holds two sightings of one keyframe is split again."""
        atom = self._atoms(t.members)
        by_kf: dict[int, list[tuple]] = collections.defaultdict(list)
        for r in t.members:
            by_kf[r[0]].append(r)
        for kf in sorted(by_kf):
            seeds = sorted(by_kf[kf])
            if len({atom.get(s, s) for s in seeds}) > 1:
                break
        else:
            return [sorted(t.members)]
        groups: list[list[tuple]] = []
        by_atom: dict[int, int] = {}
        group_of: dict[tuple, int] = {}              # seed -> its group
        for s in seeds:
            if s in atom and atom[s] in by_atom:
                group_of[s] = by_atom[atom[s]]
                groups[group_of[s]].append(s)
                continue
            group_of[s] = len(groups)
            if s in atom:
                by_atom[atom[s]] = len(groups)
            groups.append([s])
        for r in sorted(t.members):
            if r in group_of:
                continue
            m = t.members[r]
            if r in atom and atom[r] in by_atom:
                i = by_atom[atom[r]]
            else:
                i = group_of[min(seeds, key=lambda s: (math.hypot(m.x_m - t.members[s].x_m, m.y_m - t.members[s].y_m), s))]
                if r in atom:
                    by_atom[atom[r]] = i
            groups[i].append(r)
        out: list[list[tuple]] = []
        for g in groups:
            out.extend(self._regroup(t, g))
        return out

    def _regroup(self, t: Track, refs: list[tuple]) -> list[list[tuple]]:
        """`refs` again through `_contradiction_groups` (a smaller object each time, so it ends)."""
        probe = Track(id=-1, x_m=0.0, y_m=0.0, sigma_m=1.0, width_m=0.0, depth_m=0.0, height_m=0.0, yaw_rad=0.0,
                      first_seen_ns=0, last_seen_ns=0)
        probe.members = {r: t.members[r] for r in refs}
        return self._contradiction_groups(probe)

    def _split(self, t: Track, groups: list[list[tuple]]) -> list[int]:
        """Replace `t` by one object per group (rebuilt from the members; the views stay with the group whose sighting
        they were made from) and remember that the groups are never merged."""
        groups = sorted(groups, key=lambda g: (-len(g), g[0]))
        old_views = list(t.views)
        old_id, old_misses, old_edited = t.id, t.misses, t.edited
        del self.tracks[old_id]
        ids, made = [], []
        first_next = self._next
        for n, g in enumerate(groups):
            members = sorted(g, key=lambda r: (t.members[r].t_ns, r))
            nt = None
            for r in members:
                s = t.members[r]
                words = normalise(s.label)
                if nt is None:
                    nt = self._new(s, words)
                else:
                    self._merge(nt, s, words)
            kfs = {r[0] for r in g}
            nt.views = [v for v in old_views if v.kf in kfs]
            nt.misses = old_misses
            nt.edited = old_edited
            nt.dirty = True
            if n == 0:                                    # the largest group keeps the id (and the id after it is free again)
                del self.tracks[nt.id]
                self._next = first_next
                nt.id = old_id
                self.tracks[old_id] = nt
                for r in nt.refs:
                    self._owner[r] = old_id
            ids.append(nt.id)
            made.append(nt)
        sets = [frozenset(g) for g in groups]
        for i in range(len(sets)):
            for j in range(i + 1, len(sets)):
                pair = (sets[i], sets[j])
                self.auto_cannot.append(pair)
                self.cannot.append(pair)
        kfs = sorted({r[0] for r in t.members if sum(1 for q in t.members if q[0] == r[0]) > 1})
        self.split_events.append({"reason": "same_keyframe", "keyframes": kfs, "from": old_id, "ids": ids,
                                  "groups": [sorted(g) for g in groups]})
        self.stats["tracks_split"] += 1
        for nt in made:
            self._split_checked[nt.id] = nt.rev
        self._verdicts = {k: v for k, v in self._verdicts.items() if old_id not in k and not set(k) & set(ids)}
        return ids

    def drain_splits(self) -> list[dict]:
        """The splits made since the last call (the service writes them to the map's `splits.jsonl`)."""
        out, self.split_events = self.split_events, []
        return out

    def set_constraints(self, must: list, cannot: list, auto_cannot: list | None = None) -> None:
        """An operator's constraints (edits.EditLog.constraints) and the splits already made (splits.SplitLog.cannot)."""
        self.must = list(must)
        self.auto_cannot = list(auto_cannot or [])
        self.cannot = list(cannot) + self.auto_cannot

    def _consolidate_legacy(self, max_pairs: int = CONSOLIDATE_PAIRS) -> list[tuple[int, int]]:
        """The pass of before 2026-12-11: the same decision as for a sighting, over the `max_pairs` nearest of the
        pairs whose positions agree in sigmas (kept for the replay's 'before' column)."""
        self.stats["consolidation_passes"] += 1
        tracks = sorted(self.tracks.values(), key=lambda t: t.id)
        pairs = []
        for i, a in enumerate(tracks):
            for b in tracks[i + 1:]:
                if a.kfs & b.kfs:
                    continue
                d2, dist = self._d2(a.x_m, a.y_m, a.cov, a.width_m, b.x_m, b.y_m, b.cov, b.width_m)
                if d2 <= WIDE_D2 or dist <= FEATURE_REACH_M:
                    pairs.append((dist, a.id, b.id))
        pairs.sort()
        done: list[tuple[int, int]] = []
        for d2, ia, ib in pairs[:max_pairs]:
            a, b = self.tracks.get(ia), self.tracks.get(ib)
            if a is None or b is None or (a.kfs & b.kfs):
                continue
            d2, dist = self._d2(a.x_m, a.y_m, a.cov, a.width_m, b.x_m, b.y_m, b.cov, b.width_m)
            v = self._pair_verdict(a, b)
            ask = None
            if self.pair_check is not None and a.views and b.views:
                ask = functools.partial(self.pair_check, b.views[-1], a.views[-1])
            got = self._decide(d2, dist, compatible(b.name, a.name), v, ask, self.cons_paths, "consolidation_",
                               a.clutter and b.clutter)
            if got is not None:
                self.stats["consolidated_by_" + got[0]] += 1
                self._absorb(a, b)
                done.append((a.id, b.id))
        return done

    def _absorb(self, a: Track, b: Track) -> None:
        """Fold b into a (a is the older id) and retire b."""
        n = a.hits + b.hits
        a.width_m = (a.width_m * a.hits + b.width_m * b.hits) / n
        a.depth_m = (a.depth_m * a.hits + b.depth_m * b.hits) / n
        heights = [(t.height_m, t.hits) for t in (a, b) if t.height_m > 0]
        a.height_m = sum(h * k for h, k in heights) / sum(k for _, k in heights) if heights else 0.0
        a.yaw_rad = a.yaw_rad if a.last_seen_ns >= b.last_seen_ns else b.yaw_rad
        a.hits = n
        a.misses = min(a.misses, b.misses)
        a.first_seen_ns = min(a.first_seen_ns, b.first_seen_ns)
        a.last_seen_ns = max(a.last_seen_ns, b.last_seen_ns)
        for w in b.name_order:
            if w not in a.names:
                a.name_order.append(w)
                a.display[w] = b.display[w]
            a.names[w] = a.names.get(w, 0) + b.names[w]
        a.name = a.best_name()
        a.keyframe_ids = sorted(set(a.keyframe_ids) | set(b.keyframe_ids))[-MAX_KEYFRAME_IDS:]
        a.kfs |= b.kfs
        a.stations |= b.stations
        a.fused = geometry.fuse(a.fused[0], a.fused[1], b.fused[0], b.fused[1])
        a.rays = geometry.thin_rays(a.rays + b.rays)
        self._refit(a)
        a.views = appearance.keep_diverse(a.views + b.views, a.x_m, a.y_m)
        a.obs = (a.obs + b.obs)[-MAX_OBS:]
        a.dirty = True
        a.rev += 1
        a.refs |= b.refs
        a.members.update(b.members)
        for r in b.refs:
            self._owner[r] = a.id
        a.merged_from = sorted(set(a.merged_from) | set(b.merged_from))
        del self.tracks[b.id]
        self.retired[b.id] = a.id
        self.stats["tracks_consolidated"] += 1

    def memory(self) -> dict[str, int]:
        """What the views hold: their number and bytes (crop JPEGs, features, colours), the rays' number."""
        views = [v for t in self.tracks.values() for v in t.views]
        return {"views": len(views), "view_bytes": sum(v.nbytes for v in views),
                "rays": sum(len(t.rays) for t in self.tracks.values()),
                "triangulated_now": sum(1 for t in self.tracks.values() if t.triangulated)}

    def _trim(self, block: tuple[str, ...] = ()) -> None:
        # A joined map has room for the objects of each of its maps, and a keyframe of one of them drops none of another's.
        limit = MAX_OBJECTS * max(1, sum(b[:len(block)] == block for b in self._through))
        if len(self.tracks) <= limit:
            return
        dead = sorted((t for t in self.tracks.values() if self._in_block(t, block)), key=lambda t: (t.confidence, t.last_seen_ns))
        for t in dead[:max(0, len(dead) - limit)]:
            del self.tracks[t.id]

    def snapshot(self) -> list[pb.MapObject]:
        """The published objects: those at or above PUBLISH_MIN, by id, except those the driving contradicts (the
        line the robot drove runs through them; they keep their ids and come back if the line proves not to)."""
        out = []
        for t in sorted(self.tracks.values(), key=lambda t: t.id):
            if t.confidence < PUBLISH_MIN:
                continue
            now = self.driven_clearance(t.x_m, t.y_m) < DRIVEN_CLEAR_M
            if now != t.contradicted:
                t.contradicted, t.dirty = now, True
                self.stats["suppressed_on_driven_path" if now else "restored_off_driven_path"] += 1
            if t.contradicted:
                continue
            out.append(pb.MapObject(id=t.id, label=t.display[t.name], confidence=round(t.confidence, 3), x_m=t.x_m,
                                    y_m=t.y_m, size_x_m=t.depth_m, size_y_m=t.width_m, yaw_rad=t.yaw_rad,
                                    height_m=t.height_m, keyframe_ids=t.keyframe_ids, first_seen_ns=t.first_seen_ns,
                                    last_seen_ns=t.last_seen_ns, operator_edited=t.edited,
                                    merged_from=t.merged_from))
        return out

    def take_dirty(self) -> bool:
        changed = any(t.dirty for t in self.tracks.values())
        for t in self.tracks.values():
            t.dirty = False
        return changed
