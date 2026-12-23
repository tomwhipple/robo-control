"""The hand-checked pairs of tests/data/consolidation/ and the replay that scores a rule against them.

Four maps (three tuned on, one held out) were replayed from the labeller's recorded model replies; for each, the
fixture keeps what a replay needs (every sighting with its crop, the keyframes' poses, the occupancy the visibility
test used) and the hand verdicts: pairs of objects the replay's legacy rule had kept apart, each judged by looking at
both crops and both whole keyframes: S the same physical thing, D two things, U could not tell. A pair is stored as
the *sighting refs* (keyframe id, index in that keyframe's list) of each object, so any rule can be scored on it: a
pair is merged when the refs of both sides end up mostly in one object.

Files, per map `<map>`:
  <map>.json          map, camera, occupancy grids, keyframes, sightings (fields of merge.Sighting, `view` when a crop
                      is stored), pairs (a, b = the ids in the recorded legacy replay, verdict, labels, refs, show_*)
  <map>.crops.zip     `<kf>-<i>.jpg`: the sighting's crop (at most 192 px on its long side)
  <map>.keyframes.zip `<kf>.jpg`: whole keyframes the pairs' pictures show (360 px wide); `keyframe_px` in the json
                      gives each one's size, `full_px` the original size the boxes are in.

    from robo.labeller import fixture
    for pair in fixture.pairs():             # all four maps
        pair.map, pair.verdict, pair.crop_a, pair.crop_b, pair.keyframe_a ...
    fm = fixture.load("map-20261211-163337")
    st = fixture.replay(fm, rule="calibrated")
    res = fixture.evaluate(fm, st)           # [(pair, merged)]
"""
from __future__ import annotations

import base64
import hashlib
import json
import zipfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from robo.labeller import appearance, merge, placement

DIR = Path(__file__).resolve().parents[2] / "tests" / "data" / "consolidation"
HELD_OUT = "map-20261211-163337"
CONSOLIDATE_EVERY = 15        # keyframes between consolidation passes, as the live service does


@dataclass
class Pair:
    map: str
    a: int                    # the objects' ids in the recorded legacy replay (informational)
    b: int
    verdict: str              # "S", "D" or "U"
    label_a: str
    label_b: str
    refs_a: list[tuple[int, int]]
    refs_b: list[tuple[int, int]]
    show_a: tuple[int, int]
    show_b: tuple[int, int]
    crop_a: bytes = b""       # the crop of the sighting shown for each side (JPEG)
    crop_b: bytes = b""
    keyframe_a: bytes = b""   # the whole keyframe it was in (JPEG, downscaled)
    keyframe_b: bytes = b""
    box_a: tuple = ()         # that sighting's box, in the full-size keyframe's pixels
    box_b: tuple = ()

    @property
    def key(self) -> str:
        return f"{self.map}:{self.a}-{self.b}"


@dataclass
class FixtureMap:
    name: str
    held_out: bool
    camera: object
    kfs: list[dict]
    sightings: dict[int, list[merge.Sighting]]
    pairs: list[Pair]
    _occ: list = field(default_factory=list)
    _pb: dict = field(default_factory=dict)

    def visible(self, kf_id: int):
        """The `visible(track)` callable the live service gives Store.add_keyframe (placement.in_view + occupancy)."""
        k = next((k for k in self.kfs if k["id"] == kf_id), None)
        if k is None or "pb" not in k:
            return lambda t: False
        import robo_v1_pb2 as pb
        kf = pb.Keyframe()
        kf.ParseFromString(base64.b64decode(k["pb"]))
        return placement.visible_fn(kf.pose, kf.pan_rad, self.camera, self._occ[k["occ"]], k.get("length", False))


def names() -> list[str]:
    return sorted(p.name[:-len(".json")] for p in DIR.glob("map-*.json"))


def load(name: str, directory: Path | None = None) -> FixtureMap:
    d = directory or DIR
    doc = json.loads((d / f"{name}.json").read_text())
    from robo.labeller.placement import Camera, OccupancyView
    cam = Camera(**doc["camera"])
    occs = []
    for o in doc["occ"]:
        cells = np.zeros(tuple(o["shape"]), bool)
        for r, c in o["cells"]:
            cells[r, c] = True
        occs.append(OccupancyView(cells, o["cx0"], o["cy0"], o["cell_m"]))
    crops = zipfile.ZipFile(d / f"{name}.crops.zip")
    kfz = zipfile.ZipFile(d / f"{name}.keyframes.zip")
    kfpx = doc["keyframe_px"]
    full_w = doc["full_px"][0]
    sightings: dict[int, list[merge.Sighting]] = {}
    fields = {f for f in merge.Sighting.__dataclass_fields__}
    for e in doc["sightings"]:
        v = e.get("view")
        kw = {k: e[k] for k in fields if k in e and k != "view"}
        if kw.get("box") is not None:
            kw["box"] = tuple(kw["box"])
        s = merge.Sighting(**kw)
        if v is not None:
            s.view = appearance.view_from_jpeg(crops.read(f"{e['kf']}-{e['i']}.jpg"), e["kf"], v["cam_x"], v["cam_y"],
                                               v["bearing"], size=tuple(v["size"]))
        sightings.setdefault(e["kf"], []).append(s)
    by = {(e["kf"], e["i"]): e for e in doc["sightings"]}
    pairs = []
    for p in doc["pairs"]:
        sa, sb = tuple(p["show_a"]), tuple(p["show_b"])
        got = {}
        for side, s in (("a", sa), ("b", sb)):
            got["crop_" + side] = crops.read(f"{s[0]}-{s[1]}.jpg") if f"{s[0]}-{s[1]}.jpg" in crops.namelist() else b""
            got["keyframe_" + side] = kfz.read(f"{s[0]}.jpg") if f"{s[0]}.jpg" in kfz.namelist() else b""
            got["box_" + side] = tuple(by[s]["box"] or ())
        pairs.append(Pair(map=name, a=p["a"], b=p["b"], verdict=p["verdict"], label_a=p["label_a"], label_b=p["label_b"],
                          refs_a=[tuple(x) for x in p["refs_a"]], refs_b=[tuple(x) for x in p["refs_b"]],
                          show_a=sa, show_b=sb, **got))
    return FixtureMap(name=name, held_out=doc["held_out"], camera=cam, kfs=doc["kfs"], sightings=sightings,
                      pairs=pairs, _occ=occs)


def maps(directory: Path | None = None) -> list[FixtureMap]:
    return [load(n, directory) for n in names()]


def pairs(verdicts: str = "SDU") -> list[Pair]:
    return [p for fm in maps() for p in fm.pairs if p.verdict in verdicts]


class PairTable:
    """A pair score computed beforehand (an embedding's cosine, a matcher's answer) as a scorer for the replay, so a model
    can be judged by the objects it would make without being installed here. The file is an .npz with, for each group of
    crops (a map) `<g>`, `<g>/sha1` (n strings: the sha1 of the crops' JPEG bytes) and `<g>/score` (n by n, higher is the
    same thing, NaN where there is no answer). Two objects score as their best pair of views; None when no pair of
    their views is in the table, which `unknown` (views looked up in vain) counts."""

    def __init__(self, path: Path | str) -> None:
        self.unknown = 0
        self._row: dict[str, tuple[str, int]] = {}
        self._score: dict[str, np.ndarray] = {}
        self._of_view: dict[int, tuple[str, int] | None] = {}
        with np.load(path, allow_pickle=False) as z:
            for g in sorted(k[:-len("/sha1")] for k in z.files if k.endswith("/sha1")):
                sha, score = z[g + "/sha1"], z[g + "/score"]
                if score.shape != (len(sha), len(sha)):
                    raise ValueError(f"{path}: {g}: {len(sha)} crops, scores {score.shape}")
                self._score[g] = score
                self._row.update((str(h), (g, i)) for i, h in enumerate(sha))

    def _rows(self, views) -> dict[str, list[int]]:
        out: dict[str, list[int]] = {}
        for v in views:
            if v.uid not in self._of_view:
                self._of_view[v.uid] = self._row.get(hashlib.sha1(v.crop_jpeg).hexdigest())
                self.unknown += self._of_view[v.uid] is None
            at = self._of_view[v.uid]
            if at is not None:
                out.setdefault(at[0], []).append(at[1])
        return out

    def __call__(self, e) -> float | None:
        a, b = self._rows(e.a.views), self._rows(e.b.views)
        got = [self._score[g][np.ix_(a[g], b[g])].ravel() for g in a if g in b]
        vals = np.concatenate(got) if got else np.empty(0)
        vals = vals[np.isfinite(vals)]
        return float(vals.max()) if len(vals) else None


class ReplayStore(merge.Store):
    """A Store that remembers which sightings each object took (so a hand-checked pair, given as sighting refs, can be
    looked up in whatever objects a rule made of them)."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.took: dict[int, list] = {}

    def _new(self, s, words):
        t = super()._new(s, words)
        self.took[t.id] = [s]
        return t

    def _merge(self, t, s, words):
        super()._merge(t, s, words)
        self.took.setdefault(t.id, []).append(s)

    def _absorb(self, a, b):
        self.took.setdefault(a.id, []).extend(self.took.pop(b.id, []))
        super()._absorb(a, b)


def replay(fm: FixtureMap, rule: str = "legacy", consolidate: bool = True, store_cls=ReplayStore, **kw) -> ReplayStore:
    """The keyframes of the map in order through a Store of the given rule, consolidating every CONSOLIDATE_EVERY
    keyframes and at the end (as the service does)."""
    st = store_cls(fm.name, rule=rule, **kw)
    for n, kf in enumerate(fm.kfs, start=1):
        st.note_pose(kf["id"], kf["x"], kf["y"])
        ss = fm.sightings.get(kf["id"])
        if ss is not None:
            st.add_keyframe([_copy(s) for s in ss], kf["t_ns"], kf["id"], fm.visible(kf["id"]))
        if consolidate and n % CONSOLIDATE_EVERY == 0:
            st.consolidate()
    if consolidate:
        st.consolidate()
    return st


def _copy(s: merge.Sighting) -> merge.Sighting:
    import dataclasses
    return dataclasses.replace(s)


def _owner(fm: FixtureMap, st: ReplayStore) -> dict[tuple[int, int], int]:
    """ref -> the id of the object that holds the sighting now (an object a rule split holds only its own)."""
    return {r: t.id for t in st.tracks.values() for r in t.refs}


def side_track(owner: dict, refs) -> int | None:
    """The object most of a hand-checked side's sightings ended up in."""
    import collections
    c = collections.Counter(owner[r] for r in refs if r in owner)
    return c.most_common(1)[0][0] if c else None


def evaluate(fm: FixtureMap, st: ReplayStore) -> list[tuple[Pair, bool]]:
    """[(pair, merged)]: whether the rule put the two sides of each hand-checked pair into one object."""
    owner = _owner(fm, st)
    out = []
    for p in fm.pairs:
        ta, tb = side_track(owner, p.refs_a), side_track(owner, p.refs_b)
        out.append((p, ta is not None and ta == tb))
    return out


def summarise(fm: FixtureMap, st: ReplayStore, res: list[tuple[Pair, bool]] | None = None) -> dict:
    res = res if res is not None else evaluate(fm, st)
    same = [m for p, m in res if p.verdict == "S"]
    diff = [m for p, m in res if p.verdict == "D"]
    unsure = [m for p, m in res if p.verdict == "U"]
    ids = {o.id for o in st.snapshot()}
    return dict(map=fm.name, same=len(same), missed=sum(not m for m in same), different=len(diff),
                false_merges=sum(diff), unsure=len(unsure), unsure_merged=sum(unsure),
                objects=len(ids), tracks=len(st.tracks))


def legacy_evidence(fm: FixtureMap, st: ReplayStore) -> list[tuple[Pair, object | None]]:
    """For each pair, the PairEvidence between the objects its two sides ended up in (None when they are one object
    already or a side has no object): the input of the scorers."""
    owner = _owner(fm, st)
    out = []
    for p in fm.pairs:
        ta, tb = side_track(owner, p.refs_a), side_track(owner, p.refs_b)
        if ta is None or tb is None or ta == tb:
            out.append((p, None))
            continue
        a, b = sorted((st.tracks[ta], st.tracks[tb]), key=lambda t: t.id)
        out.append((p, st.evidence(a, b)))
    return out
