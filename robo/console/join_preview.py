"""The Map tab's join preview (rover-bot#164): two saved maps' grids, B's moved into A's frame by the dry run's transform.

The mapper publishes only the map it is on, so the console asks for each saved map's grid by name (a query on map/tiles with
`MapRequest.saved_map`; the answer's MapTiles carry the name in `saved_map`). `SavedGrids` holds those answers, one MapMirror a name, apart
from the live map; `occupancy_rgba` colours one for drawing. No Qt here: the tab makes the pictures and the canvas draws them
(robo/console/tabs/map.py).
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

import robo_v1_pb2 as pb
from robo import slam
from robo.mapcontrol import b_to_a

ASK_AGAIN_S = 4.0           # a fetch of a saved map's grid that ended without it whole is tried again this long after ...
ASK_MAX = 4                 # ... this many fetches at most for one preview (a fetch counts once the bridge has started it)
A_RGB = (203, 213, 225)     # A's walls: the live map's light grey
B_RGB = (251, 146, 60)      # B's walls: orange, so where they fall on A's is plain to see
OCC_FULL = 3.0              # log-odds at which a cell is drawn as sure (the live map's rule, mapmodel.OCC_FULL)
OLD_MAPPER_TEXT = ("this mapper does not send a saved map's grid (an answer came without MapTiles.saved_map): the verdict is shown, "
                   "the picture is not; update roverslam (rover-bot#164)")


class SavedGrids:
    """The saved maps' grids asked for by name, each a MapMirror of the answer's parts. An answer without `saved_map` is a mapper from before
    saved maps were served: it answered with the map it is on, which is dropped (and `old_mapper` says so)."""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self.clock = clock
        self.mirrors: dict[str, slam.MapMirror] = {}
        self.asked: dict[str, tuple[float, int]] = {}      # name -> (when its last fetch started or ended, how many were started)
        self.requested: dict[str, float] = {}              # name -> when a fetch was last requested (started or not)
        self.fetching: set[str] = set()                    # names whose fetch is out now
        self.old_mapper = False

    def reset(self, *names: str) -> None:
        """Forget these names' grids and askings (a new preview asks again: the map may have been saved since). A fetch still out stays
        counted as out: its answer is taken when it comes."""
        for n in names:
            self.mirrors.pop(n, None)
            self.asked.pop(n, None)
            self.requested.pop(n, None)

    def grid(self, name: str) -> slam.MapMirror | None:
        m = self.mirrors.get(name)
        return m if m is not None and m.complete else None

    def to_ask(self, name: str) -> bool:
        """Whether a fetch of the grid of `name` should be requested now: not held whole, no fetch out, none requested, started or ended in
        the last ASK_AGAIN_S, fewer than ASK_MAX started. A request is not counted: `started` counts the fetch the bridge began."""
        if not name or self.grid(name) is not None or name in self.fetching:
            return False
        when, times = self.asked.get(name, (None, 0))
        now = self.clock()
        recent = [t for t in (when, self.requested.get(name)) if t is not None]
        if times >= ASK_MAX or (recent and now - max(recent) < ASK_AGAIN_S):
            return False
        self.requested[name] = now
        return True

    def started(self, name: str) -> None:
        """The bridge began a fetch of `name` (one counted asking)."""
        _, times = self.asked.get(name, (None, 0))
        self.asked[name] = (self.clock(), times + 1)
        self.fetching.add(name)

    def ended(self, name: str) -> None:
        """That fetch is over (its answers, if any, came before): the next may start ASK_AGAIN_S after."""
        self.fetching.discard(name)
        if name in self.asked:
            self.asked[name] = (self.clock(), self.asked[name][1])

    def given_up(self, name: str) -> bool:
        """Fetched as often as it will be, none out, and still not whole."""
        _, times = self.asked.get(name, (None, 0))
        return self.grid(name) is None and times >= ASK_MAX and name not in self.fetching

    def apply(self, msg: pb.MapTiles) -> str | None:
        """Takes one message of an answer; returns the saved map's name once its grid is whole (with this message), else None."""
        if not msg.saved_map:
            self.old_mapper = True
            return None
        m = self.mirrors.setdefault(msg.saved_map, slam.MapMirror())
        was = (m.map_id, m.revision) if m.complete else None
        if not m.apply(msg):
            self.mirrors[msg.saved_map] = m = slam.MapMirror()     # (a part of another answer between: start again from this one)
            m.apply(msg)
        if m.complete and (m.map_id, m.revision) != was:
            return msg.saved_map
        return None


def occupancy_rgba(mirror: slam.MapMirror, rgb: tuple[int, int, int]) -> tuple[np.ndarray, int, int] | None:
    """A saved map's occupancy as RGBA (row 0 at the top: the highest y), and the map cell (x, y) of its BOTTOM-left pixel; None with no tile.
    Occupied cells in `rgb`, as sure as their evidence; free floor a faint wash of it; unknown transparent."""
    got = mirror.array("occupancy")
    if got is None:
        return None
    raw, x0, y0 = got
    spec = mirror.specs["occupancy"]
    v = raw.astype(np.float32) * (spec.scale or 1.0) + spec.offset
    known = raw != spec.unknown_raw
    out = np.zeros(raw.shape + (4,), dtype=np.uint8)
    col = np.asarray(rgb, dtype=np.uint8)
    occ = known & (v > 0)
    free = known & (v <= 0)
    out[free, :3] = col
    out[free, 3] = 38
    out[occ, :3] = col
    out[occ, 3] = (110 + 145 * np.clip(v[occ] / OCC_FULL, 0, 1)).astype(np.uint8)
    return np.ascontiguousarray(out[::-1]), x0, y0


@dataclass
class JoinPreview:
    """What the canvas draws while a preview is open: the two names, the dry run's request and its report once there is one, the pictures of
    A and B as they arrive (RGBA, the bottom-left cell, the cell size), and words for what is missing."""
    a: str
    b: str
    request_id: int = 0
    report: pb.MapJoinReport | None = None
    refusal: str = ""                     # the robot's words when it refused (the reply_text), "" otherwise
    pictures: dict[str, tuple[np.ndarray, int, int, float]] = field(default_factory=dict)   # "a"/"b" -> (rgba, cell x0, cell y0, cell_m)
    note: str = ""                        # why a picture is missing, in words

    def transform(self) -> tuple[float, float, float] | None:
        r = self.report
        return (r.t_x_m, r.t_y_m, r.t_heading_rad) if r is not None and not r.running and r.has_transform else None

    def solved(self) -> tuple[float, float, float] | None:
        r = self.report
        return ((r.b_origin_x_m, r.b_origin_y_m, r.b_origin_heading_rad)
                if r is not None and not r.running and r.has_solved_origin else None)

    def computing(self) -> bool:
        """No verdict yet: not refused outright, and no report or a running one."""
        if self.refused():
            return False
        return self.report is None or self.report.running

    def refused(self) -> bool:
        """The robot refused: at once (its answer's words, no report) or after computing (a done report, not joined)."""
        r = self.report
        if r is not None:
            return not r.running and not r.joined
        return bool(self.refusal)

    def headline(self) -> str:
        """One line for the top of the picture."""
        what = f"JOIN PREVIEW  A {self.a!r} + B {self.b!r}"
        r = self.report
        if self.refused():
            return what + ": REFUSED" + (f": {self.refusal}" if self.refusal else "")
        if r is None or r.running:
            return what + ": computing (a dry run: nothing is saved)"
        if r.joined:
            return what + f": would join, {r.matches_used} matches used, {r.matches_left_out} left out, home " \
                          f"{'used' if r.home_used else 'not used'}"
        return what + ": REFUSED" + (f": {self.refusal}" if self.refusal else "")

    def bounds_m(self) -> tuple[float, float, float, float] | None:
        """(x0, y0, x1, y1) in A's frame around A and B as drawn (B through the transform; B is not drawn while there is none)."""
        xs: list[float] = []
        ys: list[float] = []
        t = self.transform()
        for key in ("a", "b"):
            pic = self.pictures.get(key)
            if pic is None or (key == "b" and t is None):
                continue
            img, cx, cy, c = pic
            h, w = img.shape[:2]
            corners = [(cx * c, cy * c), ((cx + w) * c, cy * c), (cx * c, (cy + h) * c), ((cx + w) * c, (cy + h) * c)]
            if key == "b":
                corners = [b_to_a(t, x, y) for x, y in corners]
            xs += [p[0] for p in corners]
            ys += [p[1] for p in corners]
        if not xs:
            return None
        return min(xs), min(ys), max(xs), max(ys)
