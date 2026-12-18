"""A robot's own map on the bus: building, splitting and re-assembling the messages of docs/interfaces.md §9.

Publishers (the fake one in robo/testing/slam_fake.py, the rover's roverd in C++ with the same rules) and
consumers (History, the console's Map tab) share these rules; the schema is `MapTiles`, `MapStations`, `MapObjects`.
Only numpy and the standard library.
"""
from __future__ import annotations

import zlib
from typing import Any, Iterable

import numpy as np

import robo_v1_pb2 as pb

CELL_M = 0.05                 # a cell's edge on the rover
TILE_CELLS = 64               # a tile's edge in cells
MAX_MESSAGE_BYTES = 32 * 1024  # a map message's serialised size stays under this (docs/interfaces.md §9)
TILES_PERIOD_S = 1.0          # at most one MapTiles revision per this
FULL_PERIOD_S = 60.0          # the whole map again, so a late recording or subscriber settles without asking
SNAPSHOT_PERIOD_S = 30.0      # MapStations and MapObjects again
POSE_HZ = 15.0
ESTABLISHED_MIN_CONF = 0.5    # MapObject.confidence from here up: the labeller calls the object established (below)

_DTYPES = {pb.CELL_INT8: np.dtype("i1"), pb.CELL_UINT8: np.dtype("u1"), pb.CELL_INT16: np.dtype("<i2"),
           pb.CELL_UINT16: np.dtype("<u2"), pb.CELL_FLOAT32: np.dtype("<f4")}


def layer_spec(name: str) -> pb.LayerSpec:
    """The LayerSpec of a layer the rover publishes. A robot's own layer is any LayerSpec it builds."""
    specs = {
        "occupancy": dict(type=pb.CELL_INT8, scale=0.1, unit="log-odds"),
        "surface_gain": dict(type=pb.CELL_UINT8, scale=0.01, unit="m/s/V"),
        "stuck": dict(type=pb.CELL_UINT8, scale=1.0, unit=""),
        "seen": dict(type=pb.CELL_UINT8, scale=1.0, unit="count"),
        "off_limits": dict(type=pb.CELL_UINT8, scale=1.0, unit=""),
    }
    return pb.LayerSpec(name=name, **specs[name])


def encode_cells(cells: np.ndarray, spec: pb.LayerSpec, compression: int = pb.TILE_ZLIB) -> bytes:
    """A tile's cells (n x n, row 0 = the lowest y) as MapTile.cells."""
    raw = np.ascontiguousarray(cells, dtype=_DTYPES[spec.type]).tobytes()
    return zlib.compress(raw, 6) if compression == pb.TILE_ZLIB else raw


def decode_cells(data: bytes, spec: pb.LayerSpec, compression: int, tile_cells: int) -> np.ndarray:
    """MapTile.cells back to an n x n array of raw values; ValueError when the size is wrong."""
    raw = zlib.decompress(data) if compression == pb.TILE_ZLIB else data
    dt = _DTYPES[spec.type]
    if len(raw) != tile_cells * tile_cells * dt.itemsize:
        raise ValueError(f"tile of layer {spec.name!r}: {len(raw)} bytes, expected {tile_cells ** 2 * dt.itemsize}")
    return np.frombuffer(raw, dtype=dt).reshape(tile_cells, tile_cells)


def _split(parts_of: list[Any], fits: Any) -> list[list[Any]]:
    """Consecutive runs of items, each run as long as `fits(run)` allows (at least one item per run)."""
    runs: list[list[Any]] = []
    run: list[Any] = []
    for item in parts_of:
        if run and not fits(run + [item]):
            runs.append(run)
            run = []
        run.append(item)
    if run or not runs:
        runs.append(run)
    return runs


def _finish(msgs: list[Any]) -> list[Any]:
    for i, m in enumerate(msgs, 1):
        m.part, m.parts = i, len(msgs)
    return msgs


def tile_messages(map_id: str, revision: int, base_revision: int, tiles: Iterable[tuple[int, int, str, np.ndarray]],
                  layers: Iterable[pb.LayerSpec], *, full: bool = False, stamp_ns: int = 0,
                  cell_m: float = CELL_M, tile_cells: int = TILE_CELLS, max_bytes: int = MAX_MESSAGE_BYTES,
                  stamp_clock: int = pb.TIME_BASE_UTC) -> list[pb.MapTiles]:
    """MapTiles taking the map from base_revision to revision: one message, or several parts each under max_bytes.
    `tiles`: (tx, ty, layer name, n x n cells). A full message has base_revision 0 and every layer's spec."""
    specs = {s.name: s for s in layers}
    enc = [pb.MapTile(tx=tx, ty=ty, layer=name, cells=encode_cells(cells, specs[name]))
           for tx, ty, name, cells in tiles]

    def make(run: list[pb.MapTile]) -> pb.MapTiles:
        used = {t.layer for t in run}
        return pb.MapTiles(map_id=map_id, revision=revision, base_revision=0 if full else base_revision, full=full,
                           cell_m=cell_m, tile_cells=tile_cells, compression=pb.TILE_ZLIB, tiles=run,
                           layers=[s for n, s in specs.items() if full or n in used], stamp_ns=stamp_ns,
                           stamp_clock=stamp_clock)

    # A message's size is that of its header (about 100 bytes with a few layer specs) plus its tiles.
    overhead = make([]).ByteSize() + 64
    runs = _split(enc, lambda run: overhead + sum(t.ByteSize() + 4 for t in run) <= max_bytes)
    return _finish([make(r) for r in runs])


def snapshot_messages(template: Any, field: str, items: list[Any], max_bytes: int = MAX_MESSAGE_BYTES) -> list[Any]:
    """`template` (a MapStations or MapObjects without its list) with `items` in `field`, split into parts that
    each stay under max_bytes."""
    overhead = template.ByteSize() + 64
    runs = _split(items, lambda run: overhead + sum(i.ByteSize() + 3 for i in run) <= max_bytes)
    out = []
    for run in runs:
        m = type(template)()
        m.CopyFrom(template)
        getattr(m, field).extend(run)
        out.append(m)
    return _finish(out)


def station_messages(map_id: str, revision: int, stations: list[pb.Station], edges: list[pb.StationEdge],
                     stamp_clock: int = pb.TIME_BASE_UTC, max_bytes: int = MAX_MESSAGE_BYTES) -> list[pb.MapStations]:
    """The station graph as MapStations: one message when it fits, else the stations in as many parts as the size
    needs, then the edges in parts of their own (a part carries one list or the other)."""
    base = pb.MapStations(map_id=map_id, revision=revision, stamp_clock=stamp_clock)
    whole = pb.MapStations()
    whole.CopyFrom(base)
    whole.stations.extend(stations)
    whole.edges.extend(edges)
    if whole.ByteSize() <= max_bytes:
        return _finish([whole])
    msgs = snapshot_messages(base, "stations", stations, max_bytes)
    msgs += snapshot_messages(base, "edges", edges, max_bytes) if edges else []
    return _finish(msgs)


def object_messages(map_id: str, revision: int, objects: list[pb.MapObject], labeller: str = "",
                    stamp_clock: int = pb.TIME_BASE_UTC, max_bytes: int = MAX_MESSAGE_BYTES) -> list[pb.MapObjects]:
    base = pb.MapObjects(map_id=map_id, revision=revision, labeller=labeller, stamp_clock=stamp_clock)
    return snapshot_messages(base, "objects", objects, max_bytes)


def established(o: pb.MapObject) -> bool:
    """Whether the labeller has seen this object enough to stand by it. The labeller decides (`merge.Track.established`) and
    says it in the confidence it publishes: 0.5 and over when it has, at most 0.4 when not (docs/labeller.md)."""
    return o.confidence >= ESTABLISHED_MIN_CONF


class SnapshotAssembler:
    """Collects the parts of a MapStations or MapObjects snapshot (the same map_id and revision, parts 1..n,
    from `lists`' field names) and returns the whole once the last part is in; a part of a newer revision
    drops the older, unfinished one. `add` returns the combined message, or None while parts are missing."""

    def __init__(self, *lists: str) -> None:
        self.lists = lists
        self._key: tuple[str, int] | None = None
        self._parts: dict[int, Any] = {}

    def add(self, msg: Any) -> Any | None:
        key = (msg.map_id, msg.revision)
        n = msg.parts or 1
        if key != self._key:
            self._key, self._parts = key, {}
        self._parts[msg.part or 1] = msg
        if len(self._parts) < n or any(i not in self._parts for i in range(1, n + 1)):
            return None
        out = type(msg)()
        out.CopyFrom(self._parts[1])
        for f in self.lists:
            del getattr(out, f)[:]
            for i in range(1, n + 1):
                getattr(out, f).extend(getattr(self._parts[i], f))
        out.part = out.parts = 1
        self._key, self._parts = None, {}
        return out


class MapMirror:
    """A consumer's copy of the robot's grid, kept from MapTiles messages (docs/interfaces.md §9).

    `apply(msg)` returns True when the mirror is up to date (or the message was part of a revision still arriving),
    False when it has missed something: it then holds what it had and wants a full map (a query on the tiles key, or
    the next full message). Raw values are kept; `array(layer)` and `physical(layer)` give a layer as one array."""

    def __init__(self) -> None:
        self.map_id = ""
        self.revision = 0
        self.cell_m = CELL_M
        self.tile_cells = TILE_CELLS
        self.specs: dict[str, pb.LayerSpec] = {}
        self.tiles: dict[tuple[str, int, int], np.ndarray] = {}   # (layer, tx, ty) -> n x n raw cells
        self._pending: dict[int, pb.MapTiles] = {}
        self.complete = False     # a whole revision (every part) has been taken in, and no later one is half in

    def apply(self, msg: pb.MapTiles) -> bool:
        ok = self._apply(msg)
        self.complete = ok and not self._pending and bool(self.map_id or self.revision or self.specs)
        return ok

    def _apply(self, msg: pb.MapTiles) -> bool:
        n = msg.parts or 1
        if msg.full:
            ok = True
        else:
            ok = msg.map_id == self.map_id and msg.base_revision == self.revision
        if not ok:
            self._pending.clear()
            return False
        if self._pending and (next(iter(self._pending.values())).revision != msg.revision
                              or next(iter(self._pending.values())).map_id != msg.map_id):
            self._pending.clear()
        self._pending[msg.part or 1] = msg
        if len(self._pending) < n:
            return True
        parts = [self._pending[i] for i in range(1, n + 1) if i in self._pending]
        self._pending.clear()
        if len(parts) < n:
            return False
        if msg.full:
            # A full map replaces the layers it names: all of them, or only some when the query asked for some
            # (MapRequest.layers). The other layers' tiles stay, unless the map itself is another one.
            named = {s.name for p in parts for s in p.layers}
            if msg.map_id != self.map_id:
                self.tiles.clear()
                self.specs.clear()
            else:
                self.tiles = {k: v for k, v in self.tiles.items() if k[0] not in named}
                self.specs = {n: s for n, s in self.specs.items() if n not in named}
        self.map_id, self.revision = msg.map_id, msg.revision
        self.cell_m, self.tile_cells = msg.cell_m or CELL_M, msg.tile_cells or TILE_CELLS
        for p in parts:
            for s in p.layers:
                self.specs[s.name] = s
            for t in p.tiles:
                spec = self.specs.get(t.layer)
                if spec is None:
                    return False
                self.tiles[(t.layer, t.tx, t.ty)] = decode_cells(t.cells, spec, p.compression, self.tile_cells)
        return True

    def layers(self) -> list[str]:
        return sorted(self.specs)

    def array(self, layer: str) -> tuple[np.ndarray, int, int] | None:
        """(raw cells of the layer's bounding box, the cell x and y of its [0, 0]) or None when it has no tile.
        Cells of a missing tile hold the layer's unknown_raw."""
        spec = self.specs.get(layer)
        keys = [(tx, ty) for (name, tx, ty) in self.tiles if name == layer]
        if spec is None or not keys:
            return None
        n = self.tile_cells
        x0, x1 = min(k[0] for k in keys), max(k[0] for k in keys)
        y0, y1 = min(k[1] for k in keys), max(k[1] for k in keys)
        out = np.full(((y1 - y0 + 1) * n, (x1 - x0 + 1) * n), spec.unknown_raw, dtype=_DTYPES[spec.type])
        for tx, ty in keys:
            out[(ty - y0) * n:(ty - y0 + 1) * n, (tx - x0) * n:(tx - x0 + 1) * n] = self.tiles[(layer, tx, ty)]
        return out, x0 * n, y0 * n

    def physical(self, layer: str) -> tuple[np.ndarray, int, int] | None:
        """`array` with each value as raw * scale + offset (float32)."""
        got = self.array(layer)
        if got is None:
            return None
        spec = self.specs[layer]
        return got[0].astype(np.float32) * (spec.scale or 1.0) + spec.offset, got[1], got[2]
