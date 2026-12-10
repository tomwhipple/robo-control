"""A map's cells as the archive keeps them: layers cropped to what is known, and the numbers taken from them.

Numpy and the standard library only. A layer is `Layer(arr, x0, y0, spec)`: `arr[j, i]` is the raw value of cell
(x0 + i, y0 + j), `spec` the LayerSpec as a dict (scale, offset, unit, unknown_raw, type). Cell (cx, cy) covers
x in [cx, cx+1) * cell_m, y likewise, in the map frame (docs/interfaces.md section 9). The occupancy layer is int8
log-odds with scale 0.1: negative is free, positive occupied, 0 unknown.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

import robo_v1_pb2 as pb
from robo.slam import MapMirror

WALL_RAW = 10          # occupancy raw value (log-odds 1.0) from which a cell counts as a wall in comparisons
KEEP_LAYERS = ("occupancy", "surface_gain", "stuck", "seen", "off_limits")
_TYPE_NAMES = {pb.CELL_INT8: "int8", pb.CELL_UINT8: "uint8", pb.CELL_INT16: "int16", pb.CELL_UINT16: "uint16",
               pb.CELL_FLOAT32: "float32"}


@dataclass
class Layer:
    arr: np.ndarray
    x0: int
    y0: int
    spec: dict

    @property
    def unknown(self) -> int:
        return int(self.spec.get("unknown_raw", 0))


def spec_dict(s: pb.LayerSpec) -> dict:
    return {"type": _TYPE_NAMES.get(s.type, "int8"), "scale": s.scale or 1.0, "offset": s.offset, "unit": s.unit,
            "unknown_raw": s.unknown_raw}


def crop(arr: np.ndarray, x0: int, y0: int, unknown: int) -> tuple[np.ndarray, int, int]:
    """`arr` cut to the box of the cells that are not `unknown` (a 1-cell margin is not added; nothing known: kept)."""
    known = arr != unknown
    if not known.any():
        return arr, x0, y0
    rows, cols = np.where(known.any(axis=1))[0], np.where(known.any(axis=0))[0]
    j0, j1, i0, i1 = rows[0], rows[-1] + 1, cols[0], cols[-1] + 1
    return arr[j0:j1, i0:i1].copy(), x0 + int(i0), y0 + int(j0)


def layers_from_mirror(mirror: MapMirror) -> dict[str, Layer]:
    out: dict[str, Layer] = {}
    for name in mirror.layers():
        if name not in KEEP_LAYERS:
            continue
        got = mirror.array(name)
        if got is None:
            continue
        arr, x0, y0 = got
        spec = spec_dict(mirror.specs[name])
        arr, x0, y0 = crop(arr, x0, y0, spec["unknown_raw"])
        out[name] = Layer(np.ascontiguousarray(arr), int(x0), int(y0), spec)
    return out


def occupancy(layers: dict[str, Layer]) -> Layer | None:
    return layers.get("occupancy")


def stats(layers: dict[str, Layer], cell_m: float) -> dict:
    """Areas and extent of the occupancy layer: free, occupied, known (m2), the free area that touches unknown (the
    frontier band: a free cell with an unknown 4-neighbour), the frontier cell count, and the box in metres."""
    occ = occupancy(layers)
    zero = {"free_m2": 0.0, "occupied_m2": 0.0, "known_m2": 0.0, "unknown_border_m2": 0.0, "frontier_cells": 0,
            "bbox_m": None}
    if occ is None or occ.arr.size == 0:
        return zero
    a, unk = occ.arr, occ.unknown
    free, occd, known = a < unk, a > unk, a != unk
    if not known.any():
        return zero
    p = np.pad(known, 1, constant_values=False)
    touches = ~(p[:-2, 1:-1] & p[2:, 1:-1] & p[1:-1, :-2] & p[1:-1, 2:])
    border = free & touches
    cell2 = cell_m * cell_m
    j, i = np.where(known)
    return {"free_m2": round(float(free.sum()) * cell2, 3), "occupied_m2": round(float(occd.sum()) * cell2, 3),
            "known_m2": round(float(known.sum()) * cell2, 3),
            "unknown_border_m2": round(float(border.sum()) * cell2, 3), "frontier_cells": int(border.sum()),
            "bbox_m": [round((occ.x0 + int(i.min())) * cell_m, 3), round((occ.y0 + int(j.min())) * cell_m, 3),
                       round((occ.x0 + int(i.max()) + 1) * cell_m, 3), round((occ.y0 + int(j.max()) + 1) * cell_m, 3)]}


def wall_cells(layers: dict[str, Layer], min_raw: int = WALL_RAW) -> np.ndarray:
    """(n, 2) integer array of the cells (cx, cy) of occupied cells at or above `min_raw` log-odds tenths."""
    occ = occupancy(layers)
    if occ is None:
        return np.zeros((0, 2), dtype=np.int64)
    j, i = np.where(occ.arr >= min_raw)
    return np.stack([i + occ.x0, j + occ.y0], axis=1).astype(np.int64)


def known_cells(layers: dict[str, Layer]) -> np.ndarray:
    occ = occupancy(layers)
    if occ is None:
        return np.zeros((0, 2), dtype=np.int64)
    j, i = np.where(occ.arr != occ.unknown)
    return np.stack([i + occ.x0, j + occ.y0], axis=1).astype(np.int64)
