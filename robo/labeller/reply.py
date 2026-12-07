"""What the model said, made safe to use: the prompt, the reply schema and the reply handling (docs/labeller.md).

The prompt and the schema are those of the benchmark of 2026-12-06 (`TASK` and `SCHEMA` of its harness.py), which
measured the model with exactly this text: change them only with a new measurement. Boxes come back as
`[x1, y1, x2, y2]` in 0..1000 of the image's width and height.

`parse_reply` keeps what a reply can honestly give: the complete objects of a truncated or looping reply are
used (the benchmark's replies of other models hit the token cap repeating one box dozens of times), an exact
duplicate box is dropped, a box that covers most of the frame or is labelled as the floor, the wall or the like
is refused, and a frame yields at most `MAX_OBJECTS`. Every refusal is counted by reason.
"""
from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field

MAX_OBJECTS = 24              # "a couple of dozen" a frame
MAX_FRAME_FRACTION = 0.70     # a box covering more of the frame than this is the scene, not an object
MIN_BOX = 5.0                 # an edge shorter than this (of 1000) is a speck
SLACK = 20.0                  # boxes may overshoot 0..1000 by this much (clamped); more is a wrong convention
NUM_PREDICT = 1500            # the reply's token cap
MAX_LABEL_CHARS = 48

# A label whose last word is one of these names the surroundings, not an object.
SURFACE_WORDS = frozenset({"floor", "floors", "flooring", "wall", "walls", "carpet", "carpeting", "ceiling",
                           "ground", "room", "scene", "background", "baseboard", "surface", "image", "photo"})

TASK = ("This is a camera frame from a small rover driving on a carpet in a room, camera about 16 cm above the floor. "
        "List every distinct object a robot should put on a map: furniture, boxes, bins, bags, appliances, cabinets, "
        "chairs, boards, tags, cables, and so on. Do not box the floor, the wall or the whole scene. Give each object "
        "a short, specific noun label (for example 'cardboard box', 'filing cabinet') and a tight bounding box. "
        "Name each object once only (never repeat a box) and give at most 25 objects.")
BOX_FORMAT = ("[x1, y1, x2, y2] as integers from 0 to 1000, relative to the image width and height "
              "(0,0 = top-left, 1000,1000 = bottom-right)")
SCHEMA = {
    "type": "object",
    "properties": {"objects": {"type": "array", "items": {"type": "object", "properties": {
        "label": {"type": "string"},
        "box": {"type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4}},
        "required": ["label", "box"]}}},
    "required": ["objects"],
}


def prompt_text(width: int, height: int) -> str:
    """The benchmark's `native` prompt for the n1000 box convention."""
    return (TASK + f" The image is {width} pixels wide and {height} pixels high. Box format: {BOX_FORMAT}. "
            'Reply with JSON {"objects": [{"label": ..., "box": [4 numbers]}]} and nothing else.')


@dataclass
class Detection:
    label: str
    box: tuple[float, float, float, float]


@dataclass
class Parsed:
    detections: list[Detection] = field(default_factory=list)
    well_formed: bool = True            # the reply was one complete JSON document
    refused: dict[str, int] = field(default_factory=dict)   # reason -> count

    def refuse(self, why: str) -> None:
        self.refused[why] = self.refused.get(why, 0) + 1


_SALVAGE = re.compile(r'\{\s*"(?:label|name)"\s*:\s*"((?:[^"\\]|\\.)*)"\s*,\s*"(?:box|bbox_2d|bbox)"\s*:\s*\[([^\]]*)\]\s*\}')


def _items(content: str) -> tuple[list, bool]:
    """(the reply's objects as the model wrote them, well formed). A reply that is not one JSON document gives the
    complete objects found in it, and well_formed False."""
    text = re.sub(r"^```(?:json)?|```$", "", content.strip(), flags=re.M).strip()
    try:
        doc = json.loads(text)
    except ValueError:
        out = []
        for m in _SALVAGE.finditer(content):
            try:
                box = [float(v) for v in m.group(2).split(",")]
                label = json.loads('"' + m.group(1) + '"')
            except ValueError:
                continue
            out.append({"label": label, "box": box})
        return out, False
    items = doc.get("objects", doc.get("detections", doc.get("items"))) if isinstance(doc, dict) else doc
    if not isinstance(items, list):
        return [], False
    return items, True


def is_surface(label: str) -> bool:
    words = re.findall(r"[a-z]+", label.lower())
    return bool(words) and words[-1] in SURFACE_WORDS


def parse_reply(content: str, max_objects: int = MAX_OBJECTS) -> Parsed:
    """The objects of a reply, filtered as the module docstring says."""
    items, ok = _items(content)
    out = Parsed(well_formed=ok)
    seen: set[tuple[float, ...]] = set()
    for it in items:
        if not isinstance(it, dict):
            out.refuse("not an object")
            continue
        label = it.get("label", it.get("name"))
        box = it.get("box", it.get("bbox_2d", it.get("bbox")))
        if not isinstance(label, str) or not label.strip():
            out.refuse("no label")
            continue
        label = " ".join(label.split())[:MAX_LABEL_CHARS]
        if (not isinstance(box, (list, tuple)) or len(box) != 4
                or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in box)):
            out.refuse("bad box")
            continue
        x1, y1, x2, y2 = (float(v) for v in box)
        if min(x1, y1, x2, y2) < -SLACK or max(x1, y1, x2, y2) > 1000 + SLACK:
            out.refuse("box outside the frame")
            continue
        x1, y1, x2, y2 = (min(max(v, 0.0), 1000.0) for v in (x1, y1, x2, y2))
        if x2 - x1 < MIN_BOX or y2 - y1 < MIN_BOX:
            out.refuse("box too small")
            continue
        key = (x1, y1, x2, y2)
        if key in seen:
            out.refuse("duplicate box")
            continue
        seen.add(key)
        if (x2 - x1) * (y2 - y1) / 1e6 > MAX_FRAME_FRACTION:
            out.refuse("covers the frame")
            continue
        if is_surface(label):
            out.refuse("floor or wall")
            continue
        if len(out.detections) >= max_objects:
            out.refuse("over the limit")
            continue
        out.detections.append(Detection(label, key))
    return out
