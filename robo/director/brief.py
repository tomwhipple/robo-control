"""What the model is told and what it may answer: the brief, the answer schema and the validation of a reply.

Pure functions of the offer (`pb.ExploreCandidates`), the rover's pose, the labelled objects and the run's history, so
the prompt can be read, tested and iterated on without a model or a bus (docs/director.md has the prompt as it is).

The lab's frame: a map begins at the rover's "home", facing SOUTH, so map +x is south and +y is east (north is -x,
west is -y). Everything the model reads, text and picture, is in compass terms; the ids are the only thing it hands back.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Iterable, Sequence

import robo_v1_pb2 as pb

REASON_MAX = 200                # ExploreChoice.reason, in characters (docs/interfaces.md section 11)
NEAR_OBJECT_M = 1.0             # an object this near a candidate's middle is listed with it
MAX_OBJECTS_PER_CANDIDATE = 3
MAX_CANDIDATES = 24             # the brief lists at most this many (the nearest by way, then by distance)
HISTORY_LINES = 5
POINTS = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")


def compass_deg(dx: float, dy: float) -> float:
    """Degrees clockwise from north of a displacement (dx, dy) in the map frame: +x is south, +y is east."""
    return math.degrees(math.atan2(dy, -dx)) % 360.0


def compass(dx: float, dy: float) -> str:
    return POINTS[int(((compass_deg(dx, dy) + 22.5) % 360.0) // 45.0)]


def heading_compass(yaw_rad: float) -> str:
    """The compass point a rover with this yaw faces (yaw 0 faces +x, south; counter-clockwise is toward +y, east)."""
    return compass(math.cos(yaw_rad), math.sin(yaw_rad))


@dataclass
class Obj:
    """A labelled object as the brief needs it."""
    label: str
    x_m: float
    y_m: float
    confidence: float = 1.0


@dataclass
class Past:
    """One earlier decision of the run, as the history keeps it (history.py)."""
    decision_id: int
    ago_s: float
    chosen: int                  # candidate id, 0 = none / ended
    by: str                      # "director", or the words for who the robot says chose: "on-board because late"
    reason: str
    outcome: str                 # what became of the leg, in words ("" while it is not known yet)


@dataclass
class Settings:
    """What the brief says and how (the service's settings with the same names)."""
    allow_end: bool = False      # offer the model "end": a run may then be ended by its answer
    show_own: bool = False       # tell the model which candidate the robot's own rule would take
    picture: bool = True         # the brief says a picture is attached (the service sets it by whether it sent one)
    history_lines: int = HISTORY_LINES
    goal: str = ""               # the operator's goal (goal.py, already cleaned); "" leaves the brief as it was
    hints: Sequence[str] = ()    # the operator's hints (instructions.py, already cleaned), oldest first
    extras: list[str] = field(default_factory=list)


def offered(msg: pb.ExploreCandidates) -> list[pb.ExploreCandidate]:
    """The candidates the model sees and may choose: the reachable ones in id order (the order the robot found them, not
    by distance, so the order does not hint at the nearest rule); beyond MAX_CANDIDATES the ones with the shortest way."""
    ok = [c for c in msg.candidates if c.reachable]
    if len(ok) > MAX_CANDIDATES:
        ok = sorted(ok, key=lambda c: (c.path_m or math.inf, c.id))[:MAX_CANDIDATES]
    return sorted(ok, key=lambda c: c.id)


def answer_schema(ids: Iterable[int], allow_end: bool) -> dict:
    """The JSON schema given to Ollama's structured output: the candidate is one of the offered ids."""
    ids = sorted(ids)
    props: dict = {"candidate": {"type": "integer", "enum": ids}}
    if allow_end:
        props["end"] = {"type": "boolean"}
    props["reason"] = {"type": "string", "maxLength": REASON_MAX}
    return {"type": "object", "properties": props, "required": list(props), "additionalProperties": False}


def system_text() -> str:
    return ("You direct a small rover that maps a room by driving to the edges of what it knows. The rover plans every "
            "leg and keeps itself safe: it will not drive anywhere unsafe whatever you say. You only choose which of the "
            "offered frontiers it drives to next.")


def brief_text(msg: pb.ExploreCandidates, objects: Sequence[Obj], past: Sequence[Past], s: Settings | None = None) -> str:
    """The text of the brief for one decision. An offer without a `pose` says that the rover's place is not known, and gives
    each frontier's place on the map instead of its direction and distance from the rover."""
    s = s or Settings()
    placed = msg.HasField("pose")
    px, py, yaw = msg.pose.x_m, msg.pose.y_m, msg.pose.yaw_rad
    rover = (f"Rover: x {px:.2f}, y {py:.2f}, facing {heading_compass(yaw)}; {math.hypot(px, py):.1f} m from home. " if placed
             else "Rover: where it is on the map is not known. ")
    cands = offered(msg)
    lim = msg.limits
    left = max(0.0, lim.time_limit_s - msg.explore_time_s) if lim.time_limit_s else None
    lines = [
        "Frame: the map began at the rover's home, (x 0, y 0), where the rover faced SOUTH. Map +x is SOUTH, +y is EAST "
        "(north is -x, west is -y). All compass points below follow that frame."
        + (" The picture is north-up: up is north, right is east, 1 grid line = 1 m." if s.picture else ""),
        "",
        rover +
        f"Run so far: {msg.explore_time_s:.0f} s" + (f" of {lim.time_limit_s:.0f} s ({left:.0f} s left)" if left is not None else "")
        + f", {msg.path_m:.1f} m driven.",
        *([f"The run has a box, x {lim.box_min_x_m:g}..{lim.box_max_x_m:g}, y {lim.box_min_y_m:g}..{lim.box_max_y_m:g} m: "
           "candidates outside that box were left out by the robot."] if lim.has_box else []),
        "",
        "Frontiers you may choose (an edge between floor the rover has seen and floor it has not). "
        + ("Direction and distance are straight-line from the rover; " if placed else "x and y are its place on the map; ") +
        "way = the length of the path the planner found; tried = legs already driven at it; "
        "stopped = how many of those ended on a stop short of it"
        + ("; would show = the unseen floor a look from there would uncover:" if any(c.unknown_m2 > 0 for c in cands) else ":"),
    ]
    for c in cands:
        dx, dy = c.x_m - px, c.y_m - py
        near = sorted(((math.hypot(o.x_m - c.x_m, o.y_m - c.y_m), o) for o in objects), key=lambda t: t[0])
        near = [f"{o.label} {d:.1f} m" for d, o in near if d <= NEAR_OBJECT_M][:MAX_OBJECTS_PER_CANDIDATE]
        where = f"{compass(dx, dy)} {math.hypot(dx, dy):.1f} m" if placed else f"x {c.x_m:.1f}, y {c.y_m:.1f}"
        lines.append(f"#{c.id}: {where}, edge {c.size_m:.1f} m long, way {c.path_m:.1f} m, "
                     f"tried {c.tries}, stopped {c.stops}"
                     + (f", would show about {c.unknown_m2:.1f} m2 of unseen floor" if c.unknown_m2 > 0 else "")
                     + (f", near: {', '.join(near)}" if near else "")
                     + (" (the rover's own rule would take this one)" if s.show_own and c.own_choice else ""))
    hidden = [c.id for c in msg.candidates if not c.reachable]
    if hidden:
        lines.append(f"Cannot be chosen, no way was found to: {', '.join(f'#{i}' for i in hidden)}.")
    if objects:
        lines.append(f"Labelled objects on the map so far: {len(objects)} ({', '.join(sorted({o.label for o in objects})[:10])}).")
    recent = list(past)[-s.history_lines:] if s.history_lines else []
    if recent:
        lines += ["", "What you and the rover did in the last decisions (oldest first):"]
        for p in recent:
            what = f"chose #{p.chosen}" if p.chosen else "ended or no choice"
            lines.append(f"- {p.ago_s:.0f} s ago {what} ({p.by})" + (f": {p.outcome}" if p.outcome else ""))
    if s.goal or s.hints:
        lines.append("")
        if s.goal:
            lines.append(f"The operator's goal for this run: {s.goal}")
        if s.hints:
            lines.append("Operator hints, newest last: " + "; ".join(f"({i}) {h}" for i, h in enumerate(s.hints, 1)))
        what, use = (("goal is a preference", "it") if not s.hints else
                     ("goal and hints are preferences", "them") if s.goal else ("hints are preferences", "them"))
        lines.append(f"The {what} among the frontiers listed above: use {use} to weigh the frontiers, but answer only with an id "
                     "from that list. Never invent a frontier; the rover still plans every leg and refuses anything unsafe.")
    lines += [
        "",
        "Choose the frontier that adds the most new floor to the map soonest. Prefer nearby ones that open onto unknown "
        "space, avoid zig-zagging across the room, and avoid a frontier that has already stopped the rover short of it "
        "(it will probably stop it again). A frontier right beside a labelled object (a chair, a box) is often only that "
        "object's side, not open floor; a doorway or opening is promising."
        + (" If what is left is not worth the time, set end to true." if s.allow_end else ""),
        'Answer with JSON only: {"candidate": <id from the list>, ' + ('"end": false, ' if s.allow_end else "")
        + '"reason": "<one short sentence>"}.',
    ]
    return "\n".join(lines)


@dataclass
class Verdict:
    ok: bool
    candidate: int = 0
    end: bool = False
    reason: str = ""
    why: str = ""                # when not ok: what was wrong


def parse_answer(content: str, ids: Iterable[int], allow_end: bool = False) -> Verdict:
    """Validate the model's reply against the offered ids. Never repairs: a reply that is not what was asked is `ok=False`."""
    ids = set(ids)
    try:
        data = json.loads(content)
    except (ValueError, TypeError):
        return Verdict(False, why="not JSON")
    if not isinstance(data, dict):
        return Verdict(False, why="not a JSON object")
    cand, end, reason = data.get("candidate"), data.get("end", False), data.get("reason", "")
    if not isinstance(end, bool):
        return Verdict(False, why="end is not a boolean")
    if not isinstance(reason, str):
        return Verdict(False, why="reason is not a string")
    reason = " ".join(reason.split())
    if len(reason) > REASON_MAX:
        reason = reason[:REASON_MAX - 1].rstrip() + "."
    if end and allow_end:
        return Verdict(True, 0, True, reason)
    if isinstance(cand, bool) or not isinstance(cand, int):
        return Verdict(False, why="candidate is not an integer")
    if cand not in ids:
        return Verdict(False, why=f"candidate {cand} was not offered")
    return Verdict(True, cand, False, reason)
