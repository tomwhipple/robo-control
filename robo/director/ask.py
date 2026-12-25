"""One decision's question to the model: brief, picture, request, validation. No bus, no clock beyond the request's own
timing, so the service, the staging runs and the live test all ask in exactly the same way."""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Sequence

import numpy as np

import robo_v1_pb2 as pb
from robo.director import brief, render
from robo.director.ollama import Answer, ModelError, Ollama


@dataclass
class Settings:
    picture: bool = True            # send the north-up picture of the map with the brief
    allow_end: bool = False         # the model may end the run (the answer's "end")
    show_own: bool = False          # tell the model which candidate the robot's own rule would take
    history_lines: int = brief.HISTORY_LINES
    margin_s: float = 0.6           # kept back from wait_s for the transport and the publish
    min_budget_s: float = 1.0       # with less than this left the model is not asked at all
    goal: str = ""                  # the operator's goal for the run (goal.py); "" = none
    hints: Sequence[str] = ()       # the operator's hints, oldest first (instructions.py)


@dataclass
class Result:
    verdict: brief.Verdict | None   # None: no usable reply (the model failed or timed out: see `error`)
    answer: Answer | None
    error: str
    prompt: str
    png: bytes | None
    wall_s: float                   # the whole ask: brief and picture built, request, reply read
    ids: list[int]


def ask(model: Ollama, msg: pb.ExploreCandidates, *, occupancy: tuple[np.ndarray, int, int] | None, cell_m: float,
        objects: Sequence[brief.Obj] = (), past: Sequence[brief.Past] = (), trail: Sequence[tuple[float, float]] = (),
        settings: Settings | None = None, timeout_s: float) -> Result:
    """Ask the model about `msg` and validate the answer against the offered ids. Never raises for a model failure."""
    s = settings or Settings()
    t0 = time.monotonic()
    cands = brief.offered(msg)
    ids = [c.id for c in cands]
    pose = msg.pose if msg.HasField("pose") else None        # absent: not known, and no rover is drawn
    png = render.render_png(occupancy, cell_m, pose, msg.candidates, trail, objects) if s.picture else None
    prompt = brief.brief_text(msg, objects, past, brief.Settings(allow_end=s.allow_end, show_own=s.show_own,
                                                                 picture=png is not None, history_lines=s.history_lines,
                                                                 goal=s.goal, hints=s.hints))
    schema = brief.answer_schema(ids, s.allow_end)
    try:
        left = max(0.05, timeout_s - (time.monotonic() - t0))
        ans = model.ask(brief.system_text(), prompt, schema, png, left)
    except ModelError as e:
        return Result(None, None, str(e), prompt, png, time.monotonic() - t0, ids)
    return Result(brief.parse_answer(ans.content, ids, s.allow_end), ans, "", prompt, png, time.monotonic() - t0, ids)
