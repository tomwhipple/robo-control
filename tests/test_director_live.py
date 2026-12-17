"""OPT-IN live run of the explore director against a real Ollama model (robo-control#122). Skipped in the gate.

    ROBO_DIRECTOR_LIVE=1 python -m pytest -s tests/test_director_live.py      (not through the gate: it needs the network)

Asks the model about the staged decisions (robo/testing/director_stage.py: the rover's saved maps of 2026-12-09 and -10,
with frontiers found over their tiles) with and without the picture, through the director's own path (robo.director.ask,
and the service's decide() for one), and checks that every answer is valid JSON naming an offered candidate and that it
came within the time budget. Prints a table and writes the rows to $ROBO_DIRECTOR_LIVE_OUT (default: a file in the temp
directory). The host and model are ROBO_DIRECTOR_HOST (default the Mac's Ollama) and ROBO_DIRECTOR_MODEL (default qwen4).
One request at a time; the model is left loaded for its keep_alive (the Mac is shared; mira's GPU is not used between
21:45 and 07:00, which the test enforces for a local host). tools/director_stage_run.py makes the evidence of docs/director.md.
"""
import datetime
import json
import os
import statistics
import tempfile
import time
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo.director import ask, ollama
from robo.director.service import Director, Settings
from robo.testing import director_stage as stage

pytestmark = [pytest.mark.timeout(900),
              pytest.mark.skipif(os.environ.get("ROBO_DIRECTOR_LIVE") != "1",
                                 reason="opt-in: ROBO_DIRECTOR_LIVE=1 (needs a reachable Ollama: the Mac's by default)"),
              pytest.mark.skipif(not stage.available(), reason="the staged revisions are neither in the map archive nor "
                                                                "in pulled maps on this machine")]

ENV = ollama.env_settings()
WAIT_S = 8.0


def local_night(host: str) -> bool:
    now = datetime.datetime.now()
    return ("127.0.0.1" in host or "localhost" in host) and (now.hour * 60 + now.minute >= 21 * 60 + 45 or now.hour < 7)


def test_staged_decisions_against_the_real_model():
    if local_night(ENV["host"]):
        pytest.skip("21:45 to 07:00: mira's GPU is not used for model work then")
    model = ollama.Ollama(ENV["host"], ENV["model"], num_ctx=ENV["num_ctx"])
    scenarios = stage.all_scenarios()
    assert len(scenarios) >= 12
    rows = []
    for sc in scenarios:
        m = sc.saved
        for picture in (True, False):
            res = ask.ask(model, sc.msg, occupancy=(m.occ, m.x0, m.y0), cell_m=m.cell_m, objects=sc.objects, past=sc.past,
                          trail=sc.trail, timeout_s=WAIT_S, settings=ask.Settings(picture=picture))
            ok = bool(res.verdict and res.verdict.ok)
            rows.append({"scenario": sc.name, "picture": picture, "wall_s": round(res.wall_s, 2), "valid": ok,
                         "candidate": res.verdict.candidate if ok else None, "nearest": sc.nearest,
                         "reason": res.verdict.reason if ok else res.error or (res.verdict.why if res.verdict else "")})
            print(f"{sc.name:45s} picture={picture!s:5} {res.wall_s:5.2f}s valid={ok!s:5} -> #{rows[-1]['candidate']} "
                  f"(nearest #{sc.nearest}) {rows[-1]['reason']}", flush=True)
    out = Path(os.environ.get("ROBO_DIRECTOR_LIVE_OUT") or Path(tempfile.gettempdir()) / "director-live.json")
    out.write_text(json.dumps({"model": ENV["model"], "host": ENV["host"], "date": datetime.datetime.now().isoformat(timespec="seconds"),
                               "rows": rows}, indent=1))
    print(f"\nreport: {out}")
    for picture in (True, False):
        secs = sorted(r["wall_s"] for r in rows if r["picture"] is picture)
        print(f"picture={picture}: median {statistics.median(secs):.2f} s, worst {secs[-1]:.2f} s over {len(secs)}")
    assert all(r["valid"] for r in rows), [r for r in rows if not r["valid"]]
    # the first request of a run may include loading the model; after it, an answer comes well within the wait
    assert max(r["wall_s"] for r in rows[2:]) < WAIT_S - 0.6


def test_the_service_path_publishes_a_valid_choice_in_time():
    if local_night(ENV["host"]):
        pytest.skip("21:45 to 07:00: mira's GPU is not used for model work then")

    class Bus:
        def __init__(self):
            self.published = []

        def publish(self, key, msg):
            self.published.append((key, msg))

        def subscribe(self, *a, **k):
            pass
    bus = Bus()
    d = Director(bus, Settings(host=ENV["host"], model=ENV["model"], num_ctx=ENV["num_ctx"], picture=False, unload_on_stop=False))
    sc = next(s for s in stage.all_scenarios() if s.name.endswith("rev28") and "233059" in s.name)
    sc.msg.wait_s = WAIT_S
    d._on_candidates("robo/robot/rover/map/candidates", sc.msg)
    d._robots["rover"].pending = None
    t0 = time.monotonic()
    d.decide("rover", sc.msg, t0)
    sent = [m for k, m in bus.published if isinstance(m, pb.ExploreChoice)]
    assert len(sent) == 1, d.status()
    c = sent[0]
    assert c.candidate_id in {x.id for x in sc.msg.candidates if x.reachable} and c.took_s < WAIT_S and 0 < len(c.reason) <= 200
    assert c.director.startswith(ENV["model"] + "@")
