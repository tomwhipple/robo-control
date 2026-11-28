"""Evidence that the wander works: the real simulated stack (the MuJoCo twin with the firmware core, and
roverd), the wander process attaching through the simulator registry as `make wander` does, judged from
the twin's pose file and the bus. Slow: marked wander_sim, run by `make wander-test` (and so by
`make prepush`), one start pose per xdist worker.

Set WANDER_PLOTS=<dir> to keep a PNG of each path (wander_path_<pose>.png) and a JSON of its numbers.
"""
import json
import os
from pathlib import Path

import pytest

from robo import launch
from robo.testing.room import Room
from robo.testing.wander_sim import report, run

ROVER = launch.robot_repo("rover")
DURATION_S = float(os.environ.get("WANDER_SECONDS", "120"))
MIN_PATH_M = 2.5
MARGIN_M = 0.05            # clearance kept beyond the body radius from everything the sensor can see
MAX_HIDDEN_CONTACT_S = 10  # an obstacle below the beam: the stuck check must get it free within this

pytestmark = [
    pytest.mark.wander_sim,
    pytest.mark.timeout(DURATION_S + 150),
    pytest.mark.skipif(not (ROVER / "robo" / "robot.json").exists(), reason=f"no rover repo at {ROVER}"),
]

POSES = {
    # name: (x, y, yaw_deg), extra wander arguments
    "centre": ((0.0, 0.0, 0.0), []),
    "facing-wall-1m": ((1.5, 0.3, 0.0), []),           # the east wall 1 m ahead of the body's centre
    "corner": ((-2.1, 2.1, 135.0), []),                # nose into the north-west corner, walls 0.4 m away
    # The real rover's head today: a cable stops it at about -16 deg, so -15..+70.
    "one-sided-head": ((-2.1, 2.1, 135.0), ["--pan-min=-15"]),
    "one-sided-head-facing-wall": ((1.5, 0.3, 0.0), ["--pan-min=-15"]),
}


def contact_spells(rec, room: Room, name: str) -> list[float]:
    """Durations of the spells the body spent touching (gap under 1 cm) one obstacle."""
    spells, start = [], None
    for t, x, y, _ in rec.path:
        touching = room.clearances(x, y)[name] < 0.01
        if touching and start is None:
            start = t
        elif not touching and start is not None:
            spells.append(t - start)
            start = None
    if start is not None:
        spells.append(rec.path[-1][0] - start)
    return spells


@pytest.mark.parametrize("pose", list(POSES))
def test_wander_in_the_twin(pose, tmp_path):
    start, extra = POSES[pose]
    room = Room.from_model(ROVER / "sim" / "rover.xml")
    plots = os.environ.get("WANDER_PLOTS")
    run_dir = Path(plots) / f"wander_run_{pose}" if plots else tmp_path / "run"   # trace.jsonl, path.json, logs
    rec = run(start, DURATION_S, run_dir, wander_args=extra)
    png = Path(plots) / f"wander_path_{pose}.png" if plots else None
    m = report(rec, room, png, f"wander, {pose}{' ' + ' '.join(extra) if extra else ''}")
    hidden = [b.name for b in room.obstacles if not room.visible(b)]
    m["hidden_contact_s"] = {n: [round(s, 1) for s in contact_spells(rec, room, n)] for n in hidden}
    m["exit_code"] = rec.exit_code
    print(f"\n{pose}: {json.dumps(m)}")
    if plots:
        (Path(plots) / f"wander_path_{pose}.json").write_text(json.dumps(m, indent=1))

    assert rec.exit_code == 0, rec.output           # 6 would be "no way out found"
    assert not rec.summary["behaviour"]["gave_up"], rec.summary
    assert len(rec.path) > 10 * DURATION_S * 0.8, "the pose file was not sampled through the run"
    # Never touches what the sensor can see: walls, the crates above the beam, the box.
    assert m["min_clearance_m"] >= MARGIN_M, (m, rec.output)
    # What it cannot see it may touch, but does not stay stuck on.
    for name, spells in m["hidden_contact_s"].items():
        assert all(s <= MAX_HIDDEN_CONTACT_S for s in spells), (name, spells, rec.output)
    # A meaningful path into more than one part of the room (the twin's rover cruises at about 8.5 cm/s
    # at the default speed cap: 2.5 m is half a minute of driving).
    assert m["path_m"] > MIN_PATH_M, (m, rec.output)
    assert len(m["regions"]) >= 2, (m, rec.output)
    assert m["states"]["SCAN"] >= 1 and m["states"]["TURN"] >= 1, m
    # The firmware's stand-off is the backstop, not the avoidance.
    assert m["blocked_events"] <= 2, (m, rec.output)
    # It ends at HOME with control released.
    assert "homed, control released" in rec.output
    assert rec.final_state is not None and rec.final_state.at_home
    assert rec.final_control is not None and rec.final_control.holder_id == ""
