"""`robo.maprun explore --director` and `status` with the explore director (robo-control#122): the field goes out, and the
status says the director in force, who chose last and why. The robot is the fake mapper; the director is stubbed by a
thread that answers each offer, so no model is involved."""
from __future__ import annotations

import os
import subprocess
import sys
import time

import pytest

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import maprun, mapcontrol
from robo.testing.slam_fake import FakeMapper
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(90)


@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


@pytest.fixture
def mapper(wire):
    m = FakeMapper(wire.bus(), wire.description, speed=8.0, wait_s=1.0).start()
    end = time.monotonic() + 15.0
    while m.controller.control_state is None and time.monotonic() < end:
        time.sleep(0.05)
    assert m.controller.control_state is not None
    yield m
    m.close()


def tool(wire, *args: str, timeout: float = 60.0) -> tuple[int, str]:
    p = subprocess.run([sys.executable, "-m", "robo.maprun", "--robot", wire.description.id, *args],
                       env=dict(os.environ, **wire.env()), capture_output=True, text=True, timeout=timeout)
    return p.returncode, p.stdout + p.stderr


def test_the_director_option_sets_the_field_of_the_command():
    ap = maprun._parser()
    assert maprun._limits(ap.parse_args(["explore"])).director == pb.DIRECTOR_UNSPECIFIED
    assert maprun._limits(ap.parse_args(["explore", "--director", "onboard"])).director == pb.DIRECTOR_ONBOARD
    assert maprun._limits(ap.parse_args(["explore", "--director", "external"])).director == pb.DIRECTOR_EXTERNAL
    with pytest.raises(SystemExit):
        ap.parse_args(["explore", "--director", "gpt"])
    assert "external director" in mapcontrol.describe_limits(pb.ExploreLimits(director=pb.DIRECTOR_EXTERNAL))
    assert "director" not in mapcontrol.describe_limits(pb.ExploreLimits())


def test_status_prints_the_director_the_last_choices_source_and_its_reason(wire, mapper):
    code, out = tool(wire, "status")
    assert code == 0 and "director" not in out, "an idle mapper with no director in play says nothing about one"
    director_bus = wire.bus()                                      # a director that answers every offer with its last id
    director_bus.subscribe(robo_bus.map_candidates_key(wire.description.id), lambda _k, m: director_bus.publish(
        robo_bus.map_choice_key(wire.description.id),
        pb.ExploreChoice(director="stub@test", decision_id=m.decision_id, map_id=m.map_id, reason="the far one has the most floor",
                         candidate_id=max(c.id for c in m.candidates if c.reachable))), pb.ExploreCandidates)
    time.sleep(0.5)
    code, out = tool(wire, "explore", "--director", "external", "--time-limit", "300", "--speed", "0.1", "--wait")
    assert code == 0, out
    assert "director: external, last choice: director" in out and "the far one has the most floor" in out, out
    assert mapper.limits.director == pb.DIRECTOR_EXTERNAL and len(mapper.offers) >= 2
    assert all(s == pb.CHOICE_DIRECTOR for _, _, s, _ in mapper.resolved)
    code, out = tool(wire, "status")                               # after the run: still said, with the decision
    assert code == 0 and "director: external, last choice: director (decision 7, candidate 7): the far one" in out, out


def test_with_no_director_heard_the_status_says_the_robot_chose_for_itself(wire, mapper):
    code, out = tool(wire, "explore", "--director", "external", "--time-limit", "300", "--speed", "0.1", "--wait")
    assert code == 0, out
    assert "director: external, last choice: on-board because none heard" in out, out
    assert "no choice came within wait_s" in out
    assert all(s == pb.CHOICE_ONBOARD_NONE_HEARD for _, _, s, _ in mapper.resolved)


def test_an_onboard_run_stays_as_it_was(wire, mapper):
    code, out = tool(wire, "explore", "--director", "onboard", "--time-limit", "300", "--speed", "0.1", "--wait")
    assert code == 0 and "director" not in out, out
    assert mapper.limits.director == pb.DIRECTOR_ONBOARD and mapper.offers
    assert all(s == pb.CHOICE_ONBOARD for _, _, s, _ in mapper.resolved)
