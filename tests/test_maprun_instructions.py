"""`robo.maprun goal | hint | clear-goal | status | explore --goal` (robo-control#122): the command-line twin of the Map tab's
instruction row. The robot is the fake mapper; the director is the real service with a stand-in model."""
from __future__ import annotations

import os
import subprocess
import sys
import time

import pytest

import robo_v1_pb2 as pb
from robo import maprun
from robo.director.service import Director, Settings
from robo.testing.director_stub import StubOllama
from robo.testing.slam_fake import FakeMapper
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(120)


@pytest.fixture
def wire(monkeypatch):
    w = Wire(monkeypatch).start()
    yield w
    w.close()


@pytest.fixture
def mapper(wire):
    m = FakeMapper(wire.bus(), wire.description, speed=8.0, wait_s=1.5).start()
    end = time.monotonic() + 15.0
    while m.controller.control_state is None and time.monotonic() < end:
        time.sleep(0.05)
    assert m.controller.control_state is not None
    yield m
    m.close()


@pytest.fixture
def director(wire, mapper):
    stub = StubOllama()
    d = Director(wire.bus(), Settings(host=stub.url, picture=False, margin_s=0.1, min_budget_s=0.5)).start()
    time.sleep(0.5)
    yield d, stub
    d.stop()
    stub.close()


def tool(wire, *args: str, timeout: float = 90.0) -> tuple[int, str]:
    p = subprocess.run([sys.executable, "-m", "robo.maprun", "--robot", wire.description.id, "--hear-s", "6", *args],
                       env=dict(os.environ, **wire.env()), capture_output=True, text=True, timeout=timeout)
    return p.returncode, p.stdout + p.stderr


def test_the_commands_parse():
    ap = maprun._parser()
    assert ap.parse_args(["goal", "Find the bedroom."]).text == "Find the bedroom."
    assert ap.parse_args(["hint", "the doorway"]).cmd == "hint"
    assert ap.parse_args(["clear-goal"]).cmd == "clear-goal"
    assert ap.parse_args(["explore", "--goal", "Find the bedroom."]).goal == "Find the bedroom."
    assert ap.parse_args(["explore"]).goal is None
    with pytest.raises(SystemExit):
        ap.parse_args(["goal"])


def test_goal_with_onboard_or_no_text_is_a_usage_error():
    assert maprun.main(["explore", "--goal", "x", "--director", "onboard"]) == maprun.USAGE
    assert maprun.main(["explore", "--goal", "  "]) == maprun.USAGE


def test_goal_hints_status_and_clear_against_a_real_director(wire, mapper, director):
    d, stub = director
    code, out = tool(wire, "goal", "Find the bedroom. Try exploring through the door.")
    assert code == 0, out
    assert "goal (console, " in out
    assert "Find the bedroom. Try exploring through the door." in out and "maprun" in out
    code, out = tool(wire, "hint", "the hallway has different carpet")
    assert code == 0 and "hints (1), newest last: (1) the hallway has different carpet" in out, out
    code, out = tool(wire, "hint", "the doorway, not the door: the door stands open at 90 degrees")
    assert code == 0 and "(2) the doorway, not the door" in out, out
    held = d.book.held(wire.description.id)
    assert held.goal.startswith("Find the bedroom") and len(held.hints) == 2
    code, out = tool(wire, "explore", "--director", "external", "--time-limit", "300", "--speed", "0.1", "--wait")
    assert code == 0, out
    prompt = stub.chats[-1]["messages"][1]["content"]
    assert "The operator's goal for this run: Find the bedroom. Try exploring through the door." in prompt
    assert "Operator hints, newest last: (1) the hallway has different carpet; (2) the doorway, not the door" in prompt
    code, out = tool(wire, "status")
    assert code == 0 and "goal (console, " in out and "hints (2)" in out and "last instruction: hint from" in out, out
    code, out = tool(wire, "clear-goal")
    assert code == 0 and "no goal" in out, out
    held = d.book.held(wire.description.id)
    assert (held.goal, held.hints) == ("", [])


def test_a_long_text_says_it_will_be_cut(wire, mapper, director):
    code, out = tool(wire, "hint", "h" * 300)
    assert code == 0 and "the first 200 of 300 characters will be used" in out, out


def test_explore_goal_sets_the_goal_then_starts_with_the_external_director(wire, mapper, director):
    d, stub = director
    code, out = tool(wire, "explore", "--goal", "Find the bedroom.", "--time-limit", "300", "--speed", "0.1", "--wait")
    assert code == 0, out
    assert out.index("Find the bedroom.") < out.index("accepted"), "the goal is held before the run starts"
    assert mapper.limits.director == pb.DIRECTOR_EXTERNAL
    assert "The operator's goal for this run: Find the bedroom." in stub.chats[0]["messages"][1]["content"]


def test_with_no_director_heard_an_instruction_says_so_and_a_goal_run_does_not_start(wire, mapper):
    code, out = tool(wire, "goal", "Find the bedroom.")
    assert code == 3 and "no director heard" in out, out
    code, out = tool(wire, "explore", "--goal", "Find the bedroom.", "--time-limit", "300")
    assert code == 3 and "not starting" in out, out
    assert mapper.state != pb.EXPLORE_EXPLORING and mapper.limits.director == pb.DIRECTOR_UNSPECIFIED
