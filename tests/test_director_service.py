"""The explore director service end to end on a private bus: the fake mapper (robo/testing/slam_fake.py) offers
candidates, the service asks a stub Ollama and answers on the bus, and the mapper's status says who chose. A choice
arrives in time and names an offered candidate; a slow model, an invalid answer and a refusing Mac send nothing; the
history is kept; the status JSON. A live model is tests/test_director_live.py, which never runs in the gate."""
from __future__ import annotations

import json
import time

import pytest

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo import mapcontrol
from robo.director import __main__ as director_main
from robo.director import ollama
from robo.director.service import Director, Settings
from robo.testing.director_stub import StubOllama, pick_last
from robo.testing.slam_fake import FakeMapper
from robo.testing.wire import Wire

pytestmark = pytest.mark.timeout(90)
WAIT_S = 1.6                       # the mapper's wait for a choice in these tests (a real run waits longer)


def wait_until(cond, timeout: float, what: str):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = cond()
        if v:
            return v
        time.sleep(0.02)
    raise AssertionError(f"timed out waiting for {what}")


class Rig:
    """A fake mapper, a director and a console's MapControl on one private bus."""

    def __init__(self, monkeypatch, stub: StubOllama | None, *, host: str | None = None, wait_s: float = WAIT_S,
                 stop_ids=(), **settings) -> None:
        self.wire = Wire(monkeypatch).start()
        self.rid = self.wire.description.id
        self.stub = stub
        self.mapper = FakeMapper(self.wire.bus(), self.wire.description, speed=8.0, wait_s=wait_s, stop_ids=stop_ids).start()
        wait_until(lambda: self.mapper.controller.control_state is not None, 15, "the mapper's ControlState")
        settings.setdefault("margin_s", 0.1)
        settings.setdefault("min_budget_s", 0.5)
        self.director = Director(self.wire.bus(), Settings(host=host or stub.url, **settings)).start()
        self.console = self.wire.bus()
        self.statuses: list[pb.MapStatus] = []
        self.notes: list[pb.Note] = []
        self.control = mapcontrol.MapControl(lambda c: self.console.publish(robo_bus.map_command_key(self.rid), c))
        self.console.subscribe(robo_bus.map_status_key(self.rid), lambda _k, m: self.statuses.append(m), pb.MapStatus)
        self.console.subscribe(robo_bus.session_key("note"), lambda _k, m: self.notes.append(m), pb.Note)
        time.sleep(0.5)                                  # subscriptions reach the publishers' sides

    def explore(self, director=pb.DIRECTOR_EXTERNAL) -> None:
        self.control.explore(pb.ExploreLimits(director=director))
        wait_until(lambda: self.mapper.state == pb.EXPLORE_EXPLORING, 10, "the run to start")

    def stop_run(self) -> None:
        if self.mapper.state == pb.EXPLORE_EXPLORING:
            self.control.stop_exploring()
            wait_until(lambda: self.mapper.state == pb.EXPLORE_ENDED, 15, "the run to end")

    def close(self) -> None:
        self.stop_run()
        self.director.stop()
        self.mapper.close()
        self.wire.close()
        if self.stub:
            self.stub.close()


@pytest.fixture
def rig(monkeypatch):
    made: list[Rig] = []

    def make(stub, **kw):
        made.append(Rig(monkeypatch, stub, **kw))
        return made[-1]
    yield make
    for r in made:
        r.close()


# -- a choice in time ---------------------------------------------------------------------------------------
def test_a_choice_arrives_in_time_and_names_an_offered_candidate(rig):
    r = rig(StubOllama(delay_s=0.05))
    r.explore()
    wait_until(lambda: len(r.mapper.resolved) >= 3, 30, "three decisions")
    for (decision, taken, source, reason), offer in zip(r.mapper.resolved[:3], r.mapper.offers):
        assert source == pb.CHOICE_DIRECTOR and reason == "stub: the last one offered"
        offered = {c.id for c in offer.candidates if c.reachable}
        assert taken in offered and taken == max(offered), "the stub picks the last offered id; never the unreachable 99"
    choices = [c for c in r.mapper.choices if c.decision_id <= 3]
    assert [c.decision_id for c in choices] == [1, 2, 3]
    c = choices[0]
    assert c.director == "qwen4:35b-a3b-nvfp4@127.0.0.1", "who chose: the model and the host it ran on"
    assert c.map_id == r.mapper.map_id and 0.0 < c.took_s < WAIT_S and not c.end and len(c.reason) <= 200
    # the mapper's status shows it, as maprun prints it
    st = wait_until(lambda: next((s for s in reversed(r.statuses) if s.last_choice_decision_id >= 3), None), 10, "a status")
    assert st.director == pb.DIRECTOR_EXTERNAL and st.limits.director == pb.DIRECTOR_EXTERNAL
    assert st.last_choice_source == pb.CHOICE_DIRECTOR and st.last_choice_reason == "stub: the last one offered"
    assert "director" in mapcontrol.director_text(st) and "stub: the last one" in mapcontrol.director_text(st)
    assert r.stub.max_in_flight == 1, "one request at a time"
    body = r.stub.chats[0]
    assert body["think"] is False and body["model"] == "qwen4:35b-a3b-nvfp4" and body["keep_alive"] == "10m"
    assert body["options"]["temperature"] == 0 and body["options"]["num_predict"] == 160
    assert body["format"]["properties"]["candidate"]["enum"] == sorted(body["format"]["properties"]["candidate"]["enum"])
    assert "SOUTH" in body["messages"][1]["content"] and body["messages"][0]["role"] == "system"
    st = r.director.status()
    assert st["counts"]["sent"] >= 3 and st["state"] in ("idle", "deciding") and not st["counts"].get("failed")


def test_the_picture_is_sent_when_the_map_is_known_and_left_out_by_the_setting(rig):
    r = rig(StubOllama(), picture=True)
    r.explore()
    wait_until(lambda: len(r.stub.chats) >= 3, 30, "decisions")
    with_pic = [b for b in r.stub.chats if "images" in b["messages"][1]]
    assert with_pic, "the fake map arrives, so later decisions carry the picture"
    assert all(b["messages"][1]["images"][0].startswith("iVBOR") for b in with_pic), "a PNG, base64"
    assert "north-up" in with_pic[0]["messages"][1]["content"]


def test_without_the_picture_setting_no_image_is_sent(rig):
    r = rig(StubOllama(), picture=False)
    r.explore()
    wait_until(lambda: len(r.stub.chats) >= 2, 30, "decisions")
    assert all("images" not in b["messages"][1] for b in r.stub.chats)
    assert "north-up" not in r.stub.chats[0]["messages"][1]["content"]


def test_an_onboard_run_gets_no_offer_and_no_choice(rig):
    r = rig(StubOllama())
    r.explore(director=pb.DIRECTOR_ONBOARD)
    wait_until(lambda: len(r.mapper.resolved) >= 2, 30, "decisions")
    assert all(s == pb.CHOICE_ONBOARD for _, _, s, _ in r.mapper.resolved)
    assert r.stub.chats == [] and r.director.status()["counts"].get("offers", 0) == 0


# -- what is never sent -------------------------------------------------------------------------------------
def test_a_slow_model_sends_nothing_and_the_robot_takes_its_own(rig):
    r = rig(StubOllama(delay_s=5.0))
    r.explore()
    wait_until(lambda: len(r.mapper.resolved) >= 2, 30, "two decisions")
    assert [s for _, _, s, _ in r.mapper.resolved[:2]] == [pb.CHOICE_ONBOARD_NONE_HEARD] * 2
    assert [t for _, t, _, _ in r.mapper.resolved[:2]] == [1, 2], "the robot's own choice each time: the nearest leg"
    time.sleep(0.5)
    assert r.mapper.choices == [], "never a late answer"
    st = r.director.status()
    assert st["counts"]["failed"] >= 2 and not st["counts"].get("sent") and st["state"] == "failing"
    assert "timed out" in st["last_error"] or "timeout" in st["last_error"]
    status = next(s for s in r.statuses if s.last_choice_decision_id == 1)
    assert status.last_choice_source == pb.CHOICE_ONBOARD_NONE_HEARD and status.last_choice_candidate_id == 1


def test_an_answer_that_comes_after_the_wait_is_counted_late_and_not_sent(monkeypatch):
    """The request itself is bounded by the wait, so a late reply is only possible when the model call overruns it: this
    one ignores its timeout. Nothing is published."""
    class Bus:
        published: list = []

        def publish(self, key, msg):
            self.published.append((key, msg))

        def subscribe(self, *a, **k):
            pass

    class SlowModel:
        model, host, think = "m", "http://127.0.0.1:1", False

        def ask(self, system, prompt, schema, png, timeout_s):
            time.sleep(0.4)
            return ollama.Answer('{"candidate": 1, "reason": "too late"}', "", "stop", 0.4, 0.4, 5, 5, 0.0)

        def unload(self):
            pass
    d = Director(Bus(), Settings(margin_s=0.0, min_budget_s=0.1, picture=False), model=SlowModel())
    msg = pb.ExploreCandidates(map_id="m", decision_id=1, wait_s=0.3, candidates=[
        pb.ExploreCandidate(id=1, reachable=True, path_m=1.0)])
    d._on_candidates(robo_bus.map_candidates_key("rover"), msg)
    d._robots["rover"].pending = None                 # as the worker takes it
    d.decide("rover", msg, time.monotonic())
    assert d.status()["counts"]["late"] == 1 and Bus.published == []


@pytest.mark.parametrize("content,why", [
    ('{"candidate": 99, "reason": "the unreachable one"}', "not offered"),
    ('{"candidate": 8, "reason": "unknown"}', "not offered"),
    ("I think the first one.", "not JSON"),
    ('{"reason": "no id"}', "not an integer")])
def test_an_invalid_answer_sends_nothing(rig, content, why):
    r = rig(StubOllama(reply=lambda body: content))
    r.explore()
    wait_until(lambda: len(r.mapper.resolved) >= 2, 30, "two decisions")
    time.sleep(0.3)
    assert r.mapper.choices == []
    assert [s for _, _, s, _ in r.mapper.resolved[:2]] == [pb.CHOICE_ONBOARD_NONE_HEARD] * 2
    st = r.director.status()
    assert st["counts"]["invalid"] >= 2 and not st["counts"].get("sent")
    assert why in st["last_error"] or why in json.dumps(st["recent"])


def test_the_mac_refusing_connections_sends_nothing_and_the_status_says_so(rig):
    dead = StubOllama()
    url = dead.url
    dead.close()                                    # nothing listens on this port now: connection refused
    r = rig(None, host=url)
    r.explore()
    wait_until(lambda: len(r.mapper.resolved) >= 2, 30, "two decisions")
    assert r.mapper.choices == []
    assert [s for _, _, s, _ in r.mapper.resolved[:2]] == [pb.CHOICE_ONBOARD_NONE_HEARD] * 2, "the run goes on, on its own rule"
    st = r.director.status()
    assert st["state"] == "failing" and st["counts"]["failed"] >= 2 and "refused" in st["last_error"].lower()
    note = wait_until(lambda: next((n for n in r.notes if n.author == "director"), None), 5, "the session note")
    assert "failing" in note.text and "own choices" in note.text


def test_a_model_that_comes_back_is_noted_and_chosen_from_again(rig):
    stub = StubOllama()
    stub.fail = 1                                    # the first request answers 500
    r = rig(stub)
    r.explore()
    wait_until(lambda: len([s for _, _, s, _ in r.mapper.resolved if s == pb.CHOICE_DIRECTOR]) >= 1, 30, "a director choice")
    assert r.mapper.resolved[0][2] == pb.CHOICE_ONBOARD_NONE_HEARD
    assert wait_until(lambda: any("answering again" in n.text for n in r.notes), 5, "the recovery note")
    assert r.director.status()["counts"]["model_failures"] == 1


def test_a_choice_to_end_ends_the_run_only_when_allowed(rig):
    r = rig(StubOllama(reply=lambda body: json.dumps({"candidate": 1, "end": True, "reason": "the rest is not worth it"})),
            allow_end=True)
    r.explore()
    wait_until(lambda: r.mapper.state == pb.EXPLORE_ENDED, 30, "the run to end")
    assert r.mapper.end == pb.END_DONE and "the rest is not worth it" in r.mapper.end_text
    assert r.mapper.choices[0].end and r.mapper.choices[0].candidate_id == 0


def test_without_allow_end_an_end_answer_is_only_a_choice_of_its_candidate(rig):
    r = rig(StubOllama(reply=lambda body: json.dumps({"candidate": 1, "end": True, "reason": "stop"})))
    r.explore()
    wait_until(lambda: len(r.mapper.resolved) >= 2, 30, "decisions")
    assert r.mapper.state == pb.EXPLORE_EXPLORING and not r.mapper.choices[0].end and r.mapper.choices[0].candidate_id == 1


# -- the history and the status -----------------------------------------------------------------------------
def test_the_history_is_kept_and_reaches_the_next_brief(rig):
    r = rig(StubOllama(), stop_ids=(7,))              # the last leg's candidate stops short when taken
    r.explore()
    wait_until(lambda: len(r.mapper.resolved) >= 3, 30, "decisions")
    rb = r.director._robots[r.rid]
    wait_until(lambda: len(rb.history.decisions) >= 3 and rb.history.decisions[0].outcome, 10, "the first outcome")
    d = rb.history.decisions
    assert [x.decision_id for x in d[:3]] == [1, 2, 3]
    assert d[0].sent and d[0].chosen == 7 and d[0].reason == "stub: the last one offered" and d[0].took_s > 0
    assert "#7 stopped the rover short (tried 0 -> 1, stopped 0 -> 1)" in d[0].outcome
    assert d[0].source == pb.CHOICE_DIRECTOR and d[0].taken == 7
    third = r.stub.chats[2]["messages"][1]["content"]
    assert "What you and the rover did in the last decisions" in third and "chose #7 (director): #7 stopped the rover short" in third
    assert "tried 2, stopped 2" in third, "the candidate's own tries and stops, from the offer"


def test_the_status_is_json_and_counts_what_happened(rig):
    r = rig(StubOllama())
    r.explore()
    wait_until(lambda: len(r.mapper.resolved) >= 2, 30, "decisions")
    st = json.loads(json.dumps(r.director.status()))
    assert set(st) >= {"state", "model", "host", "director", "think", "picture", "last_error", "counts", "seconds_median",
                       "seconds_p95", "robots", "recent"}
    assert st["model"] == "qwen4:35b-a3b-nvfp4" and st["picture"] is True and st["think"] is False
    assert st["counts"]["offers"] >= 2 and st["counts"]["sent"] >= 2 and st["seconds_median"] is not None
    assert st["robots"][r.rid]["decisions"] >= 2
    assert st["recent"][0]["outcome"] == "sent" and st["recent"][0]["candidate"] == 7


def test_only_the_named_robots_are_directed(rig):
    r = rig(StubOllama(), robots=frozenset({"someone-else"}))
    r.explore()
    wait_until(lambda: len(r.mapper.resolved) >= 1, 30, "a decision")
    time.sleep(0.5)
    assert r.stub.chats == [] and r.mapper.choices == []


# -- the settings and the arguments -------------------------------------------------------------------------
def test_no_cloud_model_or_endpoint_is_ever_asked():
    for host, model in (("http://127.0.0.1:11434", "kimi-k3:cloud"), ("http://127.0.0.1:11434", "glm-5.2-cloud"),
                        ("https://ollama.com", "qwen4:35b-a3b-nvfp4"), ("http://api.ollama.com:11434", "x")):
        with pytest.raises(ollama.Refused):
            ollama.Ollama(host, model)
    assert director_main.main(["--host", "https://ollama.com"]) == 2


def test_the_defaults_are_the_macs_qwen4_and_everything_is_a_setting():
    args = director_main.parser().parse_args([])
    assert args.host == "http://100.122.143.78:11434" and args.model == "qwen4:35b-a3b-nvfp4"
    assert args.think == "off" and not args.no_picture and not args.allow_end and not args.robot
    args = director_main.parser().parse_args(["--host", "mira", "--model", "qwen2.5vl:latest", "--no-picture", "--think", "low",
                                              "--allow-end", "--robot", "rover"])
    assert (args.host, args.model, args.no_picture, args.think, args.allow_end, args.robot) == (
        "mira", "qwen2.5vl:latest", True, "low", True, ["rover"])
    assert ollama.normalise_host("mira") == "http://mira:11434"


def test_the_ollama_request_is_structured_unthinking_and_keeps_the_model_loaded():
    m = ollama.Ollama("http://127.0.0.1:11434", "qwen4:35b-a3b-nvfp4")
    body = m.request_body("sys", "brief", {"type": "object"}, b"\x89PNG")
    assert body["think"] is False and body["stream"] is False and body["format"] == {"type": "object"}
    assert body["keep_alive"] == "10m" and body["options"] == {"temperature": 0, "seed": 42, "num_predict": 160, "num_ctx": 8192}
    assert body["messages"][1]["images"] and "images" not in m.request_body("s", "b", {}, None)["messages"][1]


# --- camera pictures stay on the local network (robo/egress.py, docs/privacy.md) -------------------------------------
def test_the_map_picture_is_not_sent_to_a_model_that_ollama_forwards_to_a_cloud(rig, capsys):
    """/api/show names a remote host: the director asks nothing with a picture, the run goes on on the robot's own rule."""
    from robo import egress
    egress.forget_verdicts()
    stub = StubOllama()
    stub.remote_host = "https://ollama.com"
    r = rig(stub, picture=True)
    r.explore()
    wait_until(lambda: r.director.status()["counts"].get("failed", 0) >= 2, 30, "two refused decisions")
    assert not stub.chats, "no request, with a picture or without, was sent"
    assert "forwarded to https://ollama.com" in r.director.status()["last_error"]
    assert "local: NO" in capsys.readouterr().err
    egress.forget_verdicts()


def test_a_text_only_request_needs_no_verdict_and_a_picture_needs_a_local_endpoint():
    from robo import egress
    egress.forget_verdicts()
    stub = StubOllama(reply=lambda body: json.dumps({"candidate": 1, "reason": "x"}))
    try:
        m = ollama.Ollama(stub.url, "qwen4:35b-a3b-nvfp4")
        m.ask("s", "p", {"type": "object"}, None, 5)
        assert not stub.shows and len(stub.chats) == 1
        m.ask("s", "p", {"type": "object"}, b"\x89PNGxx", 5)
        assert len(stub.shows) == 1 and len(stub.chats) == 2
        m.ask("s", "p", {"type": "object"}, b"\x89PNGxx", 5)
        assert len(stub.shows) == 1, "the verdict is kept for the process"
        far = ollama.Ollama("http://203.0.113.9:11434", "qwen4:35b-a3b-nvfp4")
        with pytest.raises(ollama.PicturesRefused, match="not on the local network"):
            far.ask("s", "p", {"type": "object"}, b"\x89PNGxx", 5)
    finally:
        stub.close()
        egress.forget_verdicts()
