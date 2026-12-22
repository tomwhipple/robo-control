"""Keyframes nobody announced (robo/labeller/old.py; rover-bot#164): the labeller asks the mapper for those of the robot's map it
has no record of, and labels them behind the live ones. Synthetic maps (test_labeller_joined.py), a fake bus that answers the
question, a fake fetch and a fake model that sees nothing; the service's own worker thread."""
import contextlib
import json
import threading
import time

import pytest

import robo_v1_pb2 as pb
from robo.labeller import __main__ as labeller_main
from robo.labeller import ollama
from robo.labeller import old as old_mod
from robo.labeller.service import Labeller, Settings
from tests.test_labeller_joined import A_PLACES, CHAIR, S, Map, graph, join, label, lines, two_maps
from tests.test_labeller_joined import FakeBus as QuietBus

pytestmark = pytest.mark.timeout(60)
JPEG = b"\xff\xd8\xff\xc0\x00\x0b\x08\x01\xe6\x02\x88\x01\x01\x11\x00\xff\xd9"       # a header with the size, no picture
KEY = "robo/robot/rover/map/"


def wait_until(cond, what, timeout=15.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, f"timed out waiting for {what}"
        time.sleep(0.005)


class Rover(QuietBus):
    """The bus and the rover on it: `map` is the map it is on, `also` keyframes it tells of besides; it says so 50 times a second."""

    def __init__(self, on, answers=True):
        super().__init__()
        self.map, self.answers = on, answers
        self.asked, self.fetched, self.labelled = [], [], []
        self.broken: set[int] = set()              # ids whose picture cannot be had
        self.hold: threading.Event | None = None     # the model waits for it
        self.on_ask = lambda: None
        self.status = True

    def request_all(self, key, msg, reply_cls, timeout_s):
        self.asked.append((key, msg.map_id))
        self.on_ask()
        return [kf for kf, _ in self.map.keyframes] if self.answers and msg.map_id == self.map.map_id else []

    def fetch(self, url):
        kf_id = int(url.rsplit("/", 1)[1].removesuffix(".jpg"))
        self.fetched.append((self.map.map_id, kf_id))
        if kf_id in self.broken:
            raise ollama.ImageError(f"{url}: HTTP Error 404")
        return JPEG

    def ask(self, jpeg, w, h):
        if self.hold is not None:
            assert self.hold.wait(20)
        return ollama.Answer('{"objects": []}', "stop", 0.0, 1, 1, 0.0)


@contextlib.contextmanager
def running(rover, tmp_path, **settings):
    lab = Labeller(rover, Settings(**{"host": "http://127.0.0.1:9", "state_dir": tmp_path, "snapshot_period_s": 3600, "unload_on_stop": False,
                                      "old_retry_s": 0.05, "old_hours": None, "backoff_min_s": 0.02, **settings}), fetch=rover.fetch)
    lab.model.ask = rover.ask
    record = lab.label

    def labelled(rid, kf, *a, **k):
        out = record(rid, kf, *a, **k)
        rover.labelled.append((kf.map_id, kf.id))
        return out
    lab.label = labelled
    done = threading.Event()

    def say():
        while not done.wait(0.02):
            if rover.status:
                lab._on_status_msg(KEY + "status", pb.MapStatus(map_id=rover.map.map_id))
    lab.start()
    teller = threading.Thread(target=say, daemon=True)
    teller.start()
    try:
        yield lab
    finally:
        if rover.hold is not None:
            rover.hold.set()
        done.set()
        teller.join()
        lab.stop()


def stations(lab, m):
    lab._on_stations_msg(KEY + "stations", graph(m) if isinstance(m, Map) else m)


def station_ids(m):
    return {k for s, _ in m.stations for k in s.keyframe_ids}


def kept(tmp_path, map_id):
    return {r["id"] for r in lines(tmp_path / map_id, "keyframes.jsonl")} if (tmp_path / map_id / "keyframes.jsonl").exists() else set()


def one_map(map_id="map-a"):
    return Map(map_id, (0.0, 0.0, 0.0), A_PLACES, 1000 * S)


def test_after_a_restart_what_was_never_labelled_is_asked_for_and_labelled_once(tmp_path):
    m = one_map()
    label(Labeller(QuietBus(), Settings(state_dir=tmp_path)), m, [CHAIR], only=lambda kf: kf.id < 7)
    rover = Rover(m)
    with running(rover, tmp_path) as lab:
        stations(lab, m)
        wait_until(lambda: kept(tmp_path, "map-a") >= station_ids(m), "every station keyframe labelled")
        wait_until(lab.idle, "idle")
        stations(lab, m)
        time.sleep(0.2)
        assert rover.asked == [("robo/robot/rover/map/keyframe", "map-a")], "nothing is missing any more: not asked again"
        assert sorted(rover.labelled) == [("map-a", k) for k in sorted(station_ids(m)) if k >= 7], "each once, and no labelled one again"
        assert lab.status()["old_keyframes"] == {"waiting": 0, "given_up": 0}
    assert len(lines(tmp_path / "map-a", "keyframes.jsonl")) == len(kept(tmp_path, "map-a"))
    assert [k for _, k in rover.labelled][:4] == [7, 12, 18, 8], "a station with nothing named goes first (of 7's, nothing was in view)"


def test_on_a_joined_map_they_are_asked_for_after_the_carrying_and_only_what_it_lacks(tmp_path):
    a, b = two_maps()
    before = Labeller(QuietBus(), Settings(state_dir=tmp_path))
    label(before, a, [CHAIR])
    label(before, b, [CHAIR], only=lambda kf: kf.id < 12)           # B's last station and a half were never labelled
    j, g = join("j", (0.0, 0.0, 0.0), a, b)
    rover = Rover(j)
    seen = []
    rover.on_ask = lambda: seen.append(((tmp_path / "j" / "joined.json").exists(), kept(tmp_path, "j")))
    with running(rover, tmp_path) as lab:
        stations(lab, g)
        wait_until(lambda: kept(tmp_path, "j") >= station_ids(j), "all of the joined map labelled")
        wait_until(lab.idle, "idle")
        rb = lab._robot("rover")
        assert rb.store.map_id == "j" and any("chair" in str(t.names) for t in rb.store.tracks.values())
    (carried, had), = seen
    assert carried and had, "asked with the carrying done"
    assert {k for _, k in rover.labelled} == station_ids(j) - had and not {k for _, k in rover.labelled} & had


def test_nothing_old_is_labelled_while_the_carrying_fails(tmp_path, monkeypatch):
    m = one_map()
    rover = Rover(m)
    with running(rover, tmp_path) as lab:
        carry = lab._carry_into

        def full(*_):
            raise OSError("no space left")
        monkeypatch.setattr(lab, "_carry_into", full)
        stations(lab, m)
        time.sleep(0.3)
        assert not rover.asked and not rover.labelled
        monkeypatch.setattr(lab, "_carry_into", carry)
        stations(lab, m)
        wait_until(lambda: len(rover.labelled) == len(station_ids(m)), "all labelled")


def test_a_mapper_that_does_not_answer_is_logged_once_and_live_keyframes_go_on(tmp_path, capsys):
    m = one_map()
    rover = Rover(m, answers=False)
    with running(rover, tmp_path, reask_s=0.05) as lab:
        stations(lab, m)
        wait_until(lambda: len(rover.asked) >= 3, "asked again after the pause")
        lab._on_keyframe_msg(KEY + "keyframe", m.keyframes[0][0])
        wait_until(lambda: rover.labelled == [("map-a", 0)], "the live one labelled")
        rover.request_all = lambda *a: (_ for _ in ()).throw(RuntimeError("no session"))
        time.sleep(0.2)
        assert lab._threads[0].is_alive() and lab.status()["state"] == "idle"
    assert capsys.readouterr().err.count("did not answer") == 1


def test_the_mapper_is_asked_at_most_every_reask_s(tmp_path):
    m = one_map()
    rover = Rover(m, answers=False)
    with running(rover, tmp_path) as lab:
        for _ in range(5):
            stations(lab, m)
            time.sleep(0.05)
        assert len(rover.asked) == 1


def test_live_ones_go_first_and_a_nearly_full_queue_loses_none_of_them_to_old_ones(tmp_path):
    m = one_map()
    live = Map("map-a", (0.0, 0.0, 0.0), A_PLACES[:1], 5000 * S, kf0=100, station0=50)
    rover = Rover(m)
    rover.hold = threading.Event()
    with running(rover, tmp_path, queue_max=5) as lab:
        stations(lab, m)
        wait_until(lambda: rover.fetched, "an old one at the model")
        for kf, _ in live.keyframes:                        # five: as many as the queue holds
            lab._on_keyframe_msg(KEY + "keyframe", kf)
        n = len(station_ids(m))
        assert lab.status()["queued"] == 5 and lab.status()["old_keyframes"]["waiting"] == n - 1
        assert lab.backlog("map-a")["waiting"] == 5 + n - 1
        rover.hold.set()
        wait_until(lambda: len(rover.labelled) == n + 5, "all labelled")
        ids = [k for _, k in rover.labelled]
        assert sorted(ids[1:6]) == [100, 101, 102, 103, 104], "the live ones right after the one in hand"
        assert "dropped_queue" not in lab.status()["counts"]


def test_live_ones_are_not_held_up_by_the_retries_of_an_old_one(tmp_path):
    m = one_map()
    rover = Rover(m)
    rover.broken = station_ids(m)
    with running(rover, tmp_path, old_retry_s=30.0, backoff_min_s=30.0) as lab:
        stations(lab, m)
        wait_until(lambda: len(rover.fetched) == len(station_ids(m)), "each tried once, without a pause", timeout=5)


def test_a_keyframe_that_waits_or_is_in_hand_is_not_queued_again(tmp_path):
    m = one_map()
    rover = Rover(m)
    rover.hold = threading.Event()
    with running(rover, tmp_path) as lab:
        stations(lab, m)
        wait_until(lambda: rover.fetched, "an old one at the model")
        in_hand = rover.fetched[0][1]
        by_id = {kf.id: kf for kf, _ in m.keyframes}
        other = next(k for k in sorted(station_ids(m)) if k != in_hand)
        for k in (in_hand, other, other):                      # announced as well, one of them twice
            lab._on_keyframe_msg(KEY + "keyframe", by_id[k])
        assert [kf.id for _, kf, _ in lab._queue] == [other] and lab.status()["counts"]["already_waiting"] == 2
        rover.hold.set()
        wait_until(lambda: len(rover.labelled) >= len(station_ids(m)) and lab.idle(), "all labelled")
        assert sorted(k for _, k in rover.labelled) == sorted(station_ids(m)), "each once"


def test_when_the_rover_leaves_the_map_no_picture_of_another_map_is_taken_for_one_of_it(tmp_path):
    """The ids of every map are the same numbers: map-b's picture 5 must not become map-a's keyframe 5."""
    a, b = one_map("map-a"), one_map("map-b")
    rover = Rover(a)
    rover.hold = threading.Event()
    with running(rover, tmp_path) as lab:
        stations(lab, a)
        wait_until(lambda: rover.fetched, "one of map-a at the model")
        rover.map = b                                      # (its status says so within the second)
        wait_until(lambda: lab._old.at("rover", "map-b"), "the status")
        assert lab.status()["old_keyframes"]["waiting"] == 0 and lab.status()["counts"]["old_dropped_left_map"] == len(station_ids(a)) - 1
        rover.hold.set()
        time.sleep(0.2)
        assert not kept(tmp_path, "map-a"), "the one in hand: its picture may have been map-b's"
        assert [m for m, _ in rover.fetched] == ["map-a"]
        stations(lab, b)
        wait_until(lambda: kept(tmp_path, "map-b") == station_ids(b), "map-b's own")
        assert not kept(tmp_path, "map-a") and rover.asked == [(KEY + "keyframe", "map-a"), (KEY + "keyframe", "map-b")]


def test_a_picture_fetched_before_the_status_of_a_new_map_came_is_not_kept(tmp_path, monkeypatch):
    monkeypatch.setattr("robo.labeller.service.CONFIRM_S", 0.3)
    a = one_map()
    rover = Rover(a)
    with running(rover, tmp_path, old_retry_s=30.0) as lab:
        fetch = lab._fetch

        def switched(url):                                 # the rover changes maps and is not heard for a while
            rover.status = False
            time.sleep(0.05)
            return fetch(url)
        lab._fetch = switched
        stations(lab, a)
        wait_until(lambda: lab.status()["counts"].get("old_not_sure_of_map"), "the doubt")
        assert not rover.labelled and not kept(tmp_path, "map-a")
        rover.status = True


def test_a_rover_not_heard_is_not_asked(tmp_path):
    rover = Rover(one_map())
    rover.status = False
    with running(rover, tmp_path) as lab:
        stations(lab, rover.map)
        time.sleep(0.2)
        assert not rover.asked and lab.idle()


def test_what_cannot_be_labelled_is_not_asked_for_for_ever(tmp_path, capsys):
    m = one_map()
    no_picture, no_camera, untold = 0, 6, 12
    for kf, _ in m.keyframes:
        if kf.id == no_camera:
            kf.ClearField("camera")
    rover = Rover(m)
    rover.broken = {no_picture}
    tell = rover.request_all
    rover.request_all = lambda *a: [kf for kf in tell(*a) if kf.id != untold]
    with running(rover, tmp_path, reask_s=0.05) as lab:
        stations(lab, m)
        wait_until(lambda: lab.status()["old_keyframes"]["given_up"] == 3, "three given up")
        wait_until(lambda: len(kept(tmp_path, "map-a")) == len(station_ids(m)) - 3, "the rest labelled")
        wait_until(lab.idle, "idle")
        asked, fetched = len(rover.asked), len(rover.fetched)
        stations(lab, m)
        time.sleep(0.3)
        assert (len(rover.asked), len(rover.fetched)) == (asked, fetched), "all is accounted for"
        assert asked == old_mod.UNTOLD_MAX and [k for _, k in rover.fetched].count(no_picture) == lab.s.image_tries
        assert no_camera not in [k for _, k in rover.fetched]
    assert "old keyframe 0 of map-a given up after 3 tries" in capsys.readouterr().err


def test_a_model_that_is_down_costs_no_keyframe_and_one_it_never_answers_is_given_up(tmp_path):
    m = one_map()
    rover = Rover(m)
    down, poison = [6], 1
    answer = rover.ask

    def ask(jpeg, w, h):
        if down[0] > 0 or rover.fetched[-1][1] == poison:
            down[0] -= 1
            raise ollama.ModelError("HTTP 500")
        return answer(jpeg, w, h)
    rover.ask = ask
    with running(rover, tmp_path, backoff_max_s=0.05, old_retry_s=0.01) as lab:
        stations(lab, m)
        wait_until(lambda: kept(tmp_path, "map-a") == station_ids(m) - {poison}, "all but one")
        assert lab.status()["old_keyframes"] == {"waiting": 1, "given_up": 0} or lab._current is not None
        live = [kf for kf, _ in Map("map-a", (0.0, 0.0, 0.0), A_PLACES, 5000 * S, kf0=100, station0=50).keyframes]
        while live and not lab.status()["old_keyframes"]["given_up"]:      # others are answered, this one never
            failed = [k for _, k in rover.fetched].count(poison)
            lab.submit("rover", live.pop(0))
            wait_until(lambda: [k for _, k in rover.fetched].count(poison) > failed or lab.status()["old_keyframes"]["given_up"], "another try")
        assert lab.status()["old_keyframes"] == {"waiting": 0, "given_up": 1}


def test_refused_pictures_stop_the_old_ones(tmp_path):
    m = one_map()
    rover = Rover(m)

    def ask(*_):
        raise ollama.PicturesRefused("not local")
    rover.ask = ask
    with running(rover, tmp_path) as lab:
        lab._pictures_refused = ""                       # (the start-up check is of the endpoint, which is not there)
        stations(lab, m)
        wait_until(lambda: lab.status()["state"] == "pictures_not_sent", "refused")
        time.sleep(0.2)
        assert len(rover.fetched) == 1 and lab.status()["old_keyframes"]["waiting"] == len(station_ids(m))


def test_the_driven_line_has_the_old_ones_in_order_and_does_not_run_on_to_the_next_live_one(tmp_path):
    m = one_map()
    more = Map("map-a", (0.0, 0.0, 0.0), A_PLACES[:1], 5000 * S, kf0=100, station0=50)
    rover = Rover(m)
    with running(rover, tmp_path) as lab:
        lab._on_keyframe_msg(KEY + "keyframe", more.keyframes[0][0])
        stations(lab, m)
        wait_until(lambda: len(rover.labelled) == 1 + len(station_ids(m)), "all labelled")
        lab._on_keyframe_msg(KEY + "keyframe", more.keyframes[1][0])
        lab._on_keyframe_msg(KEY + "keyframe", more.keyframes[2][0])
        wait_until(lambda: len(rover.labelled) == 3 + len(station_ids(m)), "the live ones too")
        path, gaps = list(lab._robot("rover").store.path), set(lab._robot("rover").store.gaps)
    rows = lines(tmp_path / "map-a")
    assert [r["id"] for r in rows] == [100, *(kf.id for kf, _ in m.keyframes), 101, 102]
    assert [r["id"] for r in rows if r.get("gap")] == [0, 101] and gaps == {1, len(rows) - 2} and len(path) == len(rows)


def test_it_can_be_turned_off(tmp_path, monkeypatch):
    m = one_map()
    rover = Rover(m)
    with running(rover, tmp_path, ask_rover=False) as lab:
        stations(lab, m)
        time.sleep(0.2)
        assert not rover.asked and not rover.fetched
    monkeypatch.delenv("ROBO_LABELLER_ASK_ROVER", raising=False)
    assert not labeller_main.parser().parse_args([]).no_ask_rover and labeller_main.parser().parse_args(["--no-ask-rover"]).no_ask_rover
    monkeypatch.setenv("ROBO_LABELLER_ASK_ROVER", "0")
    assert labeller_main.parser().parse_args([]).no_ask_rover


def test_none_is_labelled_at_night_and_live_ones_are(tmp_path, monkeypatch):
    m, now = one_map(), [2140]
    monkeypatch.setattr(Labeller, "_hhmm", staticmethod(lambda: now[0]))
    rover = Rover(m)
    with running(rover, tmp_path, old_hours=Settings().old_hours) as lab:
        stations(lab, m)
        lab._on_keyframe_msg(KEY + "keyframe", m.keyframes[0][0])
        wait_until(lambda: len(rover.labelled) == 1, "the live one")
        time.sleep(0.2)
        assert not rover.asked and len(rover.labelled) == 1, "21:40: nothing old is asked for or labelled"
        now[0] = 700
        wait_until(lambda: kept(tmp_path, "map-a") >= station_ids(m), "the old ones, from 07:00 on")
