"""The frontier board (robo/frontiers.py, robo-control#124): what an offer replaces, what is kept faint by number, when it
all goes, who the chosen one is and the words about it; and `maprun status --frontiers`."""
from __future__ import annotations

import threading

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo import maprun
from robo.frontiers import MAX_KEPT, FrontierBoard


def cand(i, x=1.0, y=2.0, size=1.0, path=2.5, reach=True, tries=0, stops=0, own=False, unk=1.5):
    return pb.ExploreCandidate(id=i, x_m=x, y_m=y, size_m=size, path_m=path if reach else 0, reachable=reach, tries=tries,
                               stops=stops, own_choice=own, unknown_m2=unk)


def offer(decision, cands, map_id="m1", t=None, wait=8.0, info=False):
    return pb.ExploreCandidates(map_id=map_id, decision_id=decision, wait_s=0.0 if info else wait,
                                explore_time_s=decision * 20.0 if t is None else t, pose=pb.Pose2D(x_m=0.5, y_m=-1.0),
                                candidates=cands, for_information=info)


def status(state=pb.EXPLORE_EXPLORING, map_id="m1", **kw):
    return pb.MapStatus(map_id=map_id, explore_state=state, **kw)


def ids(frontiers):
    return [f.id for f in frontiers]


def test_a_newer_offer_replaces_the_current_set_and_the_rest_are_kept_by_number():
    b = FrontierBoard()
    b.apply_candidates(offer(1, [cand(1), cand(2), cand(3)]))
    assert ids(b.current()) == [1, 2, 3] and b.earlier() == []
    b.apply_candidates(offer(2, [cand(2), cand(3), cand(4)]))
    assert ids(b.current()) == [2, 3, 4]
    assert ids(b.earlier()) == [1] and b.get(1).last_seen == 1 and b.get(2).first_seen == 1 and b.get(2).offers == 2
    b.apply_candidates(offer(3, [cand(5)]))
    assert ids(b.current()) == [5]
    assert ids(b.earlier()) == [2, 3, 4, 1], "the newest seen first, then by number"
    b.apply_candidates(offer(4, [cand(1, tries=1)]))
    assert ids(b.current()) == [1] and b.get(1).cand.tries == 1 and b.get(1).first_seen == 1, "offered again: current again"


def test_the_same_decision_sent_again_refreshes_and_does_not_count_twice():
    b = FrontierBoard()
    b.apply_candidates(offer(1, [cand(1)]))
    b.apply_candidates(offer(1, [cand(1, stops=1), cand(2)]))
    assert ids(b.current()) == [1, 2] and b.get(1).offers == 1 and b.get(1).cand.stops == 1


def test_a_new_run_or_a_new_map_clears_everything():
    b = FrontierBoard()
    b.apply_candidates(offer(5, [cand(1)], t=100.0))
    b.apply_candidates(offer(6, [cand(2)], t=120.0))
    b.apply_candidates(offer(1, [cand(1)], t=5.0))                       # ids restart: a new run
    assert ids(b.current()) == [1] and b.earlier() == [] and b.decision == 1
    b.apply_candidates(offer(2, [cand(2)], map_id="other", t=25.0))      # another map
    assert ids(b.current()) == [2] and b.earlier() == [] and b.map_id == "other"
    b.apply_candidates(offer(3, [cand(3)], map_id="other", t=45.0))
    b.apply_candidates(offer(4, [cand(4)], map_id="other", t=3.0))       # the clock ran backwards: a new run
    assert ids(b.current()) == [4] and b.earlier() == []


def test_the_status_clears_for_a_new_run_or_map_and_marks_the_end_of_a_run():
    b = FrontierBoard()
    b.apply_status(status())                                            # a console that starts in the middle of a run
    b.apply_candidates(offer(1, [cand(1)]))
    b.apply_candidates(offer(2, [cand(2)]))
    assert len(b) == 2 and not b.run_over
    b.apply_status(status(pb.EXPLORE_ENDED))
    assert b.run_over and len(b) == 2, "the run is over: kept, to be drawn faint"
    b.apply_status(status(pb.EXPLORE_ENDED))
    assert b.run_over and len(b) == 2
    b.apply_status(status(pb.EXPLORE_EXPLORING))                        # the next run
    assert len(b) == 0 and not b.run_over and b.decision == 0
    b.apply_candidates(offer(1, [cand(7)]))
    b.apply_status(status(map_id="m2"))                                 # a new map
    assert len(b) == 0


def test_the_memory_is_bounded_and_drops_the_longest_unseen():
    b = FrontierBoard()
    for d in range(1, MAX_KEPT + 21):
        b.apply_candidates(offer(d, [cand(d)]))
    assert len(b) == MAX_KEPT
    assert b.get(1) is None and b.get(MAX_KEPT + 20) is not None and ids(b.current()) == [MAX_KEPT + 20]


def test_the_chosen_one_comes_from_the_status_then_the_directors_choice():
    b = FrontierBoard()
    b.apply_status(status())
    b.apply_candidates(offer(3, [cand(10, own=True), cand(12), cand(30)]))
    assert b.chosen_id() == 0 and b.own_id() == 10 and b.who() == ""
    b.apply_choice(pb.ExploreChoice(director="qwen4@mac", decision_id=3, candidate_id=30, reason="Frontier #30 is untried",
                                    map_id="m1"))
    assert b.chosen_id() == 30 and b.who() == "director qwen4@mac" and b.reason(30) == "Frontier #30 is untried"
    b.apply_status(status(last_choice_decision_id=3, last_choice_candidate_id=12, last_choice_source=pb.CHOICE_ONBOARD_INVALID,
                          last_choice_reason="the director named #30, which was not reachable"))
    assert b.chosen_id() == 12, "what the robot took wins over what the director named"
    assert "own rule" in b.who() and b.reason(12).startswith("the director named")
    b.apply_choice(pb.ExploreChoice(decision_id=3, candidate_id=0, end=True))      # (a second choice replaces the first)
    assert b.chosen_id() == 12
    b.apply_candidates(offer(4, [cand(12), cand(30)]))
    assert b.chosen_id() == 0, "the status names the older decision"


def test_a_choice_for_another_map_or_an_old_decision_does_not_choose():
    b = FrontierBoard()
    b.apply_candidates(offer(5, [cand(1), cand(2)]))
    b.apply_choice(pb.ExploreChoice(decision_id=4, candidate_id=2, reason="old", map_id="m1"))
    b.apply_choice(pb.ExploreChoice(decision_id=5, candidate_id=2, reason="elsewhere", map_id="zzz"))
    assert b.chosen_id() == 0
    assert b.reason(2) == "chosen at decision 4: old", "an earlier decision that took it is still told"


def test_an_offer_for_information_is_the_robots_own_pick():
    b = FrontierBoard()
    b.apply_candidates(offer(1, [cand(1), cand(2, own=True)], info=True))
    assert b.informational and b.chosen_id() == 2
    b.apply_status(status(last_choice_decision_id=0, last_choice_candidate_id=2, last_choice_source=pb.CHOICE_ONBOARD,
                          last_choice_reason="the nearest"))
    assert b.who() == "the robot's own rule" and b.reason(2) == "the nearest"
    assert "for information" in b.lines()[0] and "CHOSEN" in b.lines()[2]
    old_style = pb.ExploreCandidates(map_id="m1", decision_id=2, wait_s=0.0, candidates=[cand(3, own=True)])
    b.apply_candidates(old_style)
    assert b.informational, "a wait of 0 is for information too"


def test_the_words_about_a_frontier_and_the_text_list():
    b = FrontierBoard()
    assert "none offered yet" in b.lines()[0]
    b.apply_status(status())
    b.apply_candidates(offer(1, [cand(4)]))
    b.apply_candidates(offer(2, [cand(30, size=2.2, tries=1, stops=1, own=True), cand(12, reach=False, unk=0)]))
    b.apply_choice(pb.ExploreChoice(director="d", decision_id=2, candidate_id=30, reason="long 2.2 m edge", map_id="m1"))
    text = b.describe(30)
    assert "Frontier #30: offered at decision 2" in text and "edge 2.2 m" in text and "tried 1, stopped short 1" in text
    assert "chosen for this leg by director d" in text and "long 2.2 m edge" in text
    assert "none found (not reachable)" in b.describe(12) and "not estimated" in b.describe(12)
    assert "offered at decision 1, not since (1 decisions ago)" in b.describe(4)
    assert b.describe(99) == "frontier #99: not known"
    lines = b.lines()
    assert lines[0].startswith("frontiers at decision 2 (waits 8 s for a choice), 2 offered, robot at x 0.50 y -1.00")
    assert any(l.startswith("  #30") and "CHOSEN" in l and "own pick" in l for l in lines)
    assert any(l.startswith("  #12") and "no way" in l for l in lines)
    assert any("chosen #30 by director d: long 2.2 m edge" in l for l in lines)
    assert any("offered earlier, not now: #4 (decision 1)" in l for l in lines)


def test_maprun_status_frontiers_lists_the_latest_offer():
    bus = busmod.Bus()
    out: list[str] = []
    run = maprun.MapRun(bus, "rover", out.append, threading.Event(), requester="t", hear_s=3.0)
    try:
        bus.publish(busmod.map_candidates_key("rover"), offer(7, [cand(30, own=True), cand(12)]))
        bus.publish(busmod.map_choice_key("rover"), pb.ExploreChoice(director="d", decision_id=7, candidate_id=30,
                                                                     reason="most promising", map_id="m1"))
        run.frontiers(5.0)
        text = "\n".join(out)
        assert "frontiers at decision 7" in text and "#30" in text and "CHOSEN" in text and "most promising" in text
        out.clear()
        quiet = maprun.MapRun(bus, "nobody", out.append, threading.Event(), requester="t")
        quiet.frontiers(0.3)
        assert "none offered within 0.3 s" in out[0]
    finally:
        bus.close()
