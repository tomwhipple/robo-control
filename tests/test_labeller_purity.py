"""The measure of how good the objects are (robo/labeller/purity.py) and the split that repairs an impure object
(merge.Store.split_contradicted, splits.SplitLog), robo-control#99. The replay floor on the hand-checked maps is in
test_consolidation_replay.py."""
from types import SimpleNamespace

import pytest

from robo.labeller import merge, purity, splits


def pair(a, b, verdict):
    return SimpleNamespace(refs_a=a, refs_b=b, verdict=verdict)


# four sides of three sightings each: A and B are one thing (S), C is another (D from A), E was not compared with anything
A = [(1, 0), (2, 0), (3, 0)]
B = [(4, 0), (5, 0), (6, 0)]
C = [(7, 0), (8, 0), (9, 0)]
E = [(10, 0), (11, 0)]
PAIRS = [pair(A, B, "S"), pair(A, C, "D"), pair(E, C, "U")]


def owners(*groups):
    return {r: i for i, g in enumerate(groups) for r in g}


def test_things_join_sides_by_S_and_keep_checked_differences_apart():
    th = purity.things(PAIRS)
    assert th.n_things == 3                      # {A, B}, {C}, {E}
    assert th.thing(A[0]) == th.thing(B[2]) != th.thing(C[0])
    assert th.thing(E[0]) is not None and th.thing((99, 9)) is None
    assert len(th.different) == 1                # the U pair says nothing
    assert purity.things([pair(A, B, "S"), pair(A, B, "D")]).conflicts == 1


def test_a_perfect_replay_is_pure_and_complete():
    m = purity.measure(purity.things(PAIRS), owners(A + B, C, E))
    assert (m.purity, m.completeness) == (1.0, 1.0)
    assert (m.same, m.different, m.same_total, m.objects, m.things, m.impure) == (9, 0, 9, 3, 3, 0)


def test_one_object_per_side_is_pure_and_misses_every_same_pair():
    m = purity.measure(purity.things(PAIRS), owners(A, B, C, E))
    assert m.purity == 1.0                       # nothing was merged that should not be (no pairs at all: vacuously pure)
    assert (m.same, m.same_total, m.completeness, m.split_things) == (0, 9, 0.0, 1)


def test_a_merge_across_a_checked_difference_costs_purity_and_is_counted():
    # B is merged with C (D from A, same as B): 3x3 pairs of B and C are 'unchecked' (never compared), A-C is what D says.
    th = purity.things(PAIRS)
    m = purity.measure(th, owners(A + C, B, E))
    assert m.different == 9 and m.same == 0 and m.purity == 0.0 and m.impure == 1
    assert m.completeness == 0.0
    # everything in one object: A-B same (9), A-C different (9), B-C different through the thing (D joins A's thing to C)
    m = purity.measure(th, owners(A + B + C + E))
    assert (m.same, m.different, m.unchecked) == (9, 18, 18)       # E's two sightings against the other nine, never compared
    assert m.purity == pytest.approx(9 / 27) and m.completeness == 1.0 and m.impure == 1
    assert purity.impure_members(th, owners(A + B + C))[0] == {th.thing(A[0]): 6, th.thing(C[0]): 3}


def test_a_dropped_sighting_counts_against_completeness_and_not_purity():
    th = purity.things(PAIRS)
    owner = owners(A + B, C, E)
    del owner[B[0]]
    m = purity.measure(th, owner)
    assert m.dropped == 1 and m.purity == 1.0 and m.same == 6 and m.same_total == 9 and m.completeness == pytest.approx(6 / 9)


def test_the_measure_of_an_empty_map_is_vacuous():
    m = purity.measure(purity.things([]), {})
    assert (m.purity, m.completeness, m.objects, m.things) == (1.0, 1.0, 0, 0)


# -- the split ------------------------------------------------------------------------------------------------------
def sight(x, y, kf, label="box"):
    return merge.Sighting(label, x, y, 0.15, 0.3, 0.3, 0.2, 0.0, kf, 1_000 + kf)


def two_boxes_in_one_object(**kw):
    """Two boxes 1.5 m apart, seen in keyframes 1 to 4, then folded into one object by hand: an object that holds
    two sightings of keyframe 1 (what a chain of consolidation merges could produce)."""
    s = merge.Store("m", **kw)
    s.add_keyframe([sight(0.0, 0.0, 1), sight(1.5, 0.0, 1)], 1, 1)
    s.add_keyframe([sight(0.02, 0.0, 2)], 2, 2)
    s.add_keyframe([sight(1.48, 0.0, 3)], 3, 3)
    s.add_keyframe([sight(0.0, 0.03, 4)], 4, 4)
    assert sorted(len(t.refs) for t in s.tracks.values()) == [2, 3]
    s._absorb(s.tracks[1], s.tracks[2])
    assert list(s.tracks) == [1] and len(s.tracks[1].refs) == 5
    return s


def test_an_object_with_two_sightings_of_one_keyframe_is_split_by_the_keyframes_own_groups():
    s = two_boxes_in_one_object()
    (old, ids), = s.split_contradicted()
    assert old == 1 and ids == [1, 3]            # the larger group keeps the id; the other is new (2 was retired: ids are never reused)
    assert {frozenset(t.refs) for t in s.tracks.values()} == {frozenset({(1, 0), (2, 0), (4, 0)}), frozenset({(1, 1), (3, 0)})}
    assert s.tracks[1].hits == 3 and s.tracks[3].hits == 2 and s._owner[(3, 0)] == 3 and s._owner[(4, 0)] == 1
    assert abs(s.tracks[3].x_m - 1.5) < 0.1 and abs(s.tracks[1].x_m) < 0.1
    assert s._next == 4 and s.stats["tracks_split"] == 1
    assert s.split_contradicted() == []          # nothing left to split (and no second event)
    (ev,) = s.drain_splits()
    assert ev["reason"] == "same_keyframe" and ev["keyframes"] == [1] and ev["from"] == 1 and ev["ids"] == [1, 3]
    assert s.drain_splits() == []


def test_a_split_is_remembered_so_the_next_pass_does_not_merge_the_two_again():
    # merge_p 0 and no keyframe veto: every compatible pair near enough would merge; only the constraint stops this one
    s = two_boxes_in_one_object(coseen_veto=0, merge_p=0.0)
    s.split_contradicted()
    assert len(s.auto_cannot) == 1 and s.cannot == s.auto_cannot
    assert s.consolidate() == [] and len(s.tracks) == 2
    fresh = merge.Store("m", coseen_veto=0, merge_p=0.0, auto_split=False)
    for kf, xs in ((1, [0.0, 1.5]), (2, [0.02]), (3, [1.48]), (4, [0.0])):
        fresh.add_keyframe([sight(x, 0.0, kf) for x in xs], kf, kf)
    assert len(fresh.consolidate()) == 1         # without the constraint the same pair does merge: it is the constraint
    again = merge.Store("m", coseen_veto=0, merge_p=0.0, auto_split=False)
    again.set_constraints([], [], s.auto_cannot)
    for kf, xs in ((1, [0.0, 1.5]), (2, [0.02]), (3, [1.48]), (4, [0.0])):
        again.add_keyframe([sight(x, 0.0, kf) for x in xs], kf, kf)
    assert again.consolidate() == [] and len(again.tracks) == 2


def test_the_keyframe_veto_keeps_co_seen_objects_apart_without_a_split():
    s = merge.Store("m", merge_p=0.0)            # veto of 1 (the default): objects named together are two things
    for kf, xs in ((1, [0.0, 1.5]), (2, [0.02]), (3, [1.48])):
        s.add_keyframe([sight(x, 0.0, kf) for x in xs], kf, kf)
    assert s.consolidate() == [] and len(s.tracks) == 2 and s.stats["tracks_split"] == 0


def test_an_operators_combine_outranks_the_split_and_a_split_never_cuts_a_combine():
    s = two_boxes_in_one_object()
    s.must = [frozenset(s.tracks[1].refs)]       # the operator said: all of these are one object
    assert s.split_contradicted() == [] and len(s.tracks) == 1
    # and a combine of two objects a split separated is allowed (an operator's combine is not blocked by the store's split)
    s2 = two_boxes_in_one_object()
    s2.split_contradicted()
    a, b = s2.tracks[1], s2.tracks[3]
    assert s2._blocked(a.refs, b.refs) and not s2._blocked(a.refs, b.refs, operator_only=True)
    log = splits.SplitLog()
    for e in s2.drain_splits():
        log.record(e)
    assert len(log.cannot()) == 1 and log.cannot([frozenset(a.refs | b.refs)]) == []


def test_a_split_does_not_cut_what_an_operator_joined_when_a_keyframe_names_it_with_a_third():
    s = merge.Store("m")
    s.add_keyframe([sight(0.0, 0.0, 1), sight(1.5, 0.0, 1), sight(3.0, 0.0, 1)], 1, 1)
    s.add_keyframe([sight(1.48, 0.0, 2)], 2, 2)
    for other in (2, 3):
        s._absorb(s.tracks[1], s.tracks[other])
    s.must = [frozenset({(1, 0), (1, 1)})]       # the operator: the first two are one thing (of the third he said nothing)
    s.split_contradicted()
    assert {frozenset(t.refs) for t in s.tracks.values()} == {frozenset({(1, 0), (1, 1), (2, 0)}), frozenset({(1, 2)})}


def test_a_sighting_an_operator_placed_goes_before_another_of_its_keyframe():
    s = merge.Store("m")
    s.must = [frozenset({(1, 0), (2, 1)})]
    s.add_keyframe([sight(0.0, 0.0, 1)], 1, 1)
    s.add_keyframe([sight(0.01, 0.0, 2), sight(0.4, 0.0, 2)], 2, 2)          # the first is nearer to what is there
    assert {frozenset(t.refs) for t in s.tracks.values()} == {frozenset({(1, 0), (2, 1)}), frozenset({(2, 0)})}
    assert s.split_contradicted() == []


def test_operators_sets_that_share_a_sighting_are_one_unless_he_separated_them():
    a, b, c, d = ((i, 0) for i in range(4))
    ab, bc, d_ = frozenset({a, b}), frozenset({b, c}), frozenset({d})
    assert splits.join_sets([ab, d_, bc]) == [d_, ab | bc]
    assert splits.join_sets([ab, bc], [(frozenset({a}), frozenset({c}))]) == [ab, bc]


def test_a_split_into_three_is_undone_when_no_two_of_its_parts_are_kept_apart():
    log = splits.SplitLog()
    g = [(1, 0)], [(1, 1)], [(1, 2)]
    log.record({"reason": "same_keyframe", "keyframes": [1], "from": 1, "ids": [1, 2, 3], "groups": g})
    last_two = frozenset({(1, 1), (1, 2)})
    assert not log.to_pb([last_two], {})[0].undone and len(log.cannot([last_two])) == 2
    assert log.to_pb([last_two | {(1, 0)}], {})[0].undone


def test_the_split_log_is_a_file_beside_the_edits_and_survives_a_restart(tmp_path):
    s = two_boxes_in_one_object()
    s.split_contradicted()
    log = splits.SplitLog(tmp_path)
    for e in s.drain_splits():
        log.record(e)
    again = splits.SplitLog(tmp_path)
    assert again.cannot() == log.cannot() == s.auto_cannot
    assert (tmp_path / "splits.jsonl").read_text().count("\n") == 1
    a, b = again.parts(1, [])
    assert a | b == frozenset({(1, 0), (2, 0), (4, 0), (1, 1), (3, 0)}) and again.parts(9, []) == []
    assert again.parts(1, [a | b]) == [] == again.cannot([a | b])      # outranked by a combine or an undo: not in force
    (on,), (off,) = again.to_pb([], s._owner), again.to_pb([a | b], {r: 1 for r in a | b})
    assert (on.split_id, list(on.object_ids), list(on.keyframe_ids), on.undone) == (1, [1, 3], [1], False)
    assert (list(off.object_ids), off.undone) == ([1], True)
    next_log = splits.SplitLog(tmp_path)
    next_log.record({"reason": "same_keyframe", "keyframes": [], "from": 1, "ids": [1, 2], "groups": [[(1, 0)], [(2, 0)]]})
    assert [r["split_id"] for r in next_log.splits] == [1, 2]
