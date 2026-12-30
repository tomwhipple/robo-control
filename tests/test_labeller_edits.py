"""The operator's combine, separate and undo (robo/labeller/edits.py, Labeller._handle_edit), the keyframe backlog's order,
the bound on the history directory, and the new messages on the wire (robo-control#99)."""
import base64
import dataclasses
import json
import os

import pytest

import robo_v1_pb2 as pb
from robo import bus as robo_bus
from robo.labeller import edits as edits_mod
from robo.labeller import fixture, history, merge
from robo.labeller.service import Labeller, Settings

MAP = fixture.HELD_OUT
K = pb.ObjectEditKind


class FakeBus:
    def __init__(self):
        self.published = []

    def publish(self, key, msg):
        self.published.append((key, msg))

    def subscribe(self, *a, **k):
        pass

    def of(self, topic):
        return [m for k, m in self.published if k.endswith(topic)]


def labeller_with_map(tmp_path, n_kf=70):
    """A Labeller (not started) whose store, history and edit log hold the first keyframes of the held-out fixture map."""
    fm = fixture.load(MAP)
    lab = Labeller(FakeBus(), Settings(state_dir=tmp_path, snapshot_period_s=3600))
    rb = lab._robot("rover")
    rb.store = merge.Store(MAP)
    rb.history = history.History(tmp_path, MAP)
    rb.edits = edits_mod.EditLog(rb.history.dir)
    for kf in fm.kfs[:n_kf]:
        rb.store.note_pose(kf["id"], kf["x"], kf["y"])
        rb.history.pose(kf["id"], kf["x"], kf["y"])
        ss = fm.sightings.get(kf["id"])
        if ss is None:
            continue
        rb.store.add_keyframe([dataclasses.replace(s) for s in ss], kf["t_ns"], kf["id"], fm.visible(kf["id"]))
        m = pb.Keyframe()
        m.ParseFromString(base64.b64decode(kf["pb"]))
        rb.history.record(m, fm.camera, ss, kf["t_ns"], fm._occ[kf["occ"]], kf.get("length", False), "{}", "stub")
    rb.store.consolidate()
    return lab, rb


def edit(kind, ids=(), kfs=(), undo=0, id_=1, sender="console test"):
    return pb.ObjectEdit(map_id=MAP, sender=sender, edit_id=id_, kind=kind, object_ids=list(ids), keyframe_ids=list(kfs),
                         undo_edit_id=undo)


def last_ack(lab):
    return lab.bus.of("object_edit_ack")[-1]


def multi(rb, n=2):
    return [t for t in sorted(rb.store.tracks.values(), key=lambda t: t.id) if len({r[0] for r in t.refs}) >= n]


def test_combine_merges_two_objects_keeps_ids_and_logs_a_verdict(tmp_path):
    lab, rb = labeller_with_map(tmp_path)
    a, b = multi(rb)[:2]
    before = set(rb.store.tracks)
    refs = a.refs | b.refs
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [b.id, a.id]))
    ack = last_ack(lab)
    assert ack.accepted and ack.detail == "combined" and list(ack.object_ids) == [a.id]
    t = rb.store.tracks[a.id]
    assert b.id not in rb.store.tracks and refs <= t.refs
    assert t.edited and b.id in t.merged_from
    # every other object keeps its id, and none was invented
    others_before = before - {a.id, b.id}
    assert others_before <= set(rb.store.tracks) | set(rb.store.retired)
    objs = lab.bus.of("map/objects")[-1].objects
    assert any(o.id == a.id and o.operator_edited and list(o.merged_from) == [b.id] for o in objs)
    v = [json.loads(line) for line in (rb.history.dir / "verdicts.jsonl").read_text().splitlines()]
    assert v[0]["verdict"] == "S" and sorted(v[0]["objects"]) == [a.id, b.id] and len(v[0]["refs"]) == len(refs)
    log = lab.bus.of("map/object_edits")[-1]
    assert [e.kind for e in log.edits] == [K.OBJECT_EDIT_COMBINE] and not log.edits[0].undone


def test_a_repeated_edit_is_answered_not_applied_twice(tmp_path):
    lab, rb = labeller_with_map(tmp_path)
    a, b = multi(rb)[:2]
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [a.id, b.id], id_=7))
    first = last_ack(lab)
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [a.id, b.id], id_=7))
    again = last_ack(lab)
    assert again.accepted and again.detail == "already applied" and list(again.object_ids) == list(first.object_ids)
    assert len(rb.edits.edits) == 1


def test_undo_gives_the_ids_back_and_the_edit_stays_in_the_log(tmp_path):
    lab, rb = labeller_with_map(tmp_path)
    a, b = multi(rb)[:2]
    ra, rb_refs = set(a.refs), set(b.refs)
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [a.id, b.id], id_=1))
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_UNDO, id_=2))
    ack = last_ack(lab)
    assert ack.accepted and ack.detail == "undone"
    assert a.id in rb.store.tracks and b.id in rb.store.tracks
    assert rb.store.tracks[b.id].refs & rb_refs and not rb.store.tracks[b.id].refs & ra
    log = lab.bus.of("map/object_edits")[-1]
    assert [(e.kind, e.undone) for e in log.edits] == [(K.OBJECT_EDIT_COMBINE, True), (K.OBJECT_EDIT_UNDO, False)]
    # an undone edit cannot be undone again
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_UNDO, undo=1, id_=3))
    assert not last_ack(lab).accepted and last_ack(lab).refusal == pb.OBJECT_EDIT_REFUSAL_UNKNOWN_EDIT


def test_separate_splits_an_object_and_it_stays_split(tmp_path):
    lab, rb = labeller_with_map(tmp_path)
    t = multi(rb, 3)[0]
    kfs = sorted({r[0] for r in t.refs})
    leave = kfs[:1]
    part = {r for r in t.refs if r[0] in leave}
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_SEPARATE, [t.id], leave, id_=1))
    ack = last_ack(lab)
    assert ack.accepted and ack.detail == "separated" and len(ack.object_ids) == 2
    owners = {rb.store._owner[r] for r in part}
    rest = rb.store._owner[next(iter(t.refs - part))]       # (the larger of the two keeps the old id: which one that is depends on what each takes)
    assert len(owners) == 1 and owners != {rest}, "the part and the rest are two objects (the veto and the rebuild may hand the old id to either)"
    assert {rest} | owners <= set(rb.store.tracks) and not rb.store.tracks[rest].refs & part
    v = [json.loads(line) for line in (rb.history.dir / "verdicts.jsonl").read_text().splitlines()]
    assert v[-1]["verdict"] == "D"
    # a later consolidation does not put them together again
    rb.store.consolidate()
    assert rb.store._owner[next(iter(part))] != rb.store._owner[next(iter(t.refs - part))]
    # and a combine of the two is refused while the separate is in force
    a, b = rb.store._owner[next(iter(part))], rest
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [a, b], id_=2))
    assert not last_ack(lab).accepted and "separated" in last_ack(lab).detail


def test_refusals(tmp_path):
    lab, rb = labeller_with_map(tmp_path, 30)
    a = multi(rb)[0]
    cases = [
        (edit(K.OBJECT_EDIT_COMBINE, [a.id], id_=1), pb.OBJECT_EDIT_REFUSAL_BAD_REQUEST),
        (edit(K.OBJECT_EDIT_COMBINE, [a.id, 99999], id_=2), pb.OBJECT_EDIT_REFUSAL_UNKNOWN_OBJECT),
        (edit(K.OBJECT_EDIT_SEPARATE, [a.id], [], id_=3), pb.OBJECT_EDIT_REFUSAL_BAD_REQUEST),
        (edit(K.OBJECT_EDIT_SEPARATE, [a.id], sorted({r[0] for r in a.refs}), id_=4), pb.OBJECT_EDIT_REFUSAL_BAD_REQUEST),
        (edit(K.OBJECT_EDIT_SEPARATE, [a.id], [99999], id_=5), pb.OBJECT_EDIT_REFUSAL_BAD_REQUEST),
        (edit(K.OBJECT_EDIT_UNDO, id_=6), pb.OBJECT_EDIT_REFUSAL_UNKNOWN_EDIT),
        (edit(K.OBJECT_EDIT_UNSPECIFIED, id_=7), pb.OBJECT_EDIT_REFUSAL_BAD_REQUEST),
    ]
    for msg, code in cases:
        lab._handle_edit("rover", msg)
        ack = last_ack(lab)
        assert not ack.accepted and ack.refusal == code and ack.edit_id == msg.edit_id, (msg, ack)
    other = edit(K.OBJECT_EDIT_COMBINE, [a.id, a.id + 1])
    other.map_id = "some-other-map"
    lab._handle_edit("rover", other)
    assert last_ack(lab).refusal == pb.OBJECT_EDIT_REFUSAL_OTHER_MAP
    assert not rb.edits.edits and not (rb.history.dir / "edits.jsonl").exists()


def test_edits_survive_a_restart(tmp_path):
    lab, rb = labeller_with_map(tmp_path)
    a, b = multi(rb)[:2]
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [a.id, b.id]))
    refs = set(rb.store.tracks[a.id].refs)
    # a new service on the same state directory: the map's first keyframe brings the store back with the edit in force
    lab2 = Labeller(FakeBus(), Settings(state_dir=tmp_path, snapshot_period_s=3600))
    rb2 = lab2._robot("rover")
    with lab2._lock:
        lab2._store_of(rb2, MAP)
    t = rb2.store.tracks[a.id]
    assert refs <= t.refs and t.edited                 # (the numbers of the others are the replay's own)
    assert len(rb2.edits.edits) == 1


def test_no_history_means_no_edits():
    lab = Labeller(FakeBus(), Settings(snapshot_period_s=3600))
    rb = lab._robot("rover")
    rb.store = merge.Store(MAP)
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [1, 2]))
    assert not last_ack(lab).accepted and "history" in last_ack(lab).detail


# --- the labeller's own splits, and their undo --------------------------------------------------------------------
def labeller_with_split(tmp_path):
    """A Labeller that has just split an object by itself: two boxes 1.5 m apart, both named in keyframe 1, in one object (what
    a chain of merges can make), cut by the pass. The history on disk is that of the sightings and the split."""
    lab = Labeller(FakeBus(), Settings(state_dir=tmp_path, snapshot_period_s=3600))
    rb = lab._robot("rover")
    with lab._lock:
        lab._store_of(rb, "m")
    cam = fixture.load(MAP).camera
    for k, xs in ((1, [0.0, 1.5]), (2, [0.02]), (3, [1.48]), (4, [0.0])):
        ss = [merge.Sighting("box", x, 0.0, 0.15, 0.3, 0.3, 0.2, 0.0, k, 1000 + k) for x in xs]
        rb.store.add_keyframe([dataclasses.replace(s) for s in ss], 1000 + k, k)
        rb.history.record(pb.Keyframe(map_id="m", id=k), cam, ss, 1000 + k, None, True, "{}", "stub")
    rb.store._absorb(rb.store.tracks[1], rb.store.tracks[2])
    assert list(rb.store.tracks) == [1]
    lab.consolidate()
    assert sorted(rb.store.tracks) == [1, 3]
    return lab, rb


def undo_split(split_id, id_):
    return pb.ObjectEdit(map_id="m", sender="console test", edit_id=id_, kind=K.OBJECT_EDIT_UNDO_SPLIT, undo_split_id=split_id)


def undo(edit_id, id_):
    return pb.ObjectEdit(map_id="m", sender="console test", edit_id=id_, kind=K.OBJECT_EDIT_UNDO, undo_edit_id=edit_id)


def restarted(tmp_path, map_id="m"):
    """A new service on the same state directory."""
    lab = Labeller(FakeBus(), Settings(state_dir=tmp_path, snapshot_period_s=3600))
    rb = lab._robot("rover")
    with lab._lock:
        lab._store_of(rb, map_id)
    return lab, rb


def test_an_automatic_split_is_published_as_it_is_made(tmp_path):
    lab, rb = labeller_with_split(tmp_path)
    (s,) = lab.bus.of("map/object_edits")[-1].splits
    assert (s.split_id, list(s.object_ids), list(s.keyframe_ids), s.undone) == (1, [1, 3], [1], False) and s.time_ns


def test_the_undo_of_an_automatic_split_makes_one_object_that_no_later_pass_splits(tmp_path):
    lab, rb = labeller_with_split(tmp_path)
    lab._handle_edit("rover", undo_split(1, 10))
    ack = last_ack(lab)
    assert ack.accepted and ack.detail == "the split is undone" and list(ack.object_ids) == [1]
    (o,) = lab.bus.of("map/objects")[-1].objects
    assert o.id == 1 and o.operator_edited and list(o.merged_from) == [3]
    log = lab.bus.of("map/object_edits")[-1]
    assert [(s.split_id, s.undone, list(s.object_ids)) for s in log.splits] == [(1, True, [1])]
    (e,) = log.edits
    assert (e.kind, e.undo_split_id, list(e.object_ids), e.undone) == (K.OBJECT_EDIT_UNDO_SPLIT, 1, [1, 3], False)
    v = json.loads((rb.history.dir / "verdicts.jsonl").read_text())
    assert v["verdict"] == "S" and len(v["refs"]) == 5                       # an operator said: one thing
    # neither the next pass, nor one that looks at every object again, nor a restart from the files splits it
    lab.consolidate()
    rb.store._split_checked.clear()
    lab.consolidate()
    assert list(rb.store.tracks) == [1]
    lab2, rb2 = restarted(tmp_path)
    assert list(rb2.store.tracks) == [1] and len(rb2.store.tracks[1].refs) == 5 and rb2.store.tracks[1].edited
    rb2.store._split_checked.clear()
    lab2.consolidate()
    assert list(rb2.store.tracks) == [1] and len(rb2.splits.splits) == 1


def test_an_undone_undo_brings_the_split_back_also_after_a_restart(tmp_path):
    lab, _ = labeller_with_split(tmp_path)
    lab._handle_edit("rover", undo_split(1, 10))
    lab, rb = restarted(tmp_path)
    lab._handle_edit("rover", undo(0, 11))                                    # the newest edit in force: the undo of the split
    assert last_ack(lab).accepted and sorted(rb.store.tracks) == [1, 3]       # with the ids they had
    log = lab.bus.of("map/object_edits")[-1]
    assert [e.undone for e in log.edits] == [True, False] and not log.splits[0].undone
    lab.consolidate()
    _, rb2 = restarted(tmp_path)
    assert sorted(len(t.refs) for t in rb.store.tracks.values()) == sorted(len(t.refs) for t in rb2.store.tracks.values()) == [2, 3]


def test_the_undo_of_a_split_is_refused_when_there_is_nothing_to_undo(tmp_path):
    lab, rb = labeller_with_split(tmp_path)

    def refused(msg, code, words):
        n = len(rb.edits.edits)
        lab._handle_edit("rover", msg)
        ack = last_ack(lab)
        assert not ack.accepted and ack.refusal == code and words in ack.detail, ack
        assert len(rb.edits.edits) == n
    unknown = pb.OBJECT_EDIT_REFUSAL_UNKNOWN_EDIT
    refused(undo_split(0, 20), unknown, "no such automatic split")            # none named: never 'the newest'
    refused(undo_split(7, 21), unknown, "no such automatic split")
    lab._handle_edit("rover", undo_split(1, 22))
    refused(undo_split(1, 23), unknown, "no such automatic split")            # already undone
    lab._handle_edit("rover", undo(22, 24))
    combine = pb.ObjectEdit(map_id="m", sender="console test", edit_id=25, kind=K.OBJECT_EDIT_COMBINE, object_ids=[1, 3])
    lab._handle_edit("rover", combine)
    assert last_ack(lab).accepted
    refused(undo_split(1, 26), unknown, "no such automatic split")            # a combine has taken it back already


def test_the_undo_of_a_split_does_not_undo_an_operators_separate(tmp_path):
    lab, rb = labeller_with_split(tmp_path)
    sep = pb.ObjectEdit(map_id="m", sender="console test", edit_id=10, kind=K.OBJECT_EDIT_SEPARATE, object_ids=[3], keyframe_ids=[3])
    lab._handle_edit("rover", sep)                                            # one of the two parts is itself two things
    assert last_ack(lab).accepted and len(rb.store.tracks) == 3
    lab._handle_edit("rover", undo_split(1, 11))
    assert last_ack(lab).accepted and len(rb.store.tracks) == 2
    assert rb.store._owner[(1, 1)] != rb.store._owner[(3, 0)]                 # still apart: the split's undo joined one of them only


def see(rb, k, xs, label="box"):
    """Keyframe `k` names things at these places: into the store and the history, as the labeller does."""
    ss = [merge.Sighting(label, x, 0.0, 0.15, 0.3, 0.3, 0.2, 0.0, k, 1000 + k) for x in xs]
    rb.store.add_keyframe([dataclasses.replace(s) for s in ss], 1000 + k, k)
    rb.history.record(pb.Keyframe(map_id="m", id=k), fixture.load(MAP).camera, ss, 1000 + k, None, True, "{}", "stub")


def combine(ids, id_):
    return pb.ObjectEdit(map_id="m", sender="console test", edit_id=id_, kind=K.OBJECT_EDIT_COMBINE, object_ids=ids)


def objects(rb):
    return {t.id: sorted(t.refs) for t in rb.store.tracks.values()}


WHOLE = [(1, 0), (1, 1), (2, 0), (3, 0), (4, 0)]       # the sightings of labeller_with_split's one object


@pytest.mark.parametrize("join", [undo_split(1, 10), combine([1, 3], 10)], ids=["undo of the split", "combine"])
def test_what_an_operator_made_one_stays_one_when_later_keyframes_name_both_parts(tmp_path, join):
    lab, rb = labeller_with_split(tmp_path)
    lab._handle_edit("rover", join)
    for k in (10, 11):
        see(rb, k, [0.0, 1.5])
    see(rb, 12, [5.0], "chair")
    see(rb, 13, [7.0], "lamp")

    def holds(lab, rb):
        lab.consolidate()
        lab._publish_edits("rover")
        (s,) = lab.bus.of("map/object_edits")[-1].splits                      # the old split, undone; and no new one
        assert s.undone and len({rb.store._owner[r] for r in WHOLE}) == 1, objects(rb)
    holds(lab, rb)
    holds(*restarted(tmp_path))
    chair, lamp = rb.store._owner[(12, 0)], rb.store._owner[(13, 0)]
    lab._handle_edit("rover", combine([chair, lamp], 11))                     # an edit elsewhere: the store is built again
    assert last_ack(lab).accepted
    holds(lab, rb)
    holds(*restarted(tmp_path))


def test_the_undo_of_a_split_joins_its_parts_and_not_what_their_objects_took_since(tmp_path):
    lab, rb = labeller_with_split(tmp_path)
    for k in (20, 21):
        see(rb, k, [3.0], "lamp")
    rb.store._absorb(rb.store.tracks[3], rb.store.tracks[rb.store._owner[(20, 0)]])
    lab._handle_edit("rover", undo_split(1, 10))
    assert last_ack(lab).accepted and objects(rb)[1] == WHOLE
    assert rb.store._owner[(20, 0)] == rb.store._owner[(21, 0)] != 1
    (e,) = rb.edits.edits
    v = json.loads((rb.history.dir / "verdicts.jsonl").read_text())
    assert e.must == [WHOLE] and v["refs"] == [list(r) for r in WHOLE]        # the ground truth gets no more than the parts


def test_the_undo_of_a_split_takes_the_piece_that_holds_most_of_a_part(tmp_path):
    lab, rb = labeller_with_split(tmp_path)
    see(rb, 20, [3.0], "lamp")
    # the second part is in two objects by now: one of its sightings in the older object 1, two in the lamp's; and an
    # operator's separate runs between the two pieces
    log, own = rb.splits, rb.store._owner
    log.splits[0]["b"].append([20, 0])
    lamp = rb.store.tracks[own[(20, 0)]]
    three = rb.store.tracks.pop(3)
    rb.store.tracks[1].refs |= {(3, 0)}
    lamp.refs |= {(1, 1)}
    own[(3, 0)], own[(1, 1)] = 1, lamp.id
    assert three.refs == {(1, 1), (3, 0)} and lamp.id > 1
    rb.edits.edits.append(edits_mod.Edit("console test", 9, K.OBJECT_EDIT_SEPARATE, cannot=[([(3, 0)], [(1, 1), (20, 0)])]))
    (s,) = log.to_pb([], own)
    assert list(s.object_ids) == [1, lamp.id]
    e = rb.edits.plan(rb.store, undo_split(1, 10), log)
    assert e.object_ids == [1, lamp.id] and e.must == [[(1, 0), (1, 1), (2, 0), (4, 0), (20, 0)]]


def test_the_undo_of_a_split_takes_back_a_sighting_of_a_part_that_went_elsewhere(tmp_path):
    lab, rb = labeller_with_split(tmp_path)
    see(rb, 20, [3.0], "lamp")
    lamp = rb.store.tracks[rb.store._owner[(20, 0)]]
    first = rb.store.tracks[1]
    for t, refs in ((first, first.refs - {(4, 0)}), (lamp, lamp.refs | {(4, 0)})):       # no edit and no split said so
        t.refs = refs
    rb.store._owner[(4, 0)] = lamp.id
    lab._handle_edit("rover", undo_split(1, 10))
    assert objects(rb)[1] == WHOLE and list(rb.edits.edits[0].object_ids) == [1, 3]


def test_the_undo_of_a_split_whose_parts_are_one_object_already_is_refused(tmp_path):
    lab, rb = labeller_with_split(tmp_path)
    rb.store._absorb(rb.store.tracks[1], rb.store.tracks[3])
    lab._handle_edit("rover", undo_split(1, 10))
    ack = last_ack(lab)
    assert ack.refusal == pb.OBJECT_EDIT_REFUSAL_BAD_REQUEST and "not two objects" in ack.detail and not rb.edits.edits


def test_the_split_an_edit_took_back_is_named_in_the_log_after_a_restart(tmp_path):
    lab, rb = labeller_with_split(tmp_path)
    lab._handle_edit("rover", undo_split(1, 10))
    lab2, rb2 = restarted(tmp_path)
    lab2._publish_edits("rover")
    (e,) = lab2.bus.of("map/object_edits")[-1].edits
    assert (e.kind, e.undo_split_id, list(e.object_ids)) == (K.OBJECT_EDIT_UNDO_SPLIT, 1, [1, 3])
    assert rb2.edits.edits[0].was == rb.edits.edits[0].was == [(3, [(1, 1), (3, 0)])]


def feed(lab, rb, fm, kfs):
    for kf in kfs:
        rb.store.note_pose(kf["id"], kf["x"], kf["y"])
        rb.history.pose(kf["id"], kf["x"], kf["y"])
        ss = fm.sightings.get(kf["id"])
        if ss is not None:
            rb.store.add_keyframe([dataclasses.replace(s) for s in ss], kf["t_ns"], kf["id"], fm.visible(kf["id"]))
            m = pb.Keyframe()
            m.ParseFromString(base64.b64decode(kf["pb"]))
            rb.history.record(m, fm.camera, ss, kf["t_ns"], fm._occ[kf["occ"]], kf.get("length", False), "{}", "stub")


def test_the_undo_of_a_split_holds_on_a_recorded_map_and_its_undo_restores_the_objects(tmp_path, monkeypatch):
    """The splits are real ones: the run's first keyframes with the same-keyframe veto off, so that the passes merge things
    named together and then have to cut them."""
    fm = fixture.load(MAP)

    def opened():
        lab = Labeller(FakeBus(), Settings(state_dir=tmp_path, snapshot_period_s=3600))
        rb = lab._robot("rover")
        with lab._lock:
            lab._store_of(rb, MAP)
        return lab, rb

    def settle(lab, rb):
        while lab.consolidate() or rb.store.last_pass["deferred"]:
            pass

    def send(lab, **kw):
        lab._handle_edit("rover", pb.ObjectEdit(map_id=MAP, sender="console test", **kw))
        return last_ack(lab)
    lab, rb = opened()
    monkeypatch.setattr(merge, "COSEEN_VETO", 0)
    rb.store.coseen_veto = 0
    feed(lab, rb, fm, fm.kfs[:60])
    lab.consolidate()
    monkeypatch.undo()
    lab, rb = opened()
    settle(lab, rb)
    made = [s.split_id for s in rb.splits.to_pb([], rb.store._owner)]
    assert made
    before = objects(rb)
    sid = made[0]
    parts = set().union(*rb.splits.parts(sid, []))
    assert send(lab, edit_id=1, kind=K.OBJECT_EDIT_UNDO_SPLIT, undo_split_id=sid).accepted
    assert set(rb.edits.edits[0].must[0]) <= parts
    joined = objects(rb)
    lab, rb = opened()                                                # a restart between the undo of the split and its undo
    assert objects(rb) == joined
    assert send(lab, edit_id=2, kind=K.OBJECT_EDIT_UNDO).accepted
    assert objects(rb) == before                                              # the same objects, with the same ids
    assert send(lab, edit_id=3, kind=K.OBJECT_EDIT_UNDO_SPLIT, undo_split_id=sid).accepted
    (whole,) = rb.edits.edits[-1].must
    feed(lab, rb, fm, fm.kfs[60:90])                                          # the run goes on
    for lab, rb in ((lab, rb), opened()):
        settle(lab, rb)
        assert len({rb.store._owner[r] for r in whole}) == 1
        assert [s.split_id for s in rb.splits.to_pb([], rb.store._owner)] == made, "a new split"


# --- the ids a restart keeps (ids.json) -------------------------------------------------------------------------
def separated_map(tmp_path):
    """The held-out map's first keyframes with one object cut in two by the operator: the new part takes a new id, which a
    replay (that numbers objects as their first sightings come) gives to another object."""
    lab, rb = labeller_with_map(tmp_path)
    t = multi(rb, 3)[0]
    first = sorted({r[0] for r in t.refs})[:1]
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_SEPARATE, [t.id], first, id_=1))
    assert last_ack(lab).accepted
    return lab, rb


def test_a_restart_gives_the_objects_the_ids_they_were_published_with(tmp_path):
    lab, rb = separated_map(tmp_path)
    before = objects(rb)
    assert (rb.history.dir / "ids.json").exists()
    lab2, rb2 = restarted(tmp_path, MAP)
    assert objects(rb2) == before
    assert rb2.store.retired == rb.store.retired
    lab2.consolidate()
    assert objects(rb2) == before
    # a replay alone numbers them otherwise (the case the test is about)
    (rb.history.dir / "ids.json").unlink()
    assert objects(restarted(tmp_path, MAP)[1]) != before


def test_an_undo_after_a_restart_gives_the_objects_the_ids_they_had(tmp_path):
    """The edit log keeps ids (`Edit.was`) that the undo gives back: they are those of the numbering the restart restores."""
    lab, rb = labeller_with_map(tmp_path)
    t = multi(rb, 3)[0]
    first = sorted({r[0] for r in t.refs})[:1]
    start = objects(rb)
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_SEPARATE, [t.id], first, id_=1))
    assert last_ack(lab).accepted
    cut = objects(rb)
    lab2, rb2 = restarted(tmp_path, MAP)
    assert objects(rb2) == cut != start
    lab2._handle_edit("rover", edit(K.OBJECT_EDIT_UNDO, id_=2))
    assert last_ack(lab2).accepted
    assert objects(rb2) == start


def test_a_missing_or_damaged_ids_file_restores_as_a_replay_does(tmp_path):
    lab, rb = separated_map(tmp_path)
    path = rb.history.dir / "ids.json"
    good = path.read_text()
    (rb.history.dir / "ids.json").unlink()
    plain = objects(restarted(tmp_path, MAP)[1])
    assert plain
    for damaged in (good[: len(good) // 2], "", "[]", '{"next": 3}', '{"next": "x", "objects": {}, "retired": {}}',
                    '{"next": 3, "objects": {"1": [[1]]}, "retired": {}}',
                    '{"next": 3, "objects": {"a": [[1, 0]]}, "retired": {}}'):
        path.write_text(damaged)
        lab2, rb2 = restarted(tmp_path, MAP)
        assert objects(rb2) == plain, damaged
        assert rb2.history.read_ids() is not None             # and the numbering is kept from then on


def test_a_new_object_after_a_restart_never_takes_an_id_that_was_used(tmp_path):
    lab, rb = labeller_with_split(tmp_path)
    lab._handle_edit("rover", undo_split(1, 10))                               # object 3 is retired into 1
    used = set(rb.store.tracks) | set(rb.store.retired)
    assert used == {1, 2, 3} and rb.store.retired == {2: 1, 3: 1}
    lab2, rb2 = restarted(tmp_path)
    assert rb2.store.retired == {2: 1, 3: 1}
    see(rb2, 5, [9.0])                                                         # nothing near it: a new object
    (new,) = set(rb2.store.tracks) - {1}
    assert new not in used and new > max(used)


def test_ids_are_kept_when_a_keyframe_is_labelled_and_when_a_pass_changes_them(tmp_path):
    lab, rb = labeller_with_split(tmp_path)
    assert rb.history.read_ids() == (4, rb.store._owner, {2: 1})
    path = rb.history.dir / "ids.json"
    stamp = path.stat().st_mtime_ns
    lab.consolidate()                                                          # nothing changed: nothing written
    assert path.stat().st_mtime_ns == stamp and not (rb.history.dir / "ids.json.tmp").exists()


def test_a_second_map_that_begins_like_the_first_keeps_its_own_ids(tmp_path):
    lab = Labeller(FakeBus(), Settings(state_dir=tmp_path, snapshot_period_s=3600))
    rb = lab._robot("rover")
    for map_id in ("m1", "m2"):
        with lab._lock:
            lab._store_of(rb, map_id)
        see(rb, 1, [0.0])                                                      # the same keyframe id and sighting on both
        rb.save_ids()
        assert rb.history.map_id == map_id and rb.history.read_ids() == (2, {(1, 0): 1}, {})


def test_a_failing_write_of_the_ids_stops_neither_an_edit_nor_a_keyframe(tmp_path, monkeypatch, capsys):
    lab, rb = separated_map(tmp_path)

    def full(*a, **k):
        raise OSError(28, "No space left on device")
    monkeypatch.setattr(history.History, "write_ids", full)
    a, b = multi(rb)[:2]
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [a.id, b.id], id_=2))
    assert last_ack(lab).accepted and len(rb.edits.edits) == 2
    see(rb, 999, [9.0])
    rb.save_ids()                                                              # (what `label` calls after a keyframe)
    lab.consolidate()
    assert rb._ids_failing and capsys.readouterr().err.count("ids not kept") == 1       # said once
    monkeypatch.undo()
    rb.save_ids()                                                              # the disk has room again: it catches up
    assert not rb._ids_failing and rb.history.read_ids()[1] == rb.store._owner


def test_a_keyframe_keeps_its_ids_and_a_full_disk_does_not_stop_the_labelling(tmp_path, monkeypatch):
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    from robo.labeller import ollama

    class Model:
        model, host, num_ctx = "stub", "none", 8192

        def ask(self, jpeg, w, h):
            return ollama.Answer('{"objects": [{"label": "box", "box": [400, 500, 600, 800]}]}', "stop", 1.0, 10, 10, 0.0)

        def unload(self):
            pass
    jpeg = cv2.imencode(".jpg", np.full((486, 648, 3), 120, np.uint8))[1].tobytes()
    lab = Labeller(FakeBus(), Settings(state_dir=tmp_path, snapshot_period_s=3600), model=Model(), fetch=lambda url: jpeg)
    cam = pb.CameraModel(name="mast", width=648, height=486, fx=632, fy=632, cx=324, cy=243, mount_x_m=0.08, mount_height_m=0.165)

    def keyframe(i):
        return pb.Keyframe(map_id="m", id=i, station_id=i, pose=pb.Pose2D(x_m=float(i), y_m=0.0), capture_ns=10**9 + i,
                           camera=cam, image_url="x", map_revision=1)
    (o,) = lab.label("rover", keyframe(1))                       # (the ids are kept inside `label`, before its caller publishes)
    rb = lab._robot("rover")
    assert rb.history.read_ids()[1] == {r: o.id for r in rb.store._owner}
    monkeypatch.setattr(history.History, "write_ids", lambda *a: (_ for _ in ()).throw(OSError(28, "No space left on device")))
    assert lab.label("rover", keyframe(2)) and len(rb.store.tracks) == 2 and lab._counts["labelled"] == 2
    assert rb.history.labelled == {1, 2}                       # the keyframe is in the history, the ids are not (yet) in ids.json
    monkeypatch.undo()
    lab.label("rover", keyframe(3))
    assert rb.history.read_ids()[1] == rb.store._owner and len(rb.store._owner) == 3


# --- the backlog ------------------------------------------------------------------------------------------------
def kf(i, station, map_id="m1"):
    return pb.Keyframe(map_id=map_id, id=i, station_id=station, pose=pb.Pose2D(), capture_ns=i, image_url="http://x/%d.jpg" % i)


def order(lab):
    out = []
    with lab._lock:
        while lab._queue:
            rid, k, _ = lab._queue.pop(lab._pick())
            out.append(k.id)
            lab._stations_named.add((k.map_id, k.station_id))
            lab._named[k.map_id] += 1
    return out


def test_the_backlog_covers_the_map_first():
    lab = Labeller(FakeBus(), Settings(snapshot_period_s=3600))
    # stations 1..4, three keyframes each, told of in order
    for s in range(1, 5):
        for j in range(3):
            lab.submit("rover", kf(s * 10 + j, s))
    got = order(lab)
    assert got[0] == 40, "the newest station's first keyframe first"
    assert got[1:4] == [30, 20, 10], "then one per station not yet named, newest first"
    assert got[4:] == [11, 12, 21, 22, 31, 32, 41, 42], "then the rest, oldest first"


def test_a_view_keyframe_waits_with_the_rest_and_does_not_hide_the_newest_station():
    lab = Labeller(FakeBus(), Settings(snapshot_period_s=3600))
    for i, station in ((1, merge.VIEW_STATION), (10, 1), (11, 1), (2, merge.VIEW_STATION), (20, 2)):
        lab.submit("rover", kf(i, station))
    assert lab._newest_station == {"m1": 2}
    assert order(lab) == [20, 10, 1, 11, 2]


def test_a_keyframe_of_a_new_station_jumps_the_queue_and_an_old_map_waits():
    lab = Labeller(FakeBus(), Settings(snapshot_period_s=3600))
    lab.submit("rover", kf(1, 1, "old"))
    for j in range(3):
        lab.submit("rover", kf(10 + j, 1, "new"))
    lab.submit("rover", kf(20, 2, "new"))
    assert order(lab) == [20, 10, 11, 12, 1], "the newest station, then the map's own, the older map last"


def test_the_backlog_is_reported_and_bounded():
    lab = Labeller(FakeBus(), Settings(snapshot_period_s=3600, queue_max=5))
    for i in range(8):
        lab.submit("rover", kf(i, 1))
    b = lab.backlog("m1")
    assert b["waiting"] == 5 and b["named"] == 0 and lab.status()["counts"]["dropped_queue"] == 3
    assert lab.status()["backlog"]["waiting"] == 5
    lab._seconds = [4.0]
    assert lab.backlog()["eta_s"] == 20.0
    assert Settings().max_age_s > 1e6 and Settings().queue_max >= 200


# --- the history directory --------------------------------------------------------------------------------------
def make_map(root, name, size, mtime):
    d = root / name
    (d / "crops").mkdir(parents=True)
    (d / "keyframes.jsonl").write_bytes(b"x" * size)
    (d / "crops" / "1-0.jpg").write_bytes(b"y" * 10)
    for p in (d / "keyframes.jsonl", d / "crops" / "1-0.jpg"):
        os.utime(p, (mtime, mtime))


def test_prune_removes_the_oldest_maps_whole_and_never_the_current(tmp_path):
    for i, name in enumerate(["m1", "m2", "m3", "m4"]):
        make_map(tmp_path, name, 100, 1000 + i)
    (tmp_path / "stray.txt").write_text("not a map")
    gone = history.prune(tmp_path, keep="m4", max_maps=2, max_bytes=10 ** 9)
    assert gone == ["m1", "m2"] and sorted(p.name for p in tmp_path.iterdir()) == ["m3", "m4", "stray.txt"]
    # the current map is the oldest and still stays
    make_map(tmp_path, "m0", 100, 1)
    gone = history.prune(tmp_path, keep="m0", max_maps=1, max_bytes=10 ** 9)
    assert "m0" not in gone and (tmp_path / "m0").is_dir() and len(gone) == 2


def test_prune_by_size(tmp_path):
    for i, name in enumerate(["a", "b", "c"]):
        make_map(tmp_path, name, 1000, 1000 + i)
    gone = history.prune(tmp_path, keep="c", max_maps=10, max_bytes=2100)
    assert gone == ["a"] and (tmp_path / "b").is_dir()
    assert history.prune(tmp_path, keep="c", max_maps=10, max_bytes=2100) == []
    assert history.prune(tmp_path / "nowhere", keep="c") == []


def test_prune_does_not_follow_a_link(tmp_path):
    outside = tmp_path / "outside"
    outside.mkdir()
    (outside / "precious.txt").write_text("keep")
    root = tmp_path / "state"
    make_map(root, "old", 10, 1)
    os.symlink(outside, root / "old" / "link")
    make_map(root, "new", 10, 2000)
    assert history.prune(root, keep="new", max_maps=1) == ["old"]
    assert (outside / "precious.txt").read_text() == "keep" and not (root / "old").exists()


def test_a_new_map_prunes_the_state_directory(tmp_path):
    for i, name in enumerate(["m1", "m2", "m3"]):
        make_map(tmp_path, name, 50, 1000 + i)
    lab = Labeller(FakeBus(), Settings(state_dir=tmp_path, history_max_maps=2, snapshot_period_s=3600))
    lab.submit("rover", kf(1, 1, "m4"))
    assert sorted(p.name for p in tmp_path.iterdir()) == ["m3", "m4"]


# --- the messages -----------------------------------------------------------------------------------------------
def test_the_new_messages_have_keys_and_types():
    for topic, cls in (("map/object_edit", pb.ObjectEdit), ("map/object_edit_ack", pb.ObjectEditAck),
                       ("map/object_edits", pb.ObjectEditLog)):
        assert robo_bus.message_type(robo_bus.robot_key("rover", topic)) is cls
    assert robo_bus.map_object_edit_key("rover") == robo_bus.robot_key("rover", "map/object_edit")
    assert robo_bus.map_object_edit_ack_key("rover").endswith("map/object_edit_ack")
    assert robo_bus.map_object_edits_key("rover").endswith("map/object_edits")
    assert "map/object_edit" not in robo_bus.DROP_ON_CONGESTION and "map/object_edit_ack" not in robo_bus.DROP_ON_CONGESTION
    assert "map/object_edits" in robo_bus.DROP_ON_CONGESTION


def test_messages_round_trip_and_old_readers_still_parse_objects():
    e = edit(K.OBJECT_EDIT_SEPARATE, [4], [7, 9], id_=12345)
    assert pb.ObjectEdit.FromString(e.SerializeToString()) == e
    ack = pb.ObjectEditAck(map_id="m", sender="s", edit_id=3, accepted=False, refusal=pb.OBJECT_EDIT_REFUSAL_BUSY,
                           detail="d", revision=9, object_ids=[1, 2])
    assert pb.ObjectEditAck.FromString(ack.SerializeToString()) == ack
    log = pb.ObjectEditLog(map_id="m", edits=[pb.ObjectEditRecord(sender="s", edit_id=3, kind=K.OBJECT_EDIT_UNDO,
                                                                   undone=True, result_ids=[5])])
    assert pb.ObjectEditLog.FromString(log.SerializeToString()) == log
    log.splits.add(split_id=2, time_ns=7, object_ids=[1, 5], keyframe_ids=[41], undone=True)
    assert pb.ObjectEditLog.FromString(log.SerializeToString()) == log
    assert pb.ObjectEdit.FromString(undo_split(2, 3).SerializeToString()).undo_split_id == 2
    assert [pb.ObjectEdit.DESCRIPTOR.fields_by_name["undo_split_id"].number, pb.ObjectEditRecord.DESCRIPTOR.fields_by_name["undo_split_id"].number,
            pb.ObjectEditLog.DESCRIPTOR.fields_by_name["splits"].number, K.OBJECT_EDIT_UNDO_SPLIT] == [9, 10, 4, 4]
    o = pb.MapObject(id=3, label="chair", operator_edited=True, merged_from=[8, 9])
    objs = pb.MapObjects(map_id="m", objects=[o], keyframes_waiting=12, keyframes_named=30)
    back = pb.MapObjects.FromString(objs.SerializeToString())
    assert back.objects[0].operator_edited and list(back.objects[0].merged_from) == [8, 9]
    assert back.keyframes_waiting == 12 and back.keyframes_named == 30
    # field numbers added after the old ones, none reused
    assert pb.MapObject.DESCRIPTOR.fields_by_name["operator_edited"].number == 13
    assert pb.MapObjects.DESCRIPTOR.fields_by_name["keyframes_waiting"].number == 9
    plain = pb.MapObject(id=3, label="chair", x_m=1.0)
    assert not plain.operator_edited and not plain.merged_from
