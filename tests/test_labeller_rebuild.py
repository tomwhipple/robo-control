"""The store rebuild an operator's edit causes runs outside the service lock (robo-control#99): the lock is free while the crops are
read and matched, `status()` says it is rebuilding, a keyframe that lands meanwhile or two edits back to back lose nothing, and the
crops' features are found once. Replays the held-out fixture map's first keyframes through a Labeller that is not started."""
import base64
import dataclasses
import threading

import robo_v1_pb2 as pb
from robo.labeller import appearance, fixture, merge
from tests.test_labeller_edits import K, MAP, edit, labeller_with_map, last_ack, multi


def probe(lab, results: dict) -> None:
    """From another thread: can the lock be taken, and does status() answer, while the rebuild runs?"""
    def run():
        got = lab._lock.acquire(timeout=2.0)
        if got:
            lab._lock.release()
        results["lock_free"] = got
        results["status"] = lab.status()
    t = threading.Thread(target=run)
    t.start()
    t.join(5.0)
    results["answered"] = not t.is_alive()


def add_keyframe(lab, rb, fm, kf) -> None:
    """What `Labeller.label` does with a keyframe's sightings, with the labelling itself left out (the lock as it takes it)."""
    with lab._lock:
        rb.store.note_pose(kf["id"], kf["x"], kf["y"])
        rb.history.pose(kf["id"], kf["x"], kf["y"])
        ss = fm.sightings[kf["id"]]
        rb.store.add_keyframe([dataclasses.replace(s) for s in ss], kf["t_ns"], kf["id"], fm.visible(kf["id"]))
        m = pb.Keyframe()
        m.ParseFromString(base64.b64decode(kf["pb"]))
        rb.history.record(m, fm.camera, ss, kf["t_ns"], fm._occ[kf["occ"]], kf.get("length", False), "{}", "stub")


def test_the_lock_is_free_while_the_rebuild_reads_and_matches_the_crops(tmp_path):
    lab, rb = labeller_with_map(tmp_path)
    a, b = multi(rb)[:2]
    seen: dict = {}
    real = rb.history.restore

    def restore(store):
        probe(lab, seen)
        seen["passes_during"] = lab.consolidate()            # the snapshot loop's pass leaves the store being replaced alone
        return real(store)
    rb.history.restore = restore
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [a.id, b.id]))
    assert seen["answered"] and seen["lock_free"], "the lock was held while the history was replayed"
    assert seen["status"]["rebuilding"] is True and seen["status"]["state"] == "rebuilding"
    assert seen["passes_during"] == 0
    assert last_ack(lab).accepted and not lab.status()["rebuilding"]
    assert b.id not in rb.store.tracks and a.refs | b.refs <= rb.store.tracks[a.id].refs


def test_a_keyframe_that_lands_during_the_rebuild_is_not_lost(tmp_path):
    fm = fixture.load(MAP)
    lab, rb = labeller_with_map(tmp_path)
    late = next(k for k in fm.kfs[70:] if fm.sightings.get(k["id"]))
    a, b = multi(rb)[:2]
    real, calls = rb.history.restore, []

    def restore(store):
        calls.append(1)
        if len(calls) == 1:
            add_keyframe(lab, rb, fm, late)                  # the history grows while the new store is being built
        return real(store)
    rb.history.restore = restore
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [a.id, b.id]))
    assert last_ack(lab).accepted
    assert len(calls) == 2, "the build was not done again from the longer history"
    mine = {r for t in rb.store.tracks.values() for r in t.refs if r[0] == late["id"]}
    assert len(mine) == len(fm.sightings[late["id"]]), "a sighting of the keyframe that landed is gone"
    assert b.id not in rb.store.tracks and a.refs | b.refs <= rb.store.tracks[a.id].refs     # and the edit holds


def test_two_edits_back_to_back_both_apply(tmp_path):
    lab, rb = labeller_with_map(tmp_path)
    p = multi(rb)
    a, b, c, d = p[0], p[1], p[2], p[3]
    want_ab, want_cd = a.refs | b.refs, c.refs | d.refs
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [a.id, b.id], id_=1))
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [c.id, d.id], id_=2))
    acks = [m for m in lab.bus.of("object_edit_ack")]
    assert [x.accepted for x in acks] == [True, True]
    assert want_ab <= rb.store.tracks[a.id].refs and want_cd <= rb.store.tracks[c.id].refs
    assert b.id not in rb.store.tracks and d.id not in rb.store.tracks
    assert [e.undone for e in lab.bus.of("map/object_edits")[-1].edits] == [False, False]


def test_a_rebuild_leaves_no_pair_waiting_for_the_next_pass(tmp_path, monkeypatch):
    lab, rb = labeller_with_map(tmp_path)
    a, b = multi(rb)[:2]
    passes = []
    real = merge.Store.consolidate
    monkeypatch.setattr(merge.Store, "consolidate", lambda s: (real(s), passes.append(s.last_pass["deferred"]))[0])
    monkeypatch.setattr(merge, "CONSOLIDATE_NEW_PAIRS", 5)
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [a.id, b.id]))
    assert last_ack(lab).accepted and passes[0] > 0 and passes[-1] == 0, passes


def test_a_failing_rebuild_refuses_the_edit_and_frees_the_lock_and_the_flag(tmp_path):
    lab, rb = labeller_with_map(tmp_path)
    a, b = multi(rb)[:2]

    def boom(store):
        raise OSError("disk gone")
    rb.history.restore = boom
    before = set(rb.store.tracks)
    lab._handle_edit("rover", edit(K.OBJECT_EDIT_COMBINE, [a.id, b.id]))
    ack = last_ack(lab)
    assert not ack.accepted and "disk gone" in ack.detail
    assert not rb.rebuilding and set(rb.store.tracks) == before and not rb.edits.in_force()


def test_the_crops_features_are_found_once(tmp_path, monkeypatch):
    lab, rb = labeller_with_map(tmp_path)
    asked = []
    real = appearance.view_from_jpeg
    monkeypatch.setattr(appearance, "view_from_jpeg", lambda *a, **k: (asked.append(1), real(*a, **k))[1])
    lab._rebuild(rb)
    assert not asked, "a view the labeller made was found again: record() keeps it for the rebuild"
    rb.history._views.clear()                                # a labeller that restarted: nothing cached yet
    lab._rebuild(rb)
    first = len(asked)
    lab._rebuild(rb)
    assert first > 100 and len(asked) == first, "the second rebuild read the crops again"
