"""What the labeller keeps of a map (robo/labeller/history.py): written as keyframes are labelled, replayed into a new
store on a restart, giving the same objects."""
import base64
import dataclasses

import robo_v1_pb2 as pb
from robo.labeller import fixture, history, merge

MAP = fixture.HELD_OUT


def _run(fm, store, hist, n):
    for kf in fm.kfs[:n]:
        store.note_pose(kf["id"], kf["x"], kf["y"])
        hist.pose(kf["id"], kf["x"], kf["y"])
        ss = fm.sightings.get(kf["id"])
        if ss is None:
            continue
        store.add_keyframe([dataclasses.replace(s) for s in ss], kf["t_ns"], kf["id"], fm.visible(kf["id"]))
        m = pb.Keyframe()
        m.ParseFromString(base64.b64decode(kf["pb"]))
        hist.record(m, fm.camera, ss, kf["t_ns"], fm._occ[kf["occ"]], kf.get("length", False), "{}", "stub")


def _shape(st):
    return sorted((t.id, t.display[t.name], round(t.x_m, 4), round(t.y_m, 4), t.hits, t.misses, tuple(t.keyframe_ids))
                  for t in st.tracks.values())


def test_a_restart_restores_the_objects(tmp_path):
    fm = fixture.load(MAP)
    a = merge.Store(MAP, rule="legacy")
    h = history.History(tmp_path, MAP)
    _run(fm, a, h, 60)
    assert a.tracks and h.records > 10
    b = merge.Store(MAP, rule="legacy")
    n = history.History(tmp_path, MAP).restore(b)
    assert n == h.records
    assert _shape(a) == _shape(b)
    assert b.path == a.path


def test_a_torn_last_line_is_skipped(tmp_path):
    fm = fixture.load(MAP)
    h = history.History(tmp_path, MAP)
    _run(fm, merge.Store(MAP, rule="legacy"), h, 30)
    with open(h.dir / "keyframes.jsonl", "a") as f:
        f.write('{"id": 99, "t_ns": 1, "pb": "')
    b = merge.Store(MAP, rule="legacy")
    assert history.History(tmp_path, MAP).restore(b) == h.records


def test_the_state_dir_follows_the_namespace(monkeypatch, tmp_path):
    monkeypatch.setenv("ROBO_LABELLER_STATE", str(tmp_path))
    assert history.default_state_dir("robo") == tmp_path / "robo"
