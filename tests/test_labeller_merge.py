"""Merging sightings into objects (robo/labeller/merge.py): names, positions, confidence, fading, stable ids."""
import pytest

from robo.labeller import merge


def sight(label, x, y, kf, sigma=0.15, t=1_000, **kw):
    return merge.Sighting(label, x, y, sigma, kw.get("w", 0.3), kw.get("d", 0.3), kw.get("h", 0.2), 0.0, kf, t)


def test_names_are_reconciled_by_head_noun_and_by_contained_words():
    n = merge.normalise
    assert n("The Cardboard Boxes") == ("cardboard", "box")
    assert n("filing cabinets") == ("filing", "cabinet") and n("shelves") == ("shelf",) and n("glass") == ("glass",)
    assert merge.compatible(n("box"), n("cardboard box"))
    assert merge.compatible(n("carton"), n("box")) and merge.compatible(n("tub"), n("storage bin"))
    assert merge.compatible(n("cardboard"), n("cardboard box"))
    assert merge.compatible(n("white desk"), n("desk")) and merge.compatible(n("table"), n("desk"))
    assert not merge.compatible(n("chair"), n("desk")) and not merge.compatible(n("box"), n("bin"))
    assert not merge.compatible((), n("box"))


def test_two_names_for_one_thing_become_one_object_and_the_rule_is_counted():
    s = merge.Store("m")
    s.add_keyframe([sight("box", 1.0, 0.0, 1)], 1, 1)
    s.add_keyframe([sight("cardboard box", 1.05, 0.02, 2)], 2, 2)
    s.add_keyframe([sight("cardboard box", 0.98, 0.0, 3)], 3, 3)
    s.add_keyframe([sight("cardboard box", 1.02, 0.01, 4)], 4, 4)
    (o,) = s.snapshot()
    assert o.label == "cardboard box", "the most given name, the longer on a tie"
    assert (s.created, s.reconciled, s.exact) == (1, 1, 2)
    assert o.keyframe_ids == [1, 2, 3, 4] and o.first_seen_ns == 1_000 and o.id == 1


def test_things_of_one_kind_apart_stay_apart_and_different_things_together_stay_different():
    s = merge.Store("m")
    s.add_keyframe([sight("box", 0.0, 0.0, 1), sight("box", 1.5, 0.0, 1), sight("chair", 0.05, 0.0, 1)], 1, 1)
    assert sorted(o.label for o in s.snapshot()) == ["box", "box", "chair"]
    s.add_keyframe([sight("box", 1.45, 0.05, 2)], 2, 2)
    assert len(s.snapshot()) == 3 and s.tracks[2].hits == 2


def test_one_object_takes_one_sighting_per_keyframe():
    s = merge.Store("m")
    s.add_keyframe([sight("box", 0, 0, 1)], 1, 1)
    s.add_keyframe([sight("box", 0.02, 0, 2), sight("box", 0.04, 0, 2)], 2, 2)
    assert len(s.tracks) == 2 and s.tracks[1].hits == 2


def test_confidence_grows_with_sightings_and_ids_are_stable():
    s = merge.Store("m")
    conf, ids = [], []
    for k in range(1, 5):
        got = s.add_keyframe([sight("bin", 2.0 + 0.01 * k, 1.0, k)], k, k)
        ids += list(got)
        conf.append(s.snapshot()[0].confidence)
    assert ids == [1, 1, 1, 1]
    assert conf == sorted(conf) and conf[0] == pytest.approx(0.4) and conf[-1] > 0.85
    assert all(c <= 1.0 for c in conf)


def test_the_position_is_an_inverse_variance_average():
    s = merge.Store("m")
    s.add_keyframe([sight("bin", 2.0, 0.0, 1, sigma=0.5)], 1, 1)
    s.add_keyframe([sight("bin", 2.2, 0.0, 2, sigma=0.05)], 2, 2)
    t = s.tracks[1]
    assert 2.19 < t.x_m < 2.2 and t.sigma_m < 0.06


def test_an_object_looked_for_and_not_seen_fades_and_comes_back_with_its_id():
    s = merge.Store("m")
    for k in (1, 2, 3):
        s.add_keyframe([sight("bin", 2.0, 1.0, k)], k, k)
    c0 = s.snapshot()[0].confidence
    s.add_keyframe([], 4, 4, visible=lambda t: True)
    c1 = s.snapshot()[0].confidence
    assert c1 < c0, "a miss lowers it"
    s.add_keyframe([], 5, 5, visible=lambda t: False)
    assert s.snapshot()[0].confidence == c1, "a keyframe that could not have seen it changes nothing"
    for k in range(6, 12):
        s.add_keyframe([], k, k, visible=lambda t: True)
    assert s.snapshot() == [], "not published once it has faded"
    s.add_keyframe([sight("bin", 2.02, 1.0, 12)], 12, 12)
    (o,) = s.snapshot()
    assert o.id == 1, "seen again: the same object, the same id"


def test_ids_are_never_reused_and_a_trimmed_store_keeps_the_best(monkeypatch):
    monkeypatch.setattr(merge, "MAX_OBJECTS", 3)
    s = merge.Store("m")
    for i in range(6):
        s.add_keyframe([sight("box", 3.0 * i, 0.0, i)], i, i)
    assert len(s.tracks) == 3
    s.add_keyframe([sight("box", 99.0, 0.0, 7)], 7, 7)
    assert max(s.tracks) == 7 and 7 in s.tracks


def test_dirty_says_what_changed():
    s = merge.Store("m")
    s.add_keyframe([sight("box", 0, 0, 1)], 1, 1)
    assert s.take_dirty() and not s.take_dirty()
    s.add_keyframe([], 2, 2, visible=lambda t: False)
    assert not s.take_dirty()
