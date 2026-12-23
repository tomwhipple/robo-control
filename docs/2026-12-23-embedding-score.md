# The embedding score in consolidation, judged by purity and completeness (2026-12-23, robo-control#99)

The question: is a DINOv2 embedding worth shipping as the labeller's pair score, in place of the 14-input blend of
[2026-12-11-object-consolidation.md](2026-12-11-object-consolidation.md)? Shipping needs a model file, an export and a
dependency review, so the gain is measured first, offline, from precomputed scores.

## Set before measuring

(This section was committed before the first replay with purity and completeness.)

**The score.** `dinov2-small`, the pooled embedding of the crop (padded square with the border colour), cosine, the best
pair of views of the two objects. It was the best of five models on 2026-12-11, on the tuned maps alone as well as on all four.
The embeddings are those cached that day; no model is run.

**The rules judged**, each in the replay of the four maps, everything else as shipped (the join of a sighting, the
candidate pairs, the same-keyframe veto, 200 new pairs a pass):

* **A, in place of the blend**: a candidate pair merges when its embedding score reaches a threshold. The threshold is the
  lowest that merges at most 5 % of the two-thing pairs of the three tuned maps (pair by pair, no replay).
* **B, one more input to the blend**: refitted with it on the tuned maps' pairs, merged at 0.9 as now.

**The comparison** is the shipped rule. Both are fitted on the three tuned maps, as the shipped weights are, and the
held-out map (map-20261211-163337) enters no fit, threshold or scale. Beside it, leave one map out, because a fit
judged on its own maps flatters. Other thresholds are shown as a sweep and decide nothing.

**The bar.** On the held-out map completeness at least 0.05 higher with purity at most 0.01 lower; on the three tuned maps
pooled, the same direction (completeness up, purity not down by more than 0.01). The held-out map stands at purity 0.920
and completeness 0.116 (0.888 and 0.361 are all four maps together), so the bar there is **0.166 at 0.910**.

**How the cue was chosen** (corrected after measuring): it was the best of the five models' crop embeddings on the tuned maps alone
too (AUC 0.864), but single cues from the patches inside the box ranked higher there (0.88 to 0.90) and much lower on the
held-out map (0.67 to 0.82). Taking the crop embedding therefore leaned on the held-out map, in the embedding's favour.

**How held out it is.** The rule has never been judged by purity and completeness on that map, but the embedding
was scored on its hand-checked pairs on 2026-12-11 (AUC 0.968; a like rule left 11 of 18 pairs apart against 15). A pass here is
therefore weaker evidence than a first look would be; a miss is not.

## The result: the bar is missed, the embedding is not shipped

| rule, fitted on the tuned maps | held-out: purity / completeness | tuned maps pooled | all four | hand pairs apart (of 57) / wrongly merged (of 83) | objects holding two things | objects |
|---|---|---|---|---|---|---|
| shipped blend | 0.920 / 0.116 | 0.887 / 0.403 | 0.888 / 0.361 | 36 / 1 | 9 | 357 |
| **A**, embedding alone (threshold 0.743) | **0.918 / 0.226** | **0.670 / 0.362** | 0.688 / 0.343 | 38 / 4 | 18 | 319 |
| **B**, embedding added to the blend | **0.920 / 0.116** | **0.736 / 0.382** | 0.743 / 0.343 | 39 / 0 | 8 | 356 |
| the blend refitted without it (B's control) | 0.920 / 0.116 | 0.889 / 0.343 | 0.891 / 0.310 | 38 / 0 | 7 | 359 |

* **A meets the held-out half of the bar and fails the other.** On the tuned maps purity falls by 0.22 and completeness by 0.04:
  both the wrong way, on the maps its threshold was fitted on.
* **B fails the held-out half**: not one of that map's numbers of merit moves (one object fewer is published).

Leaving one map out says the same (tuned maps pooled; the held-out column is the same fit): A 0.671 / 0.362, B 0.669 / 0.276, the
blend refitted without the embedding 0.728 / 0.354.

Per map, shipped and A:

| map | shipped: purity / completeness / objects holding two things | A |
|---|---|---|
| map-20261209-204438 | 0.844 / 0.338 / 1 | 0.974 / 0.388 / 2 |
| map-20261209-233059 | 0.788 / 0.231 / 3 | 0.540 / 0.194 / 4 |
| map-20261210-001119 | 0.920 / 0.496 / 3 | 0.614 / 0.412 / 10 |
| map-20261211-163337 (held out) | 0.920 / 0.116 / 2 | 0.918 / 0.226 / 2 |

**No threshold rescues A** (given to all maps alike; looked at after the result, decides nothing):

| threshold | tuned maps: purity / completeness | held-out |
|---|---|---|
| 0.70 | 0.700 / 0.478 | 0.922 / 0.237 |
| 0.743 (A) | 0.670 / 0.362 | 0.918 / 0.226 |
| 0.78 | 0.662 / 0.290 | 0.957 / 0.222 |
| 0.82 | 0.702 / 0.267 | 0.957 / 0.222 |
| 0.86 | 0.809 / 0.337 | 0.920 / 0.116 |
| shipped blend | 0.887 / 0.403 | 0.920 / 0.116 |

At every one the tuned maps' purity is at least 0.07 under the shipped rule's. Completeness passes it only at 0.70, for 0.19 of purity.

## Reading

* **The held-out gain is real but narrow.** 87 more of 792 pairs of sightings are joined, and they are four things of the map's ten that
  have pairs to join (42, 24, 18 and 3 pairs); the largest thing (438 pairs) gains nothing. The hand-checked pairs left apart go
  from 16 to 13 of 18.
* **What it costs is look-alikes.** On map-20261210-001119 A leaves 10 objects holding two things where the blend leaves 3. The mixed
  objects are cables (one holds sightings of six things), bins, cardboard boxes and a chair: the pairs already named on 2026-12-11 as the ones
  appearance cannot separate. The blend, which also has distance, size and features to go by, makes fewer of them.
* **A better ranking of pairs is not better objects.** The embedding ranks the 133 hand pairs better than any present cue
  (AUC 0.90 against 0.78 and 0.80), but one wrong merge joins every sighting on both sides and gives the merged object more
  views to match by, so errors can compound. That is why this is judged by replay.
* **How firm.** One map's purity moves by tenths with any change of rule (the control above, a refit on the fixture's own small crops,
  lowers completeness by 0.05 by itself), so the exact figures are soft. A 0.22 fall with twice the mixed objects is not
  within that; B's 0.15 fall is mostly one map (001119, 0.908 to 0.688, with fewer hand pairs merged and no wrong one) and may be.

**Not tried**: the embedding deciding whether a *sighting* joins an object (that step has its own rule, not the blend, and is where most
mixed objects begin); the embedding under a geometric rule of its own (the ray gate gained nothing on 2026-12-11); the 2.5 m
candidate limit, which the fixture cannot judge for false merges; another model or cue.

## Run it again

`tools/score_pairs.py` takes any pair score computed beforehand, so the next model can be judged without installing it here:

    python tools/score_pairs.py --pair-scores table.npz --alone --fit tuned     # A
    python tools/score_pairs.py --pair-scores table.npz --fit tuned             # B and its control
    python tools/score_pairs.py --pair-scores table.npz --alone --scorer-threshold 0.78

The table (`fixture.PairTable`) holds the crops' hashes and an n by n score for each map. This one and the raw outputs are on
mira in `~/rover-data/model-bench/embed-2026-12-11/results/purity-2026-12-23/`; neither crops nor embeddings are in the repository.
All 5125 crops of the fixture were in it, and the shipped rule's replay gives the floors of `tests/test_consolidation_replay.py`.
