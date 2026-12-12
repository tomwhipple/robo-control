# Object purity: the measure, the causes, the candidates (2026-12-11, robo-control#99)

The record behind [labeller.md](labeller.md#splitting-when-later-evidence-contradicts-a-merge) ("Object purity, measured").
Measurement on the four hand-checked maps (`tests/data/consolidation`); every row is one replay of all four with the rule
named, over all four maps together (purity and completeness as `robo/labeller/purity.py` defines them). The replay is
deterministic: three replays of the final rule gave byte-identical output.

| rule | purity | completeness | objects holding two different things | hand pairs missed (of 57) | merged although two (of 83) | objects published |
|---|---|---|---|---|---|---|
| main at 809610c | 0.712 | 0.427 | 10 | 35 | 2 | 343 |
| + same-keyframe veto in consolidation (adopted) | 0.888 | 0.361 | 9 | 36 | 1 | 357 |
| split only (veto off): repairs after the fact | 0.831 | 0.291 | 13 | 39 | 0 | 366 |
| veto and split together | 0.888 | 0.361 | 9 | 36 | 1 | 357 |
| join gate by ray 3.5 to 2.5 sigma | 0.828 | 0.381 | 13 | 37 | 5 | 379 |
| feature reach 1.3 to 0.9 m | 0.722 | 0.466 | 10 | 35 | 2 | 338 |
| coseen weight -2.5 to -0.75 (fitted scale, soft) | 0.692 | 0.452 | 12 | 34 | 6 | 335 |
| names no veto (features 15+ inliers merge other names), veto off | 0.541 | 0.145 | 11 | 47 | 3 | 333 |
| the same, veto on | 0.744 | 0.180 | 6 | 46 | 0 | 379 |

Per map, purity: baseline 0.904, 0.635, 0.661, 0.892; veto 0.844, 0.788, 0.920, 0.920; veto of 2 shared keyframes 0.847, 0.644,
0.699, 0.852 (of 3: 0.904, 0.608, 0.707, 0.892); other candidates, rank of the accepted candidates by sigma-distance
instead of "features first" (0.835, 0.454, 0.653, 0.896), by metres (0.804, 0.447, 0.623, 0.915); at most 3 candidates
looked at instead of 5 (0.901, 0.635, 0.600, 0.892); join gate 3.0 sigma (0.905, 0.659, 0.638, 0.861).

**Reading.** The numbers of one map move by tenths with any change of rule, because a few large objects carry most of the
pairs of sightings: one mixed object of fifty sightings is worth more than ten correct small ones. The pooled rows are the
fairer read, and no row but the veto improves purity without losing completeness or hand-checked pairs elsewhere. The veto
buys 0.18 purity for 0.07 completeness; 14 more objects are published (357 against 343). The feature reach of 0.9 m gives 0.01
purity and 0.04 completeness, with a map of impure objects going from 5 to 6, and it undoes a fix of 2026-12-10 made on one
map: not adopted, within what the rule moves by.

**Where the impure objects come from.** Hand-separated things first met in one object 11 times: 7 by a sighting joining by
ray, 3 by appearance, 1 by consolidation (a pair 0.17 m apart at probability 0.99). 25 of 1183 labelled joins (2.1 %) went to
an object of another checked thing; in 9 the sighting's thing had no object yet. What separates them from the correct joins,
tried on the 25 against the 1090 correct: distance to the object's centre, nearest and farthest member (medians 0.33 against
0.30 m, and 1.1 against 0.5 m at the far end, but the ranges overlap: 90th percentile 1.4 against 1.6 m), lateral miss of the ray (0.20 against 0.10 m, but 90th percentile 7.6 sigma
for the correct members too: the pose drifts between stations), colour distance of a member from the object's median colour
(flags 12 of 44 minority members of impure objects at colour over 0.5 and over 0.5 m away, and 95 of 1254 others), a
2-means cut of the members' positions (does not find the mixed objects among the pure ones), the bearings of members at one
station (pairs of one thing at one station have disjoint boxes in 4879 of 9249 cases, against 827 of 926 for different
things: no cut). None separates: the look-alike next to its twin agrees in
position and appearance. What does separate is a contradiction, which the final objects hold in 38 of 761 cases: two
sightings of one keyframe in one object (hand verdicts where there are any: 8 different, 2 same, 24 never compared). Those
come from consolidation only, and the veto removes them.

**What remains.** Completeness is low (0.36) and not by the same cause as purity: of the pairs of one thing that end apart,
by pair weight on main, objects named in one keyframe come first in three of the four maps (a thing the hand checks join
and a keyframe names twice: the veto keeps them apart on purpose), then pairs beyond the 1.8 m candidate limit (range error of the camera only: ToF, rover-bot#143), then pairs
the scorers put at 0.3 to 0.9, then labels that disagree (names). A scorer that sees through look-alikes (the embeddings
measured on this issue) is the next step for both numbers; it needs the dependency decision and is not part of this change.

## Two sightings in one keyframe: box overlap does not tell one thing from two

The question: the veto keeps apart objects named in one keyframe, and the pairs of one thing that end apart are mostly such
pairs. Could the overlap of the two boxes (a part and its whole, two names for one thing) tell the cases apart, so the veto
could depend on it? Measured on all pairs of sightings of one keyframe on the four maps. A pair has a verdict when both
sightings are in a hand-checked side: *same* when the sides are one thing, *different* when a D pair joins their things,
*unchecked* when the things were never compared, *unlabelled* when a sighting is in no hand-checked side. IoU is intersection
over union; containment is intersection over the smaller box.

| IoU band | all pairs | same | different | unchecked | unlabelled | names compatible |
|---|---|---|---|---|---|---|
| 0 (boxes apart) | 13871 | 21 | 19 | 685 | 13146 | 3722 |
| (0, 0.1) | 3013 | 21 | 14 | 282 | 2696 | 244 |
| [0.1, 0.3) | 1010 | 3 | 3 | 113 | 891 | 121 |
| [0.3, 0.5) | 191 | 1 | 0 | 28 | 162 | 33 |
| [0.5, 0.8) | 41 | 0 | 0 | 4 | 37 | 16 |
| 0.8 and over | 5 | 0 | 0 | 1 | 4 | 3 |

| containment band | all pairs | same | different | unchecked | unlabelled |
|---|---|---|---|---|---|
| 0 | 13871 | 21 | 19 | 685 | 13146 |
| (0, 0.1) | 867 | 13 | 3 | 95 | 756 |
| [0.1, 0.3) | 1096 | 7 | 11 | 108 | 970 |
| [0.3, 0.5) | 649 | 1 | 2 | 74 | 572 |
| [0.5, 0.8) | 550 | 2 | 0 | 75 | 473 |
| 0.8 and over | 1098 | 2 | 1 | 76 | 1019 |

**Reading.** 46 pairs are the same thing and 36 are different. 42 of the 46 same pairs (91 %) have no overlap or an IoU under
0.1: they are one thing named in parts, boxes apart, and the different pairs sit in the same bands (19 and 14). Above an IoU of
0.3 there is one hand-checked pair (a same one) and above 0.5 none, so no overlap threshold can be read off, and a part-and-
whole rule (join two sightings of one keyframe when one box largely contains the other and the labels agree) would act on
pairs of which none was checked, while leaving the pairs that matter apart. Containment is no better (its top band: 2 same,
1 different, of 1098). The veto stays unconditional. What would recover those pairs is a scorer that recognises the same
thing across views (the embeddings measured earlier on this issue) or the same-item judge, not the geometry of the boxes.

## Scoring a join against representative views instead of the best view

The question: a sighting joining an object, and a pair in consolidation, are scored against the *best* of the object's kept
views (most inliers, smallest colour distance), so an object that has absorbed a wrong sighting only gets easier to join.
Would the second best, the median, or a larger-object condition refuse the wrong joins without refusing the right ones? The
present cues only (SIFT inliers, colour, geometry); no model, no dependency. Candidate (c), views kept representative, is
already the rule: `appearance.keep_diverse` keeps at most 6 views that differ in viewpoint. Each candidate alone, replayed on
the four maps (apart: hand-checked same pairs left in two objects; merged: hand-checked different pairs in one object):

| candidate | purity | completeness | impure | apart (of 57) | merged (of 83) | objects | held-out purity / completeness |
|---|---|---|---|---|---|---|---|
| main (best view) | 0.888 | 0.361 | 9 | 36 | 1 | 357 | 0.920 / 0.116 |
| join: second-best inliers | 0.775 | 0.334 | 9 | 38 | 3 | 370 | 0.946 / 0.177 |
| join: second-best colour | 0.848 | 0.368 | 14 | 39 | 1 | 363 | 0.895 / 0.086 |
| join: second best of both | 0.868 | 0.348 | 15 | 38 | 2 | 374 | 0.934 / 0.144 |
| join: median of both | 0.892 | 0.338 | 15 | 36 | 0 | 388 | 0.972 / 0.174 |
| consolidation: second-best inliers | 0.857 | 0.241 | 8 | 46 | 0 | 371 | 0.920 / 0.116 |
| consolidation: second-best colour | 0.864 | 0.345 | 10 | 37 | 1 | 360 | 0.920 / 0.116 |
| consolidation: median of both | 0.829 | 0.195 | 8 | 46 | 0 | 377 | 0.862 / 0.063 |
| join and consolidation: second-best inliers | 0.751 | 0.312 | 8 | 40 | 1 | 383 | 0.942 / 0.165 |
| join into an object of 6+ sightings only inside the ray gate | 0.751 | 0.301 | 10 | 43 | 1 | 365 | 0.920 / 0.116 |
| the same, 10+ | 0.769 | 0.310 | 12 | 42 | 1 | 369 | 0.920 / 0.116 |
| the same, 20+ | 0.768 | 0.306 | 12 | 39 | 1 | 364 | 0.920 / 0.116 |

Of the joins on main's own trajectory (1113 to an object of the same thing, 18 to an object of another checked thing, 65 never
compared) each candidate would have refused:

| candidate | wrong joins refused (of 18) | correct joins refused (of 1113) |
|---|---|---|
| second-best inliers | 3 | 36 |
| second-best colour | 2 | 28 |
| second best of both | 5 | 72 |
| median of both | 10 | 180 |
| object of 6+ sightings only inside the ray gate | 3 | 94 |
| the same, 10+ | 1 | 80 |
| the same, 20+ | 0 | 37 |

**Reading.** No candidate is at least as good as main on pooled purity (0.888), pooled completeness (0.361) and the hand pairs
(36 apart, 1 merged) together, so none was adopted and no behaviour changed. The closest is the median of both at the join:
purity 0.892, 0 pairs merged, and the held-out map better on both numbers, but completeness 0.338 and 31 more objects (388), because it refuses
180 correct joins to catch 10 wrong ones (a refused join starts a new object and consolidation, which has the same-keyframe
veto, does not always put them together again); second-best colour is the only one above main's completeness (0.368) and
costs 0.04 purity with 5 more impure objects. The bigger-object ray condition refuses almost no wrong join (the wrong joins are
inside the gate: the look-alike is where the object is) and many right ones. The wrong joins are look-alikes next to their twin:
their second-best and median views agree as well as the best, which is what a scorer on the cues present cannot repair.
