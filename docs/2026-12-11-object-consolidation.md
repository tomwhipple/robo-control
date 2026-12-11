# 2026-12-11: object consolidation (robo-control#99)

The owner's complaint, on the real floor: after 5 minutes and 6.9 m in one room (map-20261211-163337, 13 stations, 68
keyframes) the labeller published 60 objects (cardboard box x6, wooden board x5, chair x4, cable x4 ...), many of them one
thing seen from several stations (chair #1 and #3 0.34 m apart; filing cabinet #7 and #34; wooden board #24, #25, #35).
The matching step built on 2026-12-09/10 ([record](2026-12-09-labeller-view-matching.md)) was not doing the job.

This record: what was wrong, with numbers; what changed; what it buys; what it does not; the fixture that lets the next
scorer be measured in one command.

## Method

Four maps were rebuilt offline from the labeller's recorded model replies (no model call): map-20261209-204438,
map-20261209-233059, map-20261210-001119 (the three the rule was **tuned on**) and map-20261211-163337 (**held out**:
replayed from its bus recording with the labeller's own model and prompt, the first 150 keyframes, after the rule was
chosen on the other three; the pairs on it were hand-checked after the weights were fitted). In each, every pair of
objects of compatible names within 1.5 m that the old rule kept apart was looked at (both crops, both whole keyframes)
and judged: **S** one physical thing, **D** two things, **U** cannot tell. 57 S, 83 D and 22 U pairs in all; they are the
fixture (`tests/data/consolidation/`, 22 MB). A "missed merge" is an S pair left in two objects; a "false merge" is a D
pair put into one.

## What was wrong

* **Position cannot decide.** A single-view range comes from where the box meets the floor (or the map along the ray) and
  is the weak part; the measured error of a single-view placement against the triangulated point is about **3 times the
  sigma the old rule believed** (`geometry.range_sigma` now carries the measured law: 0.30 m + 0.15 m per metre of range,
  at least twice the placement's own sigma). With that sigma the distance between two sightings of one thing and the
  distance between two sightings of neighbouring things are not separated: AUC of the distance in metres 0.48, in
  calibrated sigmas 0.43, in object sizes 0.42 (S vs D, 133 pairs). Bearings are good, but two bearings cross only for 42
  of the 133 pairs.
* **The old consolidation did not look.** It compared the 60 nearest pairs per pass and never again after the objects
  changed: on the replays it merged **none** of the hand-checked S pairs left over by the incremental rule (39 of 39 tuned,
  18 of 18 held out left apart).
* **Appearance carries the signal, and the present features are weak across views.** AUC on S vs D: SIFT inliers 0.78,
  share of views with a colour-similar partner 0.80, colour distance 0.81 (lower is same). A chair from the front and from
  the side do not match by features; same-coloured objects of one type (bins, boxes) match by nothing.
* The old rule used appearance as a **veto** (`features_different`: 51 pairs in the live run). As a score it is one input
  among many.

## What changed

* `pairscore.py`: scorers registered by name, a logistic calibrator over them (`pair_weights.json`), a hand-set penalty
  for two objects named in one keyframe. `add_scorer(name, fn)` makes a new scorer a drop-in.
* `merge.Store.consolidate`: every compatible pair within 1.5 m through a grid, cached per pair and revision, 200 newly
  scored per pass, merged at probability 0.9. The old pass is `rule="legacy"`.
* `geometry`: the measured range sigma, calibrated fusion, rays carry their range.
* Same-station stitching as a score (boxes at one station that overlap in bearing and rows, no range needed), cannot-link
  pairs, `Track.rev`, `Track.obs`.
* `judge.py` (a local vision model asked "same item?" with log-probabilities): **off**, see below.
* `history.py`: sightings and replies per map, restored on a restart (labeller.md, "History").
* `robo.labeller.fixture`, `tools/score_pairs.py`, `tools/pass_timing.py`, `tests/test_consolidation_replay.py`.

## The trade-off (merge threshold sweep)

Calibrated rule, replay with the shipped weights, original (full-size) crops. Tuned maps are the three the weights were
fitted on (so optimistic); the held-out map is the honest column. "Missed" is of the S pairs, "false" of the D pairs.

| merge p | tuned: missed | tuned: false | held-out: missed | held-out: false |
|---|---|---|---|---|
| old rule | 39/39 | 0/63 | 18/18 | 0/20 |
| 0.5 | 9/39 | 18/63 | 11/18 | 3/20 |
| 0.6 | 13/39 | 11/63 | 14/18 | 4/20 |
| 0.7 | 19/39 | 7/63 | 15/18 | 2/20 |
| 0.8 | 22/39 | 2/63 | 15/18 | 2/20 |
| 0.9 (shipped) | 22/39 | 1/63 | 16/18 | 1/20 |

**The target (at most 10 % of S pairs left apart with at most 1 in 20 D pairs merged) is not reached.** At the fewer-false-merges
end (0.9) 56 % of the S pairs on the tuned maps and 89 % on the held-out map are still left apart; the rule removes
roughly a tenth to a fifth of the duplicates (objects published: 91 to 77, 94 to 87, 104 to 87, 105 to 93 on the four
maps). Leave-one-map-out cross-validation of the calibrator itself, at 0.5: about 36 % missed and 6 % false. **The
appearance scorer is the known gap**; the next scorer (an embedding, a dense matcher, a better judge) is measured with
`tools/score_pairs.py`.

On the fixture itself (crops shrunk to 192 px, re-encoded; the numbers the test holds as a floor), shipped weights at 0.9:

| map | old rule: missed / false / objects | calibrated 0.9: missed / false / objects |
|---|---|---|
| 204438 (tuned) | 10/11, 0/24, 86 | 7/11, 0/24, 73 |
| 233059 (tuned) | 9/12, 0/21, 94 | 5/12, 0/21, 90 |
| 001119 (tuned) | 14/16, 0/18, 105 | 8/16, 1/18, 81 |
| 163337 (held out) | 17/18, 0/20, 109 | 15/18, 1/20, 99 |

The unsure pairs (U): 1 of 22 merged by the shipped weights (map 204438).

## The judge (a second opinion from a local vision model)

One request at a time, local models, all 57 S and 83 D pairs (crops only; the "context" variant also shows the whole
keyframes). **Correction, one line:** `answer_logit` overwrote the probability of ` true` with that of `true` (two tokens
for one word), so every log-odds first reported (AUC 0.67 and below chance) were void; the yes/no answers were right, and
are the accuracy columns. Re-measured with the fix (`tests/test_labeller_judge.py` pins it): qwen3.5 crops and qwen3-vl:8b
crops; the others are not re-measured.

| model, input | yes on S | no on D | accuracy | AUC (corrected) | median s per pair |
|---|---|---|---|---|---|
| qwen3.5:ctx96k, crops | 0.61 | 0.92 | 0.79 | **0.83** | 0.63 |
| qwen3.5:ctx96k, context | 0.77 | 0.64 | 0.69 | not re-measured | 0.83 |
| qwen3-vl:4b, crops | 0.79 | 0.61 | 0.69 | not re-measured | 1.05 |
| qwen3-vl:4b, context | 0.70 | 0.75 | 0.73 | not re-measured | 1.91 |
| qwen3-vl:8b, crops | 0.77 | 0.71 | 0.74 | **0.81** | 1.42 |

The corrected AUC of 0.83 is the best single score on the fixture (inliers 0.78, colour agreement 0.80). Added to the
calibrator (leave-one-map-out, three tuned maps, `vlm` weight +1.4): at p 0.7, missed 14/39 and false 3/63, against 17/39
and 2/63 without it; at 0.5, 12/39 and 5/63 against 14/39 and 4/63. A modest gain at the cost of a model call per
borderline pair (0.6 s, on the GPU the labeller shares). The judge is not wired into the service (the `Store` takes a
`judge` and a per-pass budget; `Labeller` does not make one): that is a decision, not an oversight. Whether and how it is wired waits for the embedding
measurement on this fixture; the calibrator is then fitted once over geometry, inliers, colour, the embedding cues and
the judge, and the judge wired only if it still earns its place at 0.63 s a pair.

## Cost

`tools/pass_timing.py`, largest map (405 keyframes): consolidation passes median 349 ms, worst 610 ms (at most 200 pairs
newly scored, at most 769 candidate pairs, 54 deferred to the next pass); a pass with nothing changed 12.5 ms. The service
holds its lock for a pass. Candidates come from a grid of 1.8 m cells (no all-pairs scan).

## Checked against the live service

The replay of map-20261211-163337 covers keyframes 0 to 149 of the map's 246. The live labeller (`rover` on `robo`)
publishes 86 objects now, from 155 keyframes (ids up to 245), of which only 86 are among the first 150: it dropped
the others from its queue of 8 while the model was busy. Its objects and the replay's (legacy rule, 109 objects) therefore
differ in what they were made from: the same id, label and position (under 5 cm) in 10 of 86, the same label within 0.3 m in
40 of 86. The replay is not a copy of the live state; the hand-checked pairs were made on the replay, so the numbers above
describe the rule on that set of keyframes, not on what the live service holds. The live service's own 60 to 86 objects
could not be scored.

## The backlog (added with the operator's edits)

The replay above found the labeller had named only 86 of the first 150 keyframes: its queue held 8 and dropped the oldest
while the model was busy. Now every keyframe it is told of waits (up to 400), chosen to cover the map first (newest
station, one per station not yet named, then the rest), and it works on after the run ends.

The cost, measured on the 150-keyframe bus replay of map-20261211-163337 with the labeller's own model and prompt: **604 s
of model time for 150 keyframes, 4.03 s a keyframe** (the GPU shared with other work; placement, crops' features and the
merge add about a tenth of a second). A full pass over the map's 246 keyframes is therefore about **990 s, 16.5 minutes**.
The rover took about 14 keyframes a minute in that run (68 in the first 5 minutes of the complaint's run); the labeller
does about 15 a minute, so it nearly keeps pace and the backlog stays short while the rover drives. A 20 minute run
produces about 270 keyframes, 18 minutes of model time: the map is complete **one to three minutes after the run ends**
if the model keeps 4 s a keyframe through the run. At 6.5 s a keyframe (the GPU contended) it is about 29 minutes of work,
nine minutes after the end. `Labeller.status()["backlog"]` and `MapObjects.keyframes_waiting` say how many wait.

## The console's edits and the cost of a rebuild (PR 3)

The Map tab selects, combines, separates and undoes ([console.md](console.md#editing-the-objects)); `robo.maps` keeps the
edit log in each snapshot. Every edit makes the labeller rebuild its store from the history under its service lock
(`Labeller._rebuild`). Measured on the whole stored history the fixture holds for map-20261211-163337 (150 keyframes, 141
with sightings, 628 crops, 158 objects), on a busy machine (load average 40 to 56), three runs:

| | wall time |
|---|---|
| `_rebuild`, whole | 5.3 s (5.27, 5.42, 5.44) |
| of it `History.restore` (replay every keyframe) | 4.4 to 5.0 s |
| of that, features re-extracted from the crops (`detectAndCompute`, 628 crops) | 1.7 s |
| of that, homographies for the appearance check (1739 `findHomography`) | 1.8 s |
| of it consolidation | 0.9 s |

The history of 246 keyframes (the complaint's full map) is not held anywhere as crops, so it was not measured; by proportion
it is about 9 s (before the change below). That is well over a second. While it ran the lock was held, and it blocked: the bus callback that hands the
labeller the map's tiles (Zenoh's callback thread waits), a second edit arriving (it queues behind), `status()` and the 30 s
publication of the objects (late by the same amount). The worker thread is the one rebuilding, so no keyframe is labelled
meanwhile either way. **Verdict: it should not hold the lock while it reads and matches the crops, and it no longer does**
(the second commit of this PR): the inputs are taken under the lock, `restore` and `consolidate` run on the new store
outside it, the swap is under the lock and only if the history did not grow (else the build is done again). Tested: the lock is
free and `status()` answers during the build; a keyframe landing during the build is in the new store; two edits back to back
both apply; a failing build refuses the edit and clears the flag. The crops' features are cached in `History`:

| 150 keyframes, 628 crops | before | after |
|---|---|---|
| `_rebuild` wall time | 5.3 s (5.27 to 5.44) | 3.0 s (3.04, 3.07, 3.05) |
| service lock held for it | all of it | the inputs and the swap (milliseconds) |

## What was not measured

* Stitching alone: its share of the removed duplicates and its false merges (it is one input of the calibrator, weight
  +0.44; not ablated).
* The calibrator on a map it has never seen beyond the one held-out map; four maps and 140 labelled pairs are few.
* The judge's corrected AUC for the other models and for the context variant; the judge inside the replay.
* Any embedding model (not installed; to be measured on the fixture by a separate job).
