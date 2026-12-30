# Labeller

*Objects the rover meets appear on its map with names, from a vision model that runs on the lab server (robo-control#99;
the design is rover-bot `docs/slam.md`, "Labels"). It runs on the lab server, never on the Pi, never in the cloud: the
labeller refuses a model whose name ends in `:cloud` or `-cloud` and an endpoint on ollama.com, and sends nothing
beyond the Ollama endpoint it is given. Before it sends a picture, the endpoint must be on the local network and Ollama must
serve the model itself, not forward it to a cloud (`/api/show`); otherwise it publishes the status `pictures_not_sent` with the
reason and keeps running without sending ([privacy.md](privacy.md)).*

`python -m robo.labeller` (`make labeller`; the unit `robo-labeller@robo`, [lab-server.md](lab-server.md)) follows
`<ns>/robot/<id>/map/keyframe` and `map/tiles` of every robot (`--robot ID` limits it), and for each keyframe:

1. fetches the JPEG at `image_url` (HTTP or HTTPS only);
2. asks the model for the objects in it, with boxes (one request at a time);
3. keeps the objects worth keeping (reply handling, below);
4. places each box on the map (placement, below);
5. merges the sightings into objects with stable ids (merging, below);
6. publishes the whole list as `MapObjects` on `<ns>/robot/<id>/map/objects`, on change and every 30 s.

## Settings

| | default | |
|---|---|---|
| `--host`, `$OLLAMA_HOST` | `http://127.0.0.1:11434` | the Ollama endpoint (`mira`, `host:port` and URLs are read) |
| `--model`, `$ROBO_LABELLER_MODEL` | `qwen3.5:ctx96k` | chosen by the benchmark of 2026-12-06 |
| `--num-ctx`, `$ROBO_LABELLER_NUM_CTX` | 8192 | the context window asked of Ollama; see "The GPU" |
| `--keep-alive` | `2m` | how long Ollama keeps the model on the GPU after the last frame |
| `--queue` | 8 | keyframes kept waiting |
| `--no-appearance` | appearance on | merge by position and name only, keep no crops (the rule before robo-control#99's view matching) |
| `--pair-check-per-min` | 0 (off) | the optional yes/no question to the model about undecided pairs, at most this many a minute |
| `--no-ask-rover`, `$ROBO_LABELLER_ASK_ROVER=0` | asking on | label only what the mapper announces; see "Keyframes nobody announced" |
| `--robot` | every robot | |

The request is the benchmark's: full-size frame, thinking off, structured output (`reply.SCHEMA`), temperature 0, seed
42, at most 1500 tokens, boxes as `[x1, y1, x2, y2]` in 0..1000 of the width and height. The vocabulary is open. Nothing
else on the machine's network is needed.

## Reply handling

`robo/labeller/reply.py`. From each reply: complete objects are used even when the reply was cut off or looped (the
benchmark's `qwen3-vl:8b` replies ran into the token cap repeating one box 30 times); an exact duplicate box is dropped
whatever its label; a box over 70 % of the frame, a box outside the frame by more than 2 %, a box with an edge under
0.5 %, and a label whose last word is floor, wall, carpet, ceiling, ground, room, scene, background, baseboard or the
like are refused; at most 24 objects a frame. Each refusal is counted by reason in the status.

## Placement

`robo/labeller/placement.py`, pure functions; its docstring has the formulae. In short:

- **Bearing** of the box's centre column from the keyframe's camera model, scaled to the JPEG's own size, with the
  pan and the pose: `phi = yaw + pan - atan2(right, forward)`.
- **Distance** from where the box's bottom edge meets the floor: `s = camera height / down`, `r = s * hypot(forward,
  right)`, with the camera's height and pitch; used when the bottom edge is at least 5 % of the image height below the
  horizon and r is at most 6 m. Its error grows as `r^2 / (fy h)` per pixel: about 0.12 m (one sigma) at 1 m and 0.7 m at
  2.4 m for the rover's camera, most of it from the 1 degree allowed for the tilt being a ruler's measurement. The
  placement's real error was far inside that in the synthetic tests; the stated sigma is for a real, uncalibrated rover.
- **Checked against the map**: with occupancy tiles, the first occupied cell along the bearing within
  `max(2.5 sigma, 0.10 m)` of that distance replaces it (source `floor+map`, 0.06 m). With none in that window, a wall
  (a run of at least 1.5 occupied cells along the bearing) more than 0.10 m nearer than the floor distance clamps it:
  the camera saw the object, so nothing solid stands in front of it, and the object is at the wall's face, its footprint
  ending there (source `floor+wall`, 0.12 m; a single cell of noise does not count). Before this a range that came out
  too long put the object beyond the wall.
- **Objects that do not reach the floor** go to the first occupied cell along the bearing (source `map-ray`, 0.2 m plus
  5 % of the range); with no map, or no occupied cell, they are not placed and are counted (`unplaced`).
- The footprint is as deep as the box is wide (at most 0.6 m); the position is its centre, half the depth behind the front
  face; `size_x_m` is the depth along the bearing (`yaw_rad` is the bearing), `size_y_m` the width. `height_m` is the top
  edge's height when the floor distance was used, else 0.

Tested on synthetic geometry (`tests/test_labeller_placement.py`): a 0.3 m block at 0.6 to 2.2 m, pans of +-0.7 rad,
three poses, level and 6 degrees down, comes back within 0.08 m from the floor alone and within 0.05 m with the map.
The pose and the camera's height and tilt are taken as exact; the rover's are a ruler's measurement (rover-bot#39).
A keyframe's pose is the one it was taken at: a later correction of the station graph does not move objects already
placed.

## Merging

`robo/labeller/merge.py`. A sighting becomes part of an object the geometry, the crops and the names agree on ("Seeing
the same thing twice", below); otherwise it is a new object. (With `--no-appearance`, and for a sighting that carries no
camera position, the old rule: the nearest compatible object within a gate of 0.3 m, more where the positions are
uncertain, at most 1.2 m; position and size are inverse-variance averages.)

**Names are reconciled without a model.** Labels vary between frames ("box", "cardboard box", "boxes", "carton"). Two are
compatible when, with each word singular and articles dropped, their last words are the same (carton and crate count as
box, tub, bucket, basket, tote and container as bin, table as desk, cupboard as cabinet, cord, wire and lead as
cable, document, envelope, magazine, sheet and note as paper, sticker and label as tag, sofa as couch, rack as shelf)
or the words of one are among
the words of the other. Compatible labels near each other are one object; the same words, or different ones, at
one place that are not compatible stay two objects. The object is called what it has most often been called (the
longer on a tie). The status counts how often the rule fired (`names_reconciled`: merged under a differently written
name) beside `names_exact`.

**Confidence** is `1 - 0.6^n`, with `n` the sightings less half a miss: 0.40, 0.64, 0.78 ... A miss is a keyframe that
should have shown the object (inside its field of view, within 6 m, not hidden behind an occupied cell nearer by more than
0.35 m, and the model's list complete: not cut off) and did not name it. Under 0.15 an object is not published; it keeps
its id and comes back with it if it is seen again. **Ids** rise from 1 within a map, are never reused and never change; a
new `map_id` starts a new set.

**Established and tentative** (robo-control#99). An object is *established* when it has been named in at least three
different keyframes, from at least two different stations when the
keyframes say which (`Keyframe.station_id`; a sender that leaves every station 0 is read as not saying), and it has not
been looked for and missed since (the sighting confidence above is at least 0.5). Anything else is *tentative*, and a
tentative object is published with `confidence` at most **0.4** (what a single sighting gives; more sightings from one
spot are held down to 0.4 until the object is seen from elsewhere). A view keyframe is no station: it stands for a second one
only when its camera was at least 0.4 m (`merge.VIEW_APART_M`) from that of another sighting of the object, so an object seen
only from views is established once two of them were taken that far apart; and the same-station score ("Consolidation") leaves
views out. The rule is the labeller's alone
(`merge.Track.established`); a reader asks `slam.established(o)`, which is **`confidence >= 0.5`**. The console draws an
established object in full and a tentative one as a faint dot ([console.md](console.md), "Objects choice"). The status
counts both: `objects` (published) and `objects_established`.

Why three keyframes, and why triangulation is not part of it, over the four hand-checked maps
([the record](2026-12-18-object-marks.md), `python tools/object_marks.py`; well observed: 4 or more keyframes, 0.5 m apart):

| rule | objects drawn in full | well observed things kept |
|---|---|---|
| every published object | 357 | 77 of 77 |
| established at 2 keyframes | 225 | 74 of 77 |
| **established at 3 keyframes** | **208** | **74 of 77** |
| established at 4 keyframes | 184 | 72 of 77 |
| established at 3, or triangulated | 216 | 74 of 77 |
| triangulated | 115 | 46 of 77 |

## Seeing the same thing twice

`robo/labeller/geometry.py`, `appearance.py`, `merge.py` (robo-control#99). Merging by position and name alone made
one real thing into several objects (a map of a small room held twelve "cable"s, several of one cardboard box, objects
drawn on open carpet): the single-view distance is weak and the pose drifts, so one thing seen from two places lands in
two places. Three things are used together.

**1. What an object looked like.** Each object keeps up to `MAX_VIEWS` = 6 *views*, chosen to differ in the direction
the camera looked from (when there are more, the smaller crop of the two closest directions goes; a new view within
12 degrees of an existing one is kept only if it is larger): the crop of the JPEG inside the box with an 8 % border, the
keyframe id, the camera's map position and the bearing, SIFT features of the crop (computed once, at most 120, on the
crop shrunk to 192 px) and a 16-bin colour signature. It also keeps up to 12 *rays* (the camera position, the bearing and
the sigma of the single-view range) and the set of every keyframe that named it. Memory: a view is a JPEG crop (about
3 to 15 KB), at most 120 x 128 bytes of descriptors (15 KB) and 1 KB of points, so 20 to 35 KB, and the bound for the
300 objects the store holds is 300 x 6 x 35 KB = 63 MB at the worst; the status reports what is held (`views`,
`view_bytes`, `rays`). Nothing is kept of the keyframe beyond the crops. A crop under 16 px on a side has no view.

**2. The decision.** A sighting is a bearing ray from the camera position, good to a degree or two, and a weak range
along it. Its position is compared with each object's in units of their combined covariance, which is not round: the
range's sigma along the ray (`sigma_range`, growing as r squared) and `hypot(0.03 r, 0.05 m)` across it (the bearing and
the pose), plus a slack for the object's size (a quarter of the larger width, at most 0.15 m). The squared
Mahalanobis distance must be at most 3.5^2 (`NARROW_D2`), and the two positions at most 1.5 m apart. The range's sigma
that placement states is **doubled** (`RANGE_SIGMA_SCALE`, and at least 0.10 m) and the pose's drift is 0.12 m, because
on map-20261210-222933 the single-view positions of one object scattered 0.25 m along the ray and 0.15 m across it at
under 1.5 m, 0.47 m and 0.17 m at 1.5 to 2.5 m ("Why the map was a mess", below): along the ray about twice what
placement says. An object never takes two sightings of one keyframe (things seen together are different things). The
nearest four candidates inside
5.5 sigma are compared by appearance:

| what the crops say | meaning | decision |
|---|---|---|
| features: at least 12 inliers (SIFT, Lowe ratio 0.8, RANSAC homography at 5 px, spread over a quarter of the crop) | same | merge by *appearance* if the names are compatible, or the inliers are 15 or more; the gate widens to 4.5 sigma (12 to 14 inliers) or 5.5 sigma (15 or more) |
| features: both crops have 40 or more points, the views were taken from within 1 m and 30 degrees of each other, and at most 2 inliers | different | kept apart whatever the names (`kept_apart_by_appearance`) |
| colour: Bhattacharyya distance 0.55 or more | different | kept apart |
| colour 0.30 or less, names not compatible, inside 3.5 sigma | open | the model's yes/no question, if configured and under its budget; else kept apart |
| anything else (poor texture, no near viewpoint, no crop) | neutral | names compatible and inside 3.5 sigma: merge by *ray* |

(In the neutral row a colour distance over 0.45 is an objection, except for clutter, whose crop is mostly what is behind
it, and where the two places agree to within 1.5 sigma. Before that exemption 35 of the 198 same-name pairs within a metre
of each other, some 3 cm apart, stayed two objects on the colour alone. The reach of a features match is 1.3 m
(0.9 m at 12 to 14 inliers), up from 1.0 and 0.7: a box seen from two stations matched by 12 features at 0.8 m.)

The features are silent from a very different viewpoint (a failed match then proves nothing) and the colour fallback is
the honest cheap path for the white desk leg and the cable on carpet. The status counts what each candidate comparison
said (`appearance_paths`: `features_same`, `features_different`, `colour_different`, `colour_similar`, `neutral`,
`no_crop`) and which rule decided each merge (`merged_by_appearance`, `merged_by_ray`, `merged_by_model`; a sighting with
no camera, which the service does not send, still merges by position: `merged_by_position`).

**The optional question** (`--pair-check-per-min N`, default 0, off): for a pair the features and names leave open the
service asks the same local model, with the two crops, "are these the same physical object?" (JSON `{"same": bool}`, 40
tokens). It is asked from the keyframe worker, so never beside a keyframe's own request, at most N times in 60 s; over
budget or on a failure the answer is "unknown" and the pair stays apart. It is off because it did not earn its time: replaying the 190 keyframes of map-20261209-204438 with an unlimited budget
it was asked 232 times (about 1.2 a keyframe, 3 to 5 s each, more than the keyframes' own labelling would leave room
for), answered yes 33 times and took the published objects from 130 to 126
([the record](2026-12-09-labeller-view-matching.md)).

**3. Where a merged object is.** With two or more rays that cross by at least 8 degrees, the position is the weighted
least-squares intersection of the rays on the floor plane (weights 1 / `perp_sigma(range)`^2) with its covariance, and the
single-view ranges are no longer used (they are the weak part). The fit is refused when the covariance is wider than
0.35 m (one sigma), when the point is not ahead of every camera, or when it is more than 1 m (or three sigma) from the
single-view average; then the position is the information-form (matrix inverse-variance) average of the single-view
placements, as before. The check against the map stays where it was, in each sighting's own placement
(`floor+map`, `map-ray`); an intersection is not moved to an occupied cell.

**4. What is already there (consolidation, since 2026-12-11).** `Store.consolidate` scores **every** pair of objects of
compatible names less than 1.5 m apart (a grid of that cell size finds them; no all-pairs scan) and merges the pairs whose
calibrated probability is at least `merge.MERGE_P` (0.9, the conservative end: [the record](2026-12-11-object-consolidation.md)
has the whole trade-off). A pair's score is a **logistic regression over named scorers** (`pairscore.py`, weights in
`pair_weights.json`, fitted offline on the hand-checked pairs): SIFT inliers, the colour signature, the share of views that
find a colour-similar view of the other object, the distance in metres, in the object's sizes and in the *calibrated*
sigmas (the range sigma is `geometry.range_sigma`, measured: about 3 times the old constant), whether the two objects'
rays cross where they are (union chi2), whether two boxes at one station overlap in bearing and rows (stitching: no range
needed), the size ratio, the names, and *named in one keyframe* (a strong hand-set penalty). A scorer that has nothing to
say (no crop, no crossing rays) contributes nothing and sets its own `_missing` input. **Appearance is a score, not a veto.**
Verdicts are cached per pair and the two objects' revisions (`Track.rev`, raised when an object takes a sighting or a
merge), at most `CONSOLIDATE_NEW_PAIRS` (200) pairs are newly scored per pass (nearest first; the rest wait for the next
pass, nothing starves), and operator `cannot_link` pairs and the store's own splits (below) are never merged. **Two objects
named in the same keyframe are two things** (`merge.COSEEN_VETO` = 1): the incremental rule never gives an object two
sightings of one keyframe, and consolidation holds to the same, so it does not pair them and does not merge them
through a chain (A with C, then the result with B, when A and B were named together). A pass over the largest recorded map takes
0.35 s (median, 0.6 s worst) while it grows and 12 ms when nothing changed. A second opinion from the local vision model
(`judge.py`) exists but is **off**: measured at AUC 0.67 and below, it is not a judge. **A new scorer is a drop-in**:
`pairscore.add_scorer(name, fn)`, then `python tools/score_pairs.py --module M --scorer NAME` scores it on the fixture
(`robo.labeller.fixture`, `tests/data/consolidation/`); a model that is not installed here is judged by a table of its
scores computed elsewhere (`--pair-scores`, `fixture.PairTable`; the embedding was, and is not used:
[2026-12-23-embedding-score.md](2026-12-23-embedding-score.md), nor where a sighting joins an object:
[2026-12-25-embedding-at-join.md](2026-12-25-embedding-at-join.md)). The rule before is `Store(rule="legacy")` (the replay's baseline).
It runs at the start for a store that has objects, every 60 s (`consolidate_period_s`) and at the end of a replay. The
older id survives and takes the other's sightings, names, views and rays. **What a consumer sees when an id is retired:**
the retired id disappears from `MapObjects` (the whole list is republished; an object absent from it is gone), and the
survivor's `keyframe_ids` now include the retired one's. Ids are never reused: a later object gets a new, higher id.
The store keeps the map `retired id -> survivor` (`Store.retired`; the status counts `retired_ids`). A console that held
the retired id's object selected has to drop it; nothing says which object replaced it on the wire (no schema change was
made).

Status counters added (nothing removed): `merged_by_appearance`, `merged_by_ray`, `merged_by_model`, `merged_by_position`,
`kept_apart_by_appearance`, `tracks_consolidated`, `consolidation_passes`, `consolidation_kept_apart_by_appearance`,
`triangulated` (objects that became triangulated), `triangulated_now`, `appearance_paths`, `consolidation_paths`,
`pair_checks_asked`, `retired_ids`, `views`, `view_bytes`, `rays`, `view_ms_median` (making the crops' features, per
keyframe), `merge_ms_median` (the merge, per keyframe) and in `counts` `views_made`, `views_too_small`. `--no-appearance`
turns all of this off (the old rule).

**5. Object purity, measured (robo-control#99).** A rule is judged by the *objects* it makes, not by the pairs it scored.
`robo/labeller/purity.py` derives them from the hand-checked pairs (`tests/data/consolidation`): a **thing** is the sides
(recorded objects) that S pairs join; two things are **different** only where a D pair joins them (the pairs nobody
compared are *unchecked*, not assumed different; U pairs are left out); the sightings of one side are not compared with
each other (that they are one thing is the earlier replay's doing, not a hand check). Over pairs of sightings from different
sides: **purity** = of the checked pairs that ended in one object, the share that are the same thing; **completeness** = of
the pairs of sightings of one thing, the share that ended in one object; and the objects holding hand-checked sightings
against the number of things. `fixture.summarise` still counts the hand-checked *pairs* (missed, merged) as before; both are
shown. The replay is deterministic on one machine (repeated runs, identical numbers). Its numbers are those of the
machine's CPU architecture: OpenCV's SIFT and colour conversion return other values on arm64 than on x86-64 for the same
pixels, and a map's counts move by one where a pair lies at a threshold. The table is the lab server's (x86-64).

| map | purity before / now | completeness before / now | objects holding checked sightings, before / now (things) | objects holding two different things, before / now | hand-checked pairs missed, before / now | hand-checked pairs merged although two, before / now |
|---|---|---|---|---|---|---|
| map-20261209-204438 | 0.904 / 0.844 | 0.454 / 0.338 | 44 / 52 (37) | 1 / 1 | 7 of 11 / 7 of 11 | 0 of 24 / 0 of 24 |
| map-20261209-233059 | 0.635 / 0.788 | 0.231 / 0.231 | 50 / 51 (34) | 3 / 3 | 5 of 12 / 5 of 12 | 0 of 21 / 0 of 21 |
| map-20261210-001119 | 0.661 / 0.920 | 0.567 / 0.496 | 63 / 70 (37) | 5 / 3 | 8 of 16 / 8 of 16 | 1 of 18 / 1 of 18 |
| map-20261211-163337 (held out) | 0.892 / 0.920 | 0.167 / 0.116 | 48 / 51 (36) | 1 / 2 | 15 of 18 / 16 of 18 | 1 of 20 / 0 of 20 |
| **all four** | **0.712 / 0.888** | **0.427 / 0.361** | 205 / 224 (144) | 10 / 9 | 35 of 57 / 36 of 57 | 2 of 83 / 1 of 83 |

"Before" is `main` at 809610c, "now" the rule with the same-keyframe veto. The trade is stated, not hidden: purity rises by
0.18 over the four maps and completeness falls by 0.07; the objects are 14 more (343 to 357 published). The pairs of
sightings of one thing that the veto keeps apart are pairs the hand checks call one thing and that one keyframe names
twice: one object, one box per keyframe, is the invariant the incremental rule has always kept, and the veto makes
consolidation keep it. Objects are small in number against the pairs
(a few big objects carry most of the weight of the pairs, so a map's numbers move by tenths when one of them is mixed or
cut). `tests/test_consolidation_replay.py` holds each map's numbers as a floor with a margin of 0.03, one table per
architecture measured (x86-64, arm64).

**Which step makes the impure objects** (an analysis replay of the four maps that logs each merge, not part of the tree): of the 11 events that first
put two hand-separated things into one object, 10 were a sighting joining an object at the incremental step (7 by ray, 3 by
appearance) and 1 a consolidation merge. Of the 1183 labelled joins 25 (2.1 %) went to an object of another checked thing
(by ray 13 of 477, by appearance 12 of 706); in 9 of them the sighting's own thing had no object yet, in 16 it did. At the
join the position, the distance to the members, the lateral miss of the ray, the colour and the features say nothing that
separates these 25 from the 1090 joins to an object of the same thing (68 were never compared) (a look-alike next to its twin: position and appearance both agree), and
consolidation, after the fact, had one pair (0.17 m apart, probability 0.99) that nothing separated either. What *is* wrong
in the final objects is a plain contradiction: 38 of 761 objects hold two sightings of one keyframe, which only consolidation
can produce (hand verdicts on those pairs, where there are any: 8 different, 2 same, 24 never compared). That is the cause the
veto removes, and the step that remains (a join of a look-alike) is left to the operator's separate (and to a better scorer:
the 25 are look-alikes). The dated record, with every candidate tried and its numbers:
[2026-12-11-object-purity.md](2026-12-11-object-purity.md).

## Splitting: when later evidence contradicts a merge

`Store.split_contradicted` (after each consolidation pass; `merge.AUTO_SPLIT`) is the purity check of an object's own members.
The one contradiction it acts on is the same-keyframe one: an object that holds two sightings of one keyframe, which no
operator's combine holds together, is two things. Each object keeps its member sightings (`Track.members`: the sighting as
taken, without its view; the views stay with the group whose keyframe they were made from). The first such keyframe's
sightings start a group each, every other member joins the group of the nearest of them (a combine's sightings move as
one, also when that keyframe names them twice), a group that still holds a keyframe twice is cut again; the group with most sightings keeps the id and the others get
new ones (never a reused one), and each is rebuilt from its members (position, rays, views, names, size). With the veto on
it does not fire in the replays of the four recorded maps: 0 splits with no edits (the veto prevents what it repairs). On
those maps an automatic split only ever followed an operator's combine, where a sighting of a combined object had been given to
a bystander and brought it in; placing those sightings by the combine ("Operator edits", below) leaves 0 there too. With the veto off (`coseen_veto=0`) it does: on the four
maps 52 splits give purity 0.831 and completeness 0.291 over all four (before: 0.712 and 0.427), no hand-checked pair merged
although two (before 2 of 83), 39 of 57 missed (before 35).

**The constraint is stored as the operator's separate is**: a pair of sets of sighting refs (`Sighting.ref` = keyframe id and
index, which survive a rebuild; ids do not), the store's `cannot` list (the same tuples also in `Store.auto_cannot`), and on
disk one line per pair of groups in `<state dir>/<map>/splits.jsonl` beside `edits.jsonl` (`splits.py`): `{"op":"split",
"split_id", "time_ns", "reason":"same_keyframe", "keyframes", "from", "ids", "a":[refs], "b":[refs]}`. A rebuild from the history gives the store these pairs
(`Store.set_constraints(must, operator cannot, splits in force)`) before the first keyframe, so the next pass, a restart and
an edit's rebuild do not merge the groups again. Compatible with Combine / Separate / Undo: a **combine outranks** a split
(`SplitLog.cannot` drops a split that a `must` set holds sightings of both sides of, and `EditLog.plan` checks a combine
against the operator's separates only: `Store._blocked(..., operator_only=True)`); a separate is the same shape.

**The operator takes a split back** with `OBJECT_EDIT_UNDO_SPLIT` and its `split_id`. The labeller tells the console of its
splits in `ObjectEditLog.splits` (the objects that hold the parts now, the keyframes that named the object twice, undone or not),
as soon as a pass makes one. The undo is kept as a combine is, a line of `edits.jsonl` with a `must` set: the sightings of the
split's parts, and no others (what their objects took since is placed again by the rebuild; a piece of a part that the operator
or another split in force has cut off since stays off). Dropping the split's `cannot` pair instead would change nothing: the parts share
a keyframe, so the veto keeps them apart, and an object that held both would be split by the next pass. With the `must` set the
parts are one object again and no later pass, edit or restart separates them, until an UNDO of that edit (the split is back, the
objects and their ids as they were) or a SEPARATE. It is refused (`UNKNOWN_EDIT`) for a split that does not exist or is not in force (undone already, or
its parts combined), and (`BAD_REQUEST`) when the parts are not in two objects now or, as a combine is, when an operator's separate in force runs between the objects.

Checked on the four recorded maps (2026-12-18; up to six true combines half way through the run under the earlier rule, which
made five splits on three of them): each split's undo put its parts in one object, with no new split after four more passes, two
restarts, or the last quarter of the run arriving after the undo; the undo of each undo gave the same objects with the same ids.
That holds across a restart too: the objects keep their ids (`ids.json`, "History", below), so the ids an edit took
(`Edit.was`) are those of the numbering the undo finds, and a console that has an object selected by its id still has the same object.
An undo is the operator's word, right or wrong: those splits had cut off bystanders, so undoing them all took purity from 0.962 to
0.663 and from 0.823 to 0.752 on two of the maps, and from 0.918 to 1.000 on the third.

## History: what a restart keeps

`history.py`. With a state directory (`--state-dir`, `$ROBO_LABELLER_STATE`, default
`~/.local/state/robo-control/labeller/<namespace>`; `--no-history` turns it off) the labeller keeps, per map, every
keyframe's sightings (as made), their crops, the model's reply (text), the keyframe message without its picture, the
occupancy it was checked against and the driven line, as append-only files (`poses.jsonl`, `keyframes.jsonl`, `crops/`,
`occ-*.json`) and the numbering of the objects (`ids.json`, below). When a keyframe of a map arrives and the history holds that map, the store is **rebuilt from it before
anything else** (same sightings, same order, same visibility tests) and one consolidation pass runs over all of it: a
restart no longer forgets the map, and a better merge rule is replayed over the stored sightings, a better parser over
the stored replies, with no call to the model. Keyframes the labeller dropped (the queue holds 8) are not in it. A damaged
history is logged and the map starts afresh.

**Ids.** A replay numbers the objects its own way, not as they were numbered when the console was told of them, so the
numbering is kept too: `<state dir>/<map>/ids.json` holds the next id, for each object id the sightings it holds (as refs,
grouped) and the retired ids (`Store.retired`). The labeller rewrites it, through a temporary file moved over the old one, whenever
the numbering changed and before the objects that carry it are published: after a keyframe, after a consolidation pass that
changed something, after an operator's edit has been rebuilt, and after a restore. After the restore and its first
pass the objects take those ids (`Store.adopt_ids` with no hints: the file is the exact state), the retired ids it
holds are kept, and the next id is the one it holds, past every id ever used, so a new object never takes an id that
was used, retired ones included. The ids that `edits.jsonl` names are of the same numbering (those in `splits.jsonl` are
for a reader only: a split made by the first pass after a restart is written with the replay's). A file that
is missing, torn or does not hold what it should is read as no file: the objects then have the ids of the replay, as
a history written before `ids.json` was kept has them, and the file is written from then on. A write that fails (a full disk) is
logged once and tried again at the next change; labelling and edits go on without it.

**Size.** The state directory is bounded across maps: when a map starts, the oldest maps' directories (by their newest
file) are removed whole until at most `history_max_maps` (20) maps remain, the current one counted, and they hold at most
`history_max_bytes` (4 GiB); the current map is never removed. Removal is Python deleting the listed files and
directories one by one under the state directory (never a shell `rm`, never following a link).

## Operator edits: combine, separate, undo

`edits.py`, `schemas/robo_v1.proto` (`ObjectEdit`, `ObjectEditAck`, `ObjectEditLog`; docs/interfaces.md), robo-control#99.
An operator who sees one thing as two objects says COMBINE (two or more object ids; the lowest id survives); one thing
that holds two says SEPARATE (one object id and the keyframes whose sightings leave it; they become a new object and the
two are never merged again); UNDO takes an earlier edit back (an edit id, or the newest in force); UNDO_SPLIT takes back a split the labeller made
itself ("Splitting", above). A console publishes an
`ObjectEdit` on `<ns>/robot/<id>/map/object_edit`; the labeller acts on each (sender, edit_id) once, answers on
`map/object_edit_ack` (`accepted`, a `refusal` code and `detail` in words, the ids the edit made or changed), and
publishes the map's edits, undone ones marked, on `map/object_edits`.

An edit is kept as a **constraint on sightings** (`Sighting.ref`, the keyframe id and the sighting's index in it), not on
ids, because ids change when the store is rebuilt: COMBINE a `must` set (the sightings of the named objects are one
object), SEPARATE a `cannot` pair of sets. The labeller then **rebuilds the store from the history** under the
constraints in force (the same sightings in the same order; the sightings of a `must` set go to one object, before the
others of their keyframe and also when that keyframe names the object twice, so none is left to fall to a bystander; sets that
share a sighting count as one, `splits.join_sets`; the incremental merge and consolidation refuse a pair that a `cannot`
forbids), runs consolidation passes until no pair waits, and
**gives the objects the ids their sightings had** (`Store.adopt_ids`: the lowest old id among those an object's sightings
had, the larger share first; a new object gets a new id, never a reused one; an edit keeps the ids it took from sightings
(`Edit.was`), and its undo gives them back). What a combine joined stays one object whatever comes later. A later sighting
joins it or not by the rule for any sighting, at most one of a keyframe; one that does not is an object beside it, which the
operator can combine too. The rebuild takes about four seconds a hundred keyframes (15.5 s for 405 on mira) and runs on the worker thread, so no keyframe is labelled
meanwhile. An object an edit in force touches is `MapObject.operator_edited`; a combined object lists the ids it took
over in `merged_from`. A combine of two objects that a separate in force keeps apart is refused until that is undone;
without a history (`--no-history`) every edit is refused.

The edits are in `<state dir>/<map>/edits.jsonl` (append-only; an undo is a line of its own), and **each is a
hand-checked pair for the ground truth**: `verdicts.jsonl` gets S (combine: the refs of the combined objects) or D
(separate: the refs of the two parts) with the sender, edit id and time; an undo appends a line that withdraws its edit.
The refs are those of `tests/data/consolidation`, so the lines can be added to that fixture. The map archive
(`robo.maps`) follows `map/object_edits` and keeps the log in each snapshot's meta (`object_edits`, one dict per record;
`robo.maps compare` ignores it), and the objects there carry `operator_edited` and `merged_from`.

**The console** (Map tab, `robo/console/objectedits.py`, [console.md](console.md#editing-the-objects)) is the operator's end:
it selects, sends the `ObjectEdit`, waits for the ack with every edit action off, and shows what the labeller publishes. It
never changes an object itself.

**What a rebuild costs, and the lock.** `_rebuild` replays every keyframe of the history through `Store.add_keyframe` and
runs a consolidation pass. On the held-out map (150 keyframes with 628 crops, the fixture holds no more of it) it took
5.3 s of wall time on a loaded machine (load average 40 to 56), 4.4 to 5.0 s of it in `History.restore` (each crop's JPEG
read again and its features extracted, 1.7 s; the matching, homographies, 1.8 s) and 0.9 s consolidation. It no longer
holds the service lock for that: under the lock it takes what it needs (the constraints, the id map, the retired ids,
`History.marker()`, the keyframes and poses written so far); **outside** the lock it builds the new store (`restore`,
`consolidate`, `adopt_ids`); under the lock again it swaps, if the history's marker is unchanged and the store is the one it
started from. If a keyframe was labelled meanwhile (the marker moved), the build is done again from the longer history (up to
three times), so no sighting is lost; a second edit waits in the edit queue (the worker thread handles one thing at a time) and
sees the first one's result. While it runs `status()` says `"state": "rebuilding"` and `"rebuilding": true`, and the
consolidation pass of the 30 s loop leaves that robot's store alone. The tiles callback, `status()` and the publication of the
objects go on meanwhile (the worker thread still labels nothing). The crops' features are kept in `History` (`record()` keeps the live
view, `restore()` finds the rest once and keeps it), so a rebuild no longer extracts them: 3.0 s for the same 150 keyframes.
246 keyframes would take about 5 s by proportion (not measured).

## Joined maps: the objects of both

`joined.py` (rover-bot#164). A join of two saved maps ([interfaces.md §10](interfaces.md#10-driving-a-robots-mapper-explore-new-map-save))
makes a new map with a new id: A's stations and keyframes under their own ids, B's with an offset added, every station at a
pose solved again. The mapper announces a keyframe once, when it is taken, so on a joined map it announces none of A's or B's:
all that comes is the station graph (`map/stations`, at the mapper's start and every 30 s). The labeller follows it, and when it
names stations none of whose keyframes the labeller was told of on this map, it looks whether they are those of maps it has a
history of, and carries what it has of them into the joined map's history. No keyframe is asked of the model again.

**Which maps, and which ids.** Nothing on the bus says what a map was joined from, and nothing needs to: a join keeps every
station's `stamp_ns` and every keyframe's `capture_ns` to the nanosecond. A kept keyframe was taken at the station with the newest
stamp before its capture, and the ids then differ by two offsets, the same for the whole map (`joined.match`). The offsets are
taken only when one pair of them fits more than half of the map's station keyframes and no other pair fits as many; otherwise the
note says that the map could not be placed. A map gone on with after the join holds any number of keyframes the graph does not, all
taken later than those it does: more than half of its keyframes up to the last one that fits is then enough, at three stations or
more. What it got later is not carried, also where its ids or its times are those of the other map's stations. A join of a join, a map id cut to 64 characters or chosen with `slam-join --id`, and a
join loaded days later are found the same way. On the recorded maps of 2026-12-11 and 12-12 (put into a made-up join, crops left
out) the offsets fit every one of their 293, 251 and 221 station keyframes.

**What is carried**, into the joined map's directory and in the format of any history, so that a restart, an edit and the next join
need nothing special; A's and B's own directories are only read:

- *the sightings*, each moved with its station: the station's pose in the joined map, times the inverse of the pose the keyframe
  was announced with. That takes in the join's transform, how its solve bent the map, and any correction since the keyframe
  was taken. The position, the bearings, the camera's place and the crop's bearing move; the crops and the model's replies are copied;
  the occupancy grid a keyframe was checked against stays as it was drawn, with the robot's pose in it (`occ_at`);
- *view keyframes* (`station_id` 4294967295), which a join does not keep, move with the station keyframe nearest in time. They keep
  their id plus the offset; past the source's last station that id belongs to the joined map's next new keyframe, so they get one from
  900000000 on;
- *the driven line*, with no line drawn from the end of one map to the start of the next, nor past a pose that is left out (`gap`).
  The pose of a keyframe that was never labelled has no time to check, so it is carried only up to the map's last station that has a
  labelled or waiting keyframe: the ids after that one are the next map's;
- *the operator's edits and the labeller's splits*, on the new sighting refs. An edit keeps its sender and id, so a console can undo
  it on the joined map; a split gets a new number. An edit undone before the join stays undone. (There is no edit that renames an object.)
- *the object ids*: the first map's objects keep theirs, the next one's go above them, and an object that both maps saw keeps the
  first map's (the other is in `Store.retired`).

`joined.json` in the directory says what came from where, with the offsets. `verdicts.jsonl` is not carried: its lines are about A and B.

**Then the consolidation.** The replay keeps the maps apart (`merge.Store.blocks`): a keyframe of A neither joins nor misses an object of
B, so each map's objects come back as that map had them (on the recorded maps, with the poses unchanged, to within one object of
about 250). What is one thing in both is decided by the ordinary consolidation passes over all objects, at `MERGE_P`, not by the
looser rule for a single sighting: a wrong merge costs more than a duplicate. So two sightings of one thing with no usable crops can
stay two objects until it is seen again or the operator combines them. Keyframes taken on the joined map afterwards have a say
about every object. The store's bound of 300 objects is per map carried.

**When A's edits and B's disagree.** They cannot contradict each other outright, because each is about its own map's sightings. If A's
operator made one object of what B's keeps two, both hold: A's sightings stay one object, B's two parts never share one, and A's object
can take in one of B's two but not the other. Nothing is dropped; the operator sees both edits in the list and undoes the wrong one.
An edit loses sightings only where they were made on keyframes the joined map does not hold (map B gone on with after the join); it
holds for the rest, and the note names it.

**A side that is missing.** A map the labeller was not running for, or whose history has been removed (the 20 newest maps are kept),
has no records. The log and a `session/note` then say which of the joined map's stations nothing is known of. The rest is carried,
and the map is labelled like any other. The keyframes of those stations are then asked of the mapper and labelled ("Keyframes
nobody announced", below); with a mapper that does not answer, what was seen only from there appears when it is seen again.

**Keyframes still waiting.** With JOIN_AND_CONTINUE the last keyframes of B are often still in the queue. The rover serves the pictures
of the map it is on, by keyframe id, so B's id would now fetch another picture: a waiting station keyframe is asked under its new
id, map and pose, and a waiting view keyframe, whose picture is not in the joined map, is dropped (`dropped_not_in_join`). An operator's
edit that waits is made before the graph is looked at, on the map it names, and is then carried with it.

**When it is cut short.** Each file of the joined map is replaced whole, `poses.jsonl` last. After a crash or a full disk the next graph
(within 30 s, or after a restart) finds stations without a pose and the carrying is done again: carried lines without a pose are made anew,
and edits and splits already written stay. No map is removed from the state directory while a graph waits, is being looked into, or could
not be carried; the pruning is done afterwards.

**What it needs of the mapper** (rover-bot `map_join.hpp` and `main.cpp` do all of it): `Station.stamp_ns` and `Keyframe.capture_ns` kept through a save, a
load and a join; one offset for all station ids of a map and one for all its keyframe ids; the station graph published after a load,
with `keyframe_ids`. Carrying needs a history and the crops' matching: with `--no-history` or `--no-appearance` a joined map starts empty.

## Keyframes nobody announced

`old.py` (rover-bot#164). The mapper announces a keyframe once, when it is taken. One that was announced before a restart and never
labelled, that was dropped from a full queue, or that was taken in a map this one was joined from, is not announced again. The
station graph names it, and the labeller asks the mapper for it (a query on `map/keyframe`, [interfaces.md](interfaces.md) §9).

- **When.** For the map the rover's `map/status` names (at most 10 s old), when its graph names keyframes that are neither labelled
  nor waiting; only after anything to carry into the map has been carried; at most every 5 minutes for a map (`reask_s`). The
  worker thread asks when nothing else waits; a live keyframe that comes meanwhile waits for the answer, 10 s at most.
- **Behind the live ones.** They are kept apart from the queue, so `--queue` does not bound them and they push nothing out of it. One is
  taken only when no live keyframe, edit or graph waits: a live one waits at most for the one in hand. First a station with nothing
  named, then by id. A map of 600 at 4 s each is 40 minutes of the GPU, so this is done between 07:00 and 21:40 only (`old_hours`): the
  same card trains at night. Live keyframes are labelled at any hour.
- **The right picture.** The rover serves the pictures of the map it is on, by id. When it leaves the map, those that wait are
  dropped (`old_dropped_left_map`), and asked for again when it is back or in a map that one is joined into. A label is kept only
  if a status that came after the picture was fetched still names the map (`old_not_sure_of_map` counts the others).
- **Giving up.** One without a camera or a picture address, one left out of three answers, and one whose picture failed three times
  (tried again after 1 and 2 minutes, behind the others) are given up until the labeller restarts. While the model is down
  nothing is given up; one that keeps failing while others are answered is. While pictures may not be sent, none is tried.
- **A mapper that does not answer** (one from before the query) is logged once and asked again every 5 minutes; all else goes on.

Only station keyframes are covered: the graph does not name view keyframes. It needs the history and the crops' matching, as the
carrying does: not with `--no-history` or `--no-appearance`. The status has `old_keyframes` (`waiting`, `given_up`) and the counts
`rover_asked`, `old_told` and `old_labelled`; the backlog and `MapObjects.keyframes_waiting` include them.

## Clutter, the driven line, and what the map contradicts

`merge.py`, `placement.py` (robo-control#99, [the measurement](2026-12-10-labeller-placement.md)).

- **Clutter** (names whose head is cable, tag, paper or tape): in one keyframe, clutter of one kind within 0.6 m of one
  already taken is the same thing (the better placed one stays; a long cable is boxed in pieces), and at most three of a
  kind are taken from a keyframe (`clutter_joined`, `clutter_capped`).
- **The driven line.** The service notes the pose of every keyframe it is sent (also those it drops), and the line the
  rover drove is the segments between consecutive poses less than 1.2 m apart, and the poses. A sighting whose position is
  within 0.20 m of it is moved along its own bearing by up to twice its range sigma (at least 0.3 m) to the nearest
  position that is not (`snapped_off_path`), else refused (`rejected_on_driven_path`). An object the line later runs
  through (the line grows) is held back from `MapObjects` while it does (`suppressed_on_driven_path`; it keeps its id
  and comes back if its position moves off the line, `restored_off_driven_path`).
- **Walls.** A range that runs through a wall is clamped to it (Placement, above).
- **Not done: pose corrections.** Placed objects are not moved when the station graph is corrected. On this map no station
  ever moved (345 keyframes: the corrected pose equals the announced one, to the millimetre; no loop closure and no marker
  fix on the bus), so the measurement does not support the work; it will when a map is corrected. It needs each sighting
  kept with its keyframe's pose and `map/stations` followed.

## Failures and the queue

One request is in flight. **Every keyframe the labeller is told of waits its turn** (`queue_max`, 400 by default: past it
the oldest waiting one is dropped and counted, `dropped_queue`); the picture stays in the keyframe mirror, so nothing is
labelled in a hurry and nothing is lost to the model being slow. The next keyframe is chosen to **cover the map first**:
the first keyframe of the newest station if no keyframe of that station is named yet; then, for each station with none
named, newest station first, its first keyframe; then the rest, views among them, oldest first; keyframes of an older map come last. The
labeller carries on after the run ends until the backlog is empty (`max_age_s` is now effectively off). The backlog is
reported: `status()["backlog"]` (`waiting`, `named`, `seconds_per_keyframe`, `eta_s`) and, on the wire, `MapObjects.
keyframes_waiting` and `keyframes_named`. A keyframe named before a restart (it is in the history) is not named again, and one that
waits already or is being labelled is not queued again (`already_waiting`).
If the model or its endpoint fails (unreachable, a status other than 200, a reply
that is not Ollama's, a timeout), the service does not crash: the status says `failing` with the error, a `session/note`
from `labeller` says so once, the same keyframe is asked again after 2, 4, 8 ... 60 s, and a second note says when the
model answers again. A keyframe whose JPEG cannot be fetched is dropped after three tries (`dropped_image`); one older
than `max_age_s` is dropped (`dropped_stale`; off by default); one without a usable camera, `image_url` or `pose` is
refused (`bad_keyframes`): nothing seen in it could be placed.

The status (a JSON line in the journal every minute and on a change of state; `Labeller.status()`) has the state
(`idle`, `working`, `failing`), the queue length, the last error, the counts (`received`, `labelled`, `dropped_*`,
`model_failures`, `truncated_replies`, `malformed_replies`, `unplaced`, `placed_floor`, `placed_floor+map`,
`placed_map-ray`, `objects_seen`), the refusals by reason, the median seconds a request took, the number of objects and
the two name counts. There is no schema message for it: robo-control's schema has none for services, and this is not
worth one yet.

## The GPU

The card is shared (the camera watcher's `qwen2.5vl`, the night's training). `qwen3.5:ctx96k` bakes in a context of
98304 and holds 8.5 GB at it. The labeller's prompts are short (about 550 tokens with the image, and a reply is capped
at 1500), so it asks Ollama for a smaller context. Measured on the lab server on 2026-12-06 with the benchmark's 15
frames through the service (`tests/test_labeller_live.py`, nothing else on the GPU):

| `num_ctx` | GPU memory held by the model | seconds a frame (median, 14 after the first) | replies identical to the 98304 benchmark's |
|---|---|---|---|
| 8192 | 6.7 GB (6668 MiB) | 3.9 | 15 of 15 |
| 16384 | 6.8 GB (6820 MiB) | 4.3 | 15 of 15 |
| 98304 (baked in) | 8.5 GB (8481 MiB) | 3.9 | 15 of 15 (the same replies) |

The weights are most of it (5.6 GB) and the cache grows slowly (150 MiB from 8192 to 16384), so a smaller context buys
almost nothing and was not tried. The setting is **8192**: the smallest of those tried that leaves every answer
unchanged. If another client has loaded the model at its own context, Ollama reloads it at 8192 for the labeller's first
request, a few seconds. The camera watcher's `qwen2.5vl` (6.5 GB) is left alone, but the two do not fit the 12 GB card
together (6.7 + 6.5 GB), so Ollama unloads one to load the other whenever both are asked for: each then pays a reload
of about 3 s. The labeller's `keep_alive` of two minutes keeps its model off the card when no keyframe has come.

When the labeller stops, it unloads its own model (`keep_alive 0`) and nothing else. While it runs, the model leaves the
GPU two minutes after the last frame.

## What the labeller needs from a keyframe message

For the sender of `robot/<id>/map/keyframe` (rover-bot's `roverslam`, which publishes no keyframes yet). The message is
the schema's `Keyframe`; this is what each field must be.

| field | needed |
|---|---|
| `map_id` | non-empty, the frame the poses and tiles are in; constant while the map's frame is. A new id is a new map: the labeller drops its objects. The same id on `map/tiles`. |
| `id` | rising within the map, never reused: objects list the ids they were seen in (`keyframe_ids`). |
| `pose` | the robot's map-frame pose (x, y in m, yaw in rad, counter-clockwise) at the exposure, as it was then. |
| `pan_rad` | the head's pan relative to the body, counter-clockwise, 0 = straight ahead, at the exposure. |
| `capture_ns`, `capture_clock` | the exposure start, on UTC (or unspecified, read as UTC). `BOOT` is read as unusable and the labeller's own clock is used instead. |
| `camera.width`, `height` | the size the intrinsics are for (the rover: 648 x 486). The JPEG may be another size of the same shape: the intrinsics are scaled by its real size. |
| `camera.fx`, `fy`, `cx`, `cy` | pinhole, in pixels at that size; positive focal lengths. The rover: fx = fy = 632, cx = 324, cy = 243. Lens distortion (`distortion*`) is ignored: the image should be rectified or the distortion small. |
| `camera.mount_x_m` | the optical centre forward of the robot's origin, at pan 0; the head's pan axis is taken to pass through it. |
| `camera.mount_height_m` | the optical centre above the floor, positive. The rover: 0.165. |
| `camera.mount_pitch_rad` | the camera's pitch below the horizontal, positive down, at pan 0 and level body (a roll or pitch of the body is not corrected). The rover: 0. |
| `image_url` | an `http://` or `https://` URL a GET of which returns the **full-size** JPEG of that exposure (half size finds fewer objects, measured), at most 8 MiB, reachable from the lab server (a name that the lab server resolves; `rover.local` must), and kept for as long as a keyframe may wait: up to 15 minutes. Three tries about 5 s apart are made. |
| `map_revision` | the map revision the pose was in; used as `MapObjects.revision` when the labeller holds no tiles of that map. |
| `station_id` | the station it was taken at (4294967295: a view keyframe, at none): what establishes an object, what is labelled first, and, with `capture_ns`, how a joined map's keyframes are recognised ("Joined maps"). |
| `header` | not used. |

Rate and quality: a few keyframes a minute (the model takes about 4 s each; more than 8 waiting and the oldest is
dropped). A frame taken with the head still: a motion-blurred frame is named worse. A keyframe is worth sending when it
shows floor to the horizon, since the distance of an object comes from where it meets the floor.

The occupancy layer of `map/tiles` (as `MapMirror` reads it) lets the labeller check distances and place what does not
touch the floor; without tiles placement is from the floor alone.

## Simulators

A simulated rover's mapper keeps keyframes like the real one (rover-bot `robo/robot.json`, `launch.sim`: `roverslam
--http-port {port:keyframes} --keyframe-host 127.0.0.1`), and its bus is its own (a namespace of its own, scouting off), so
the labeller service, which follows the lab bus, never sees them. `robo.launch --sim --labeller` (or
`ROBO_SIM_LABELLER=1` in its environment) starts a labeller of its own on the simulator's bus, after the stack, with
`--robot <id> --no-history` (nothing kept after the run) and this module's settings from the environment (`OLLAMA_HOST`,
`ROBO_LABELLER_MODEL`, ...; `--extra labeller=ARGS` adds more). It is a helper: when it ends (a refused endpoint, say)
the launcher says so and the simulator runs on. The lab simulator service gives every simulator one (`--labeller` in
its unit, the lab server's own Ollama and model); a console's local simulator has one only when asked, since a machine
without the model (the Mac) would only log failures; to label a Mac's local simulator with the lab server's model,
`ROBO_SIM_LABELLER=1 OLLAMA_HOST=http://mira:11434`. The pictures are renders of the simulated room, not camera pictures.
`tests/test_sim_parity.py` checks the whole path on a lab simulator against a fake Ollama: a keyframe arrives, its picture
is fetched at the simulator's host, and the object the fake names is on the simulated map.

## Installing the unit

On the lab server as `claw`, in the main checkout, once this has landed:

```
cd ~/code/robo-control && git pull --ff-only && make proto
tools/lab_services.py render /tmp/lab-units                 # the filled-in units; nothing is installed
cp /tmp/lab-units/robo-labeller@.service ~/.config/systemd/user/
systemctl --user daemon-reload && systemctl --user enable --now robo-labeller@robo
journalctl --user -u robo-labeller@robo -f                  # "labeller: following ..." then a status line a minute
```

`make lab-services` installs this one together with every other lab unit and restarts them all, the logger service
included, which ends the open session; the lines above add only the labeller. Needed: Ollama on `127.0.0.1:11434` with
`qwen3.5:ctx96k` (it is there); `~/.local/bin/protoc` (the unit runs `make proto`); in `~/.config/robo-control/lab.env`
`ROBO_ZENOH_CONNECT=tcp/<rover>:<port>` if multicast does not reach the rover from the lab server. A console that
reaches the lab server by `ROBO_LAB_SERVER` needs `tcp/<lab server>:7451` in it besides 7449 and 7450 to see the
objects. Another model or endpoint: `~/.config/robo-control/labeller-robo.env` with `ROBO_LABELLER_MODEL`, `OLLAMA_HOST`,
`ROBO_LABELLER_NUM_CTX`.

## Tests

`tests/test_labeller_placement.py`, `_reply.py`, `_merge.py`, `_service.py` run in the gate, `_joined.py` (joined maps, on
synthetic ones), `_old.py` (keyframes nobody announced, with a fake bus, fetch and model) and `_purity.py` (the measure
of the objects, the split and its log on small cases; the replay floors for purity and completeness are in
`test_consolidation_replay.py`). The service tests replay the
benchmark's recorded replies (`~/rover-data/vision-bench/2026-12-06`, `$ROBO_LABELLER_BENCH`; skipped, saying so, where
it is absent) through a stub Ollama and the fake map publisher to the console's `MapModel`. `tests/test_labeller_live.py`
runs the benchmark's 15 frames through the service against the real Ollama and its GPU (`ROBO_LABELLER_LIVE=1`; never in
the gate). `tests/test_labeller_views.py` (in the gate) tests the view matching on synthetic geometry and textures: two
and three views triangulate to within 0.15 m and 0.12 m, two objects 0.4 m apart seen from four places stay two, a pose
0.2 m and 5 degrees off still merges the object and not its neighbour, ids survive consolidation and are not reused.

`tests/test_labeller_clutter.py` (in the gate) tests the wall clamp, clutter joining and capping, the driven line (a
sighting slid off it or refused, an object it later runs through held back and restored), established against
tentative (keyframes, stations, clutter, a sender that gives no stations), the colour exemption, and replays 30
keyframes of map-20261210-222933 from `tests/data/labeller_map-20261210-222933_slice.json` (the model's replies, the
poses and the occupancy as text; no pictures) through `Labeller.label`.

`tools/labeller_replay.py` replays a map's keyframes through `Labeller.label` offline: a map the lab server keeps
(by default: `MAP` or `--archive-map MAP`, the map archive's `Keyframe` messages and its newest `saved` snapshot's occupancy, else the newest
snapshot's, `MAP@N` for snapshot N, with the pictures from the keyframe mirror; [recording.md](recording.md#map-archive)),
or, only when named, a copy of the rover's map store (`--map DIR`: `objects/kf-N.rvkf` and `.jpg` in `~/rover-data/maps/<map_id>/`; `--pulled DIR` for pictures the mirror lacks; the output says what came from such a copy, the fallback until `pull-maps` goes), the
two giving the labeller the same keyframes, once with the old rule and once with the new, with
the model's replies cached under `~/rover-data/labeller-replay/cache` and no model request between 21:45 and 07:00. It
writes per-map JSON (objects, counts per name, objects on the driven path and on free cells, the status counters, the
cost per keyframe) and contact sheets of every merged object's views. Run it with the main checkout's interpreter:
`PYTHONPATH=<worktree>:<worktree>/build/gen/py <main>/.venv/bin/python tools/labeller_replay.py <map> ...`.
Results of the first replay: [2026-12-09-labeller-view-matching.md](2026-12-09-labeller-view-matching.md).
