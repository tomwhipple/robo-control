# Labeller: why the map was a mess (robo-control#99), 2026-12-10

Part of #99. The owner, looking at a 30-minute map of one room (about 17 m2 of floor): "This map is a real mess ... is it
bringing in previous runs?" It is not: the map id is new and the labeller's counters start again with a new id. The
rules that came out of this are in [labeller.md](labeller.md) ("Established and tentative", "Clutter, the driven line,
and what the map contradicts", "Placement").

## What was measured

**The live result**, `map-20261210-222933` in the map archive, snapshot 11 (59 stations, 175 objects) and the lab
session's bus recording (325 keyframe announcements, 390 `MapObjects`). Objects per station: 52 after 7 stations, 95
after 18, 125 after 29, 175 after 59 (7.4 at the start, 3.0 at the end, never levelling off). Of the 175: 46 named in a
single keyframe (26 %), 70 at confidence 0.41 or less. 41 within 0.15 m of the line through the stations (driven
over), 47 with a sight line from a keyframe that crosses two or more occupied cells before it reaches them, 34 more than
0.3 m from any free cell (27 more than 0.5 m); the median footprint's long side is 0.22 m, 12 are over 0.6 m. 139 have
another object within 0.3 m. The ten commonest names (nearest other object of the same name, median; how many have one
within 0.5 m): cable 37 (0.25 m; 29), box 19 (0.35; 16), bin 17 (0.40; 14), board 11 (0.69; 4), cabinet 10 (0.88; 0),
bag 9 (0.71; 0), chair 7 (0.79; 0), appliance 7 (0.47; 4), tag 5 (1.13; 2), book 5 (0.78; 0).

**No pose corrections happened on this map.** The station poses never changed after the keyframes were announced (345
keyframes, 69 stations, 95 `MapStations`: the corrected pose is the announced one to the millimetre). The drift is in
the odometry itself, not in a later correction, so re-placing objects when stations move would not have helped here and
was not built.

**The model's raw answers were not kept** (the journal logs only status lines, and the replay cache holds the earlier
maps). They were asked again for the first 60 keyframes of the map (12 stations, keyframes 0 to 59), the same model
(`qwen3.5:ctx96k`, Ollama on mira, `num_ctx` 8192, temperature 0, seed 42), one at a time with a pause of 4 s between
requests while the live labeller was working, 60 requests in all, about 9 minutes, before 21:45. They were replayed
through `Labeller.label` as the service does (`tools/labeller_replay.py`'s harness; the newest occupancy tiles stand in
for the tiles of the moment, which is kinder than the live service had it). The replay is not the live run (116
objects after those 60 keyframes where the live service, which drops keyframes when its queue is full, had about 80
after the 64th), but it is the same code on the same pictures. Scripts: `build/an/` in the working tree (not
committed: scratch).

### The 60 keyframes, before

423 detections (7 a keyframe), 410 placed (184 from the floor distance, 139 with the map's help, 87 on the map's first
occupied cell). 116 objects published, 9.7 a station; 34 named in one keyframe only; 17 within 0.15 m of the driven line
(49 of the 410 placements are); 15 behind a wall by the sight-line test (51 of the placements). Range: median 0.93 m, 90th percentile 1.58 m.

**The range error.** Take the objects that have three or more sightings, the median of their single-view positions, and
each sighting's offset from it along and across its own bearing: along the ray rms 0.25 m (under 1.5 m, 227
sightings) and 0.47 m (1.5 to 2.5 m, 21), across 0.15 m and 0.17 m. Along the ray the scatter is 1.7 and 2.7 times the
scatter across it, twice what placement states (0.12 m at 1 m): the objects are strung along the viewing ray, and the
fixed gate did not know.

**The duplicates.** 198 pairs of objects with the same name within 1 m of each other. What kept each pair from being
one (a pair can have several of these): the placement difference outside the 3.5 sigma gate, 114; the two objects were
named in one and the same keyframe (two boxes of one picture), 71; the colour objection to a merge the geometry and
names allowed (35 of the pairs inside the gate, some 3 cm apart: a cable's crop is mostly the floor behind it), 35;
crops that said "different", 38.

**What a person sees in them.** Twenty pairs, sampled at random (seed 7) from the pairs of one name within 1 m, with
both objects' crops (`build/an/out/base-new-pairs-0N.png`), looked at one by one: 4 are the same thing for certain (a
cable 10 cm from its twin; the DigiKey box seen from two stations, matched by 12 features and kept apart by its 0.8 m;
...), 4 probably (piles of papers on one desk, an appliance), 2 cannot be told, and **10 are different things**,
six of them an object the model named "cable" or "door" that is not one (a backpack, a blank sheet, a dark blob, a
pair of legs). So half of what looks like duplication is not: it is the model calling different things the same name, or
inventing; merging harder does not help with those, it would join different things.

**Which cause dominates.** Of the objects that are wrong, not one thing: (1) the model's noise and invention, and one-off
sightings, are the largest single share (a third are named once; half the sampled "duplicates" are not duplicates); (2)
the placement error being larger than the merge gate, for the real duplicates; (3) objects that are parts of bigger things
(a cable per segment, 71 pairs from one picture) and (4) the appearance check's colour objection keeping true matches
apart (35 pairs, nothing else against them). Name variation was not it: the labels of one thing ("bin", "trash bin",
"plastic bin", "basket"; "cable", "cables") were already one name to the head-noun rule, and the near pairs whose
names do not agree (283 of the 341 pairs within 0.4 m) are different things (a fire extinguisher and a fan, a tripod
and its camera, a desk and a cable under it). The synonym table gains a few words (cord, document ...) for the cases the
rule did not know.

## What changed

| | |
|---|---|
| single-view range sigma | placement's, doubled (at least 0.10 m); pose drift 0.12 m |
| colour objection | ignored for clutter and where the positions agree to within 1.5 sigma |
| features match reach | 1.3 m (0.9 m at 12 to 14 inliers), was 1.0 and 0.7 |
| names | cord, wire, lead = cable; document, envelope, magazine, sheet, note = paper; sticker, label = tag; sofa = couch; rack = shelf |
| clutter | one thing within 0.6 m in one keyframe; at most 3 of a kind from a keyframe; established at 3 keyframes |
| a wall in front of the floor range | the range stops at the wall (`floor+wall`), the footprint ends at its face |
| the driven line | a sighting within 0.20 m of it slides along its bearing off it, or is refused; an object it later runs through is held back |
| established / tentative | 2 keyframes from 2 stations (clutter 3); tentative published with confidence at most 0.4, established from 0.5 |

## After, on the same 60 keyframes

| | before | after |
|---|---|---|
| published objects | 116 | 75 |
| established (the rule above applied to the before objects too) | 41 | 47 |
| tentative | 75 | 28 |
| objects per station, all / established | 9.7 / 3.4 | 6.2 / 3.9 |
| named in one keyframe only | 34 | 18 |
| within 0.15 m of the driven line | 17 | 0 |
| sight line crosses a wall | 15 | 11 (4 established) |
| more than 0.3 m from any free cell | 1 | 0 |
| pairs with the same name within 0.5 m | 76 | 8 (4 among the established) |

| name | before: n, nearest same name (median), within 0.5 m | after, all | after, established only |
|---|---|---|---|
| cable | 33, 0.25 m, 28 | 10, 0.62 m, 3 | 5, 0.63 m, 2 |
| box | 11, 0.69, 4 | 10, 0.52, 4 | 6, 0.90, 0 |
| bin | 8, 0.47, 4 | 5, 0.42, 4 | 5, 0.42, 4 |
| paper | 8, 0.18, 5 | 3, 0.72, 0 | 1 |
| tag | 7, 0.81, 2 | 4, 1.51, 0 | 0 |
| cabinet | 6, 0.81, 0 | 4, 1.28, 0 | 3, 1.28, 0 |
| appliance | 5, 0.52, 2 | 4, 0.31, 2 | 2, 2.68, 0 |
| extinguisher | 4, 0.39, 2 | 3, 0.59, 0 | 3, 0.59, 0 |
| board | 4, 0.53, 2 | 4, 0.40, 2 | 3, 0.26, 2 |
| bag | 4, 1.02, 0 | 3, 0.88, 0 | 3, 0.88, 0 |

I looked at every one of the 47 established objects (`build/an/out/after3-established-0N.png`: a row of crops each): about
40 distinct things by eye; the duplicates left are a DigiKey box that stays three objects (two of them may be two boxes), a
fire extinguisher that may be two or three, and an appliance named "speaker" beside the same appliance. 47 against about
40 is within the factor of 1.5; 116 was 2.9 times. The pictures: `build/an/out/before.png` (every object drawn alike, as
the console did) and `build/an/out/after3.png` (established in orange with names, tentative in blue).

## What is not fixed

- The model naming a backpack "cable": two sightings of it from two stations make it established. A better prompt or a
  second look is the way, not merging.
- The 59-station map as a whole was not replayed (answers for 315 keyframes would have meant 315 requests): the numbers
  are for the first 60 keyframes, where the live service had 80 published and this replay had 116.
- Objects against walls are placed at the wall's face; 4 established objects still have a sight line crossing the wall
  by the test (a thing behind another thing).
- Footprints of wide boxes at range are wide (a "board" of 2 m).
