# Labeller: matching views of one thing (robo-control#99), 2026-12-09

The owner, watching the live map: "shouldn't there be an image matching step to consolidate various views of the same
thing into a single object on the map?" The rule is in [labeller.md](labeller.md), "Seeing the same thing twice".

## What was replayed

Three maps copied from the rover, 750 keyframes in all (JPEG and pose from `objects/kf-N.rvkf`, the newest revision's
occupancy tiles, camera 648 x 486, fx = fy = 632, height 0.165 m, 0.13 m ahead of the pose, pitch 0), through
`Labeller.label` with `qwen3.5:ctx96k` at `num_ctx` 8192 on mira's Ollama (742 requests, about 51 minutes, shared with the
live service; replies cached, so the second rule asked nothing). Everything was done before 21:45. The occupancy of the
*newest* revision is used for every keyframe (the live service has the tiles of the moment), and map-20261210-001119 grew
while it was being copied (135 keyframes when first listed, 405 replayed).

| map | keyframes | rule | published objects | driven over | on free cells | on occupied | same-kind pairs within 0.4 / 0.7 m | objects with 5+ sightings |
|---|---|---|---|---|---|---|---|---|
| 20261209-204438 | 190 | old | 139 | 13 | 58 | 28 | 55 / 154 | 82 |
| | | new | 132 | 12 | 75 | 19 | 39 / 124 | 68 |
| 20261209-233059 | 155 | old | 137 | 19 | 73 | 29 | 48 / 137 | 59 |
| | | new | 124 | 13 | 60 | 25 | 30 / 75 | 49 |
| 20261210-001119 | 405 | old | 220 | 56 | 143 | 49 | 159 / 389 | 119 |
| | | new | 205 | 46 | 138 | 39 | 155 / 319 | 105 |

"Driven over": the centre within 0.15 m of the polyline of the keyframes' poses. "Free": the newest occupancy tile says
log-odds below 0 at the centre. Counts per name, old to new, the largest: map 1 cable 30 to 33, box 25 to 20, bag 15 to
12, bin 12 to 9, chair 10 to 6; map 2 cable 32 to 27, box 26 to 18, chair 10 to 8; map 3 cable 61 to 59, box 30 to 23, bin
24 to 17, chair 18 to 11 (full lists in the JSON under `~/rover-data/labeller-replay/final/`).

So the new rule removes 5 to 10 % of the published objects and 20 to 45 % of the near same-kind pairs at 0.7 m (not on
map 3 at 0.4 m: 159 to 155), and puts fewer of them on the driven path (-1, -6, -10). It does not make the map small:
more than half of the objects have five or more sightings, so they are not noise, and the cluttered shelf of boxes and
the cables (59 to 61 "cable"s on map 3 after 405 keyframes) are the same thing seen from places the position cannot
tell apart. The objects on free cells went up on map 1 (58 to 75): an intersection of rays is the object's centre, the
old placement was the occupied front face the sonar and camera drew.

## The contact sheets, looked at by eye

`~/rover-data/labeller-replay/final/<map>/contact-NN.png` (a row per merged object: its views) and
`near-duplicates-NN.png` (pairs of one kind within 0.6 m). I read the first two sheets of map 1 (27 rows) and the first
two of map 2 (about 24 rows) and a near-duplicates page of each; I did not read the rest (map 1 sheets 3 to 9, map 2 sheets
3 to 8, all 14 of map 3). Of those 51 rows about 14 had a wrong merge, two different things in one object (a red-label
box with a yellow-sticker box, a wooden cabinet with a filing cabinet, a wire rack with the plastic bin beside it, a
"cardboard box" row with a green box and a plain brown one), about 27 %, mostly on the shelf of boxes at (1.0 to 2.2, 0
to 1.3) where things are within 0.3 m of each other, and the cables. After lowering the neutral colour limit from 0.6 to
0.45 the first sheet of map 2 lost two of its wrong rows and no published object count moved by more than one. Duplicates
that remain (read off the near-duplicate pages): the tripod twice (0.7 m), a chair twice, the single sighting of a box
beside the well-seen one, and several "cable"s. Why a pair is not merged is often the co-seen rule (two objects named in
one keyframe are never joined, so a thing the model names twice in a frame stays two). I did not measure the old rule's
wrong merges (it keeps no crops to look at), so I cannot say the new one has fewer; it has the same kind, and the
position-only rule had no way to avoid them.

## Which path decided (counts per candidate looked at, all three maps)

Features said same 2420 times, different (no inlier, near viewpoint, colours apart) 1450 times; the colour fallback said
different 2718 times, similar 3809 times; 12 520 comparisons were neutral (no near viewpoint or poor texture) and went to
geometry and names; 92 had no crop. The merges: by appearance 1780, by ray (geometry and names, appearance silent) 1562,
by position 0, by the model 0 (off). Kept apart by appearance 1267. Consolidation: 18 pairs merged in all, out of
about 3100 pair comparisons (the sightings' own rule catches nearly all of them first). Triangulated: 291 objects became
triangulated.

Measured on the keyframes before the thresholds were set (62 to 66 keyframes of map 1): of pairs the old rule had merged
(probably one thing), 52 % had 12 or more SIFT inliers from one viewpoint, 34 % none; of pairs of different things in one
frame, 1.6 % had 12 or more. A colour distance of 0.8 or more separated 4 % of the first and 31 % of the second. That is
why a failed feature match alone does not keep two apart.

## Cost and memory

Per keyframe, with the model's reply cached: old 2 to 5 ms; new 38 to 48 ms median (crops and SIFT 11 to 14 ms, the
merge 25 to 35 ms) and 85 to 115 ms at the 90th percentile; the model takes 3 to 9 s. A consolidation pass every 60 s
takes tens of milliseconds. Memory: 1066 views held by 300 objects came to 16.4 MB (15 KB a view, 1479 rays); the bound for
300 objects of 6 views is 63 MB at 35 KB a view.

## The model's yes/no question

Replaying map 1 with an unlimited budget: 232 questions (about 1.2 per keyframe, each 3 to 5 s on the shared GPU), 33
yes, 17 merges by the model and a few in consolidation; published 130 to 126. Not worth the GPU time; the setting is
there, default 0. I did not check by eye whether its yeses were right.

## What I could not establish

The wrong-merge rate of the whole of the sheets, and the old rule's; a ground truth of the real objects of the room;
whether the live service's tiles (arriving over time, not the final ones) change the placement; the cost under the live
GPU load beyond what the replay saw. The pose is taken as the keyframe's own (never corrected), as the live service does.
