# Which objects the map draws in full (2026-12-18, robo-control#99)

The record behind [labeller.md](labeller.md#merging) ("Established and tentative"): one of these rooms publishes 79 to 105 objects, and the
map is to draw in full only those seen enough times, the rest as faint marks. The question is how many times is enough, and
whether triangulation (two rays that cross) should count.

**Method.** `python tools/object_marks.py` (x86-64, the lab server). Each of the four maps of `tests/data/consolidation` is replayed
through the labeller's store and every rule is asked of every object it publishes. The hand-checked pairs give 144 real things
(`purity.things`). A thing is *well observed* when its hand-checked sightings come from 4 or more keyframes, two of them taken
0.5 m or more apart: 77 things. A thing is kept when an object drawn in full holds one of its sightings. "Each shown" is how many
such objects hold a well observed thing.

"Established at n keyframes" is the labeller's rule with n: named in n different keyframes (clutter: at least 3), from two stations
where the keyframes say which, and not missed since (sighting confidence 0.5 or more).

| rule, four maps together | drawn in full | well observed things kept | all things kept | each shown |
|---|---|---|---|---|
| every published object | 357 | 77 of 77 | 139 of 144 | 1.96 |
| 2+ keyframes | 289 | 77 of 77 | 126 of 144 | 1.86 |
| 3+ keyframes | 230 | 77 of 77 | 111 of 144 | 1.81 |
| 4+ keyframes | 191 | 73 of 77 | 98 of 144 | 1.78 |
| 6+ keyframes | 142 | 65 of 77 | 82 of 144 | 1.68 |
| triangulated | 115 | 46 of 77 | 62 of 144 | 1.59 |
| established at 2 keyframes (the rule before) | 225 | 74 of 77 | 108 of 144 | 1.85 |
| **established at 3 keyframes (adopted)** | **208** | **74 of 77** | **103 of 144** | **1.82** |
| established at 4 keyframes | 184 | 72 of 77 | 97 of 144 | 1.79 |
| established at 5 keyframes | 163 | 69 of 77 | 92 of 144 | 1.71 |
| established at 6 keyframes | 140 | 64 of 77 | 81 of 144 | 1.69 |
| established at 2, or triangulated | 233 | 74 of 77 | 111 of 144 | 1.86 |
| established at 3, or triangulated | 216 | 74 of 77 | 106 of 144 | 1.84 |
| established at 2, and triangulated | 107 | 45 of 77 | 58 of 144 | 1.60 |

| map | published | established at 2: in full, kept | established at 3: in full, kept |
|---|---|---|---|
| map-20261209-204438 | 79 | 64, 21 of 21 | 61, 21 of 21 |
| map-20261209-233059 | 89 | 50, 12 of 13 | 46, 12 of 13 |
| map-20261210-001119 | 84 | 62, 21 of 21 | 53, 21 of 21 |
| map-20261211-163337 (held out) | 105 | 49, 20 of 22 | 48, 20 of 22 |

**Reading.**
- Three keyframes in place of two draws 17 fewer objects in full and loses none of the well observed things on any map. Four loses
  two of them. So the rule asks for three, of everything; clutter needed three already.
- Triangulation decides nothing. Added as another way in, it draws 8 more objects and keeps no more of the well observed things;
  required, it loses 29 of the 74. It is not part of the rule.
- "3+ keyframes" alone keeps all 77, for 22 more objects. Of the three things it keeps and the established rule does not, two are held
  back by their misses (9 keyframes named it and 16 that should have did not; 3 and 4) and one by its single station. They are left
  faint: that an object was looked for and not seen is a fact the map should show.
- With "well observed" meaning 6 keyframes (`--well-keyframes 6`: 65 things) the order is the same: established at 2 and at 3 both
  keep 63, at 4 62.

**What this does not say.**
- "Well observed" counts keyframes too, so a rule on keyframes starts with an advantage: a thing with 4 keyframes is lost to a rule of 3
  only where its sightings are spread over several objects.
- The hand-checked things are sides of pairs that somebody compared because they lay near each other. They show which real things a
  rule loses, not how many of the faint objects are nothing real.
- 208 objects in full over four maps (46 to 61 a map) is still many, and a well observed thing is still shown 1.8 times. That is the
  labeller's completeness ([2026-12-11-object-purity.md](2026-12-11-object-purity.md)), which no drawing rule repairs.
- Three of the maps carry no station ids (every keyframe says 0), so only the held-out map tests the two-station condition.
- The last keyframes of a run name things the rover did not come back to: those stay faint until it does.
