# The embedding where a sighting joins an object (2026-12-25, robo-control#99)

The question left open by [2026-12-23-embedding-score.md](2026-12-23-embedding-score.md): the DINOv2 embedding failed as the score that
merges *objects*. Does it help one step earlier, where a new *sighting* joins an object, which is where most mixed objects begin
([2026-12-11-object-purity.md](2026-12-11-object-purity.md))?

**Answer: not shown, so nothing is shipped and no code changed.** The best variant misses the bar set beforehand, narrowly, and
its gain on the held-out map is what random changes of the same size give.

## Set before measuring

(Written with a time stamp before any variant ran: `PLAN.md` beside the results.)

**The score** of a sighting against an object: the best cosine of its crop with the object's kept views, `dinov2-small`, from the
embeddings cached on 2026-12-11. No model is run. Only the join changes; consolidation, veto and split are as shipped.

| variant | what it does |
|---|---|
| **V**, veto | an object today's rule accepts is refused when the score is below 0.416 |
| **T**, tiebreak | of several accepted objects, the one with the highest score takes the sighting (today: features first, then position) |
| **E**, extra accept | when today's rule accepts none, the best-scoring candidate of a compatible name takes it at 0.694 or more |
| **VTE** | the three together |

**Thresholds** come from the shipped rule's own joins on the three tuned maps: the veto refuses at most 2 % of the 914 joins to the
right object; the extra accept lets in at most 5 % of the 57 refused candidates known to be another thing. The held-out map
(map-20261211-163337) enters neither.

**The bar**, either way:

* (i) held-out completeness up by 0.05 or more with purity not down by more than 0.01, and on the tuned maps pooled
  completeness up with purity not down by more than 0.01;
* (ii) held-out purity up by 0.03 or more with completeness not down by more than 0.01, and on the tuned maps pooled
  purity up with completeness not down by more than 0.01.

And on the tuned maps the gained number beats at least 18 of 20 *random twins*: the same number of changes, made at random. Four
variants and two ways are eight chances, so a narrow pass would have been weak evidence. The held-out map was
already used to judge this embedding twice; a pass is weaker for that, a miss is not.

## The result: the bar is missed

The baseline reproduces exactly: all four maps 0.888 (1968 of 2216 pairs of sightings) and 0.361 (1968 of 5447).

| rule | held-out: purity | held-out: completeness (of 792) | tuned: purity | tuned: completeness (of 4655) | all four | bar |
|---|---|---|---|---|---|---|
| shipped | 0.920 (92/100) | 0.116 (92) | 0.887 (1876/2116) | 0.403 (1876) | 0.888 / 0.361 | |
| V | 0.923 (96/104) | 0.121 (96) | 0.863 (1515/1756) | 0.325 (1515) | 0.866 / 0.296 | no |
| T | 0.938 (122/130) | 0.154 (122) | 0.917 (1747/1906) | 0.375 (1747) | 0.918 / 0.343 | no |
| E | 0.934 (113/121) | 0.143 (113) | 0.673 (1676/2491) | 0.360 (1676) | 0.685 / 0.328 | no |
| **VTE** | **0.954 (165/173)** | **0.208 (165)** | **0.890 (1804/2026)** | **0.388 (1804)** | 0.895 / 0.361 | **no** |

| rule | objects holding two things (tuned, held-out) | hand pairs of one thing left apart (of 39, of 18) | hand pairs of two things merged (of 63, of 20) | objects published |
|---|---|---|---|---|
| shipped | 7, 2 | 20, 16 | 1, 0 | 357 |
| V | 9, 2 | 24, 16 | 0, 0 | 367 |
| T | 13, 2 | 26, 15 | 1, 0 | 356 |
| E | 14, 2 | 18, 14 | 3, 0 | 331 |
| VTE | 15, 2 | 21, 12 | 0, 0 | 325 |

**VTE is a near miss.** It meets the held-out half both ways. On the tuned maps completeness falls by 0.015: (i) wants it up, (ii)
allows 0.010. Two further reasons not to call it a pass: objects that hold two things go from 7 to 15 on the tuned maps, and with
thresholds fitted leaving each map out the tuned purity is 0.873, under the shipped 0.887.

Per map (purity / completeness):

| map | shipped | V | T | E | VTE |
|---|---|---|---|---|---|
| map-20261209-204438 | 0.845 / 0.338 | 0.845 / 0.338 | 0.900 / 0.256 | 0.939 / 0.358 | 0.955 / 0.314 |
| map-20261209-233059 | 0.788 / 0.231 | 0.934 / 0.137 | 0.707 / 0.126 | 0.440 / 0.210 | 0.588 / 0.149 |
| map-20261210-001119 | 0.920 / 0.495 | 0.862 / 0.389 | 0.945 / 0.520 | 0.665 / 0.416 | 0.924 / 0.508 |
| map-20261211-163337 (held out) | 0.920 / 0.116 | 0.923 / 0.121 | 0.938 / 0.154 | 0.934 / 0.143 | 0.954 / 0.208 |

No variant improves all four maps. No other threshold rescues V or E alone (a sweep, decides nothing): the veto at 0.5 gives the tuned maps
0.935 / 0.372 and the held-out map 0.931 / 0.136; every extra accept from 0.60 to 0.85 leaves the tuned maps' purity at 0.75 or less, and at
0.90 it changes no number.

## What is within noise

**Random twins** (20 seeds; lowest / median / highest):

| | purity | twins | completeness | twins |
|---|---|---|---|---|
| VTE, held-out | 0.954 | 0.625 / 0.903 / 0.974 | 0.208 | 0.152 / 0.225 / 0.292 (beats 9 of 20) |
| VTE, tuned | 0.890 | 0.590 / 0.649 / 0.774 | 0.388 | 0.270 / 0.313 / 0.387 (beats 20) |
| T, held-out | 0.938 | 0.839 / 0.920 / 0.954 | 0.154 | 0.148 / 0.191 / 0.259 (beats 1 of 20) |
| T, tuned | 0.917 | 0.596 / 0.709 / 0.822 | 0.375 | 0.271 / 0.349 / 0.380 (beats 16) |

* **The held-out completeness gain is no evidence for the embedding**: random choices of the same number raise it as much. The shipped rule
  happens to stand low there.
* **The embedding does carry information**: used at the join it does far less harm on the tuned maps than random choices do. It does not do better than
  the shipped rule.

**The fixture cannot see small differences.** Refusing one accepted candidate in 200 at random (about 24 on the tuned maps, 3 on the held-out one;
run after the result) moves the tuned maps' purity to between 0.70 and 0.90 and completeness to between 0.31 and 0.42; on the held-out map 0.90 to
0.95 and 0.11 to 0.15. On the tuned maps VTE and V lie inside those ranges, so they cannot be told from the shipped rule there. Outside
them are E's fall in purity (0.673), T's purity (0.917, just above) and, on the held-out map, VTE's two gains, of which the completeness is
no more than its random twins reach.

## Why it does not help

Counted join by join on hand-checked sightings, which is steadier than pairs (one wrong join in a large object is worth hundreds of pairs):

| rule | tuned: joins to the right / a wrong object | held-out |
|---|---|---|
| shipped | 915 / 15 | 198 / 3 |
| V | 888 / 20 | 196 / 3 |
| T | 881 / 18 | 189 / 3 |
| E | 896 / 39 | 196 / 3 |
| VTE | 874 / 30 | 188 / 3 |

No variant makes fewer wrong joins. The scores at the shipped rule's joins say why (10th, 50th and 90th percentile, four maps):

| | right object | another thing | AUC |
|---|---|---|---|
| joined | 0.59, 0.82, 0.92 (1112) | 0.46, 0.74, 0.83 (18) | 0.71 |
| joined by ray, not by features | 0.48, 0.73, 0.88 (452) | 0.41, 0.51, 0.70 (8) | 0.78 |
| refused, and the sighting joins nothing | 0.42, 0.70, 0.81 (61) | 0.30, 0.46, 0.66 (71) | 0.81 |

* **The wrong joins are look-alikes to the embedding too**: half score 0.74 or more. A veto that spares the right joins catches few.
* **As a tiebreak it is worse than the present order.** 50 sightings had both the right object and a wrong one accepted: the shipped order picks
  the right one 45 times, the embedding 40.
* A refused sighting is not harmless: it goes to another object or starts a new one, and later joins follow it.

## What is not known

* Whether VTE is slightly better or slightly worse than the shipped rule: the fixture is too small. 18 wrong joins and 57 one-thing pairs
  cannot settle it; more hand-checked maps could.
* Two thirds of the joins (2260 of 3390) involve sightings or objects no hand check covers, or two things nobody compared.
* The very first join (an object of one keyframe): 167 right and 2 wrong in the labelled joins, too few to judge a rule for it alone.
* Not tried: a veto on joins by ray only (the AUC is higher there, on 8 wrong joins), the embedding fitted together with position and
  features into one join score, another model.

## Run it again

On mira, `~/rover-data/analysis/2026-12-25-embed-join/`: `PLAN.md`, `ej.py` (the shipped join with the hooks, checked to give the shipped numbers
with the hooks off), `base.py`, `variants.py` (ten minutes, 8 processes), `after.py`, each through `run.sh` (set its worktree path), and their outputs. The
cosines are the table of 2026-12-23. Neither crops nor embeddings are in the repository.
