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

**How held out it is.** The rule has never been judged by purity and completeness on that map, but the embedding
was scored on its hand-checked pairs on 2026-12-11 (AUC 0.968; a like rule left 11 of 18 pairs apart against 15). A pass here is
therefore weaker evidence than a first look would be; a miss is not.
