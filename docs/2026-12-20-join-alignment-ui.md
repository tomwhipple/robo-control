# Brief: placing map B by hand in the join preview (2026-12-20, rover-bot#164)

For whoever builds the drag-and-rotate control in the Map tab's join preview. The messages, the robot's side and `maprun join --align` are built;
the control is not. The schema comments (`MapCommand` 13 to 16, `MapJoinReport` 25 to 32) are the contract.

**What the operator does.** In the preview, drag B's orange grid over A's grey one and turn it until the walls line up. Decimetres and a few degrees
are enough: the robot's matches refine it.

**What the control holds.** One pose, `(x, y, heading)`: B's origin in A's frame in metres, and B's turn in radians, counterclockwise. That is the
convention of the report's transform (`mapcontrol.join_transform`) and of what `robo/console/join_preview.py` draws B with, so it can draw B with
the operator's pose as it does with the robot's. Turn B about the middle of the view or of the overlap, not about its origin, which may be metres
away; then compute the origin.

**Where it starts.**
- If the last dry run has a transform (`has_transform`), start there (from `b_origin_*` when `has_solved_origin`). It is also there when the robot
  refused because the evidence contradicts the operator: show it dashed beside the operator's placement.
- If the dry run was refused without one, there is nothing to start from: put the middle of B's grid on the middle of A's. Both grids can be
  fetched by name (`MapRequest.saved_map`) without a verdict. Today's preview draws B only with a transform, so this case needs work.

**What it sends.** `MapControl.join_maps(a, b, name, dry_run, load, align=(x, y, heading))`. Send a dry run when the operator asks for a check (not
on every mouse move: a join takes seconds, and a second one meanwhile is refused as `BUSY`). *Join* sends the same numbers without `dry_run`. Check
them with `mapcontrol.align_problem` first. No placement made: `align=None`, not zeros. Zeros mean "B's origin on A's".

**What it gets back**, in `MapStatus.join` and the reply:

| the report | show |
|---|---|
| `joined`, `align_decided` false | the evidence places B without the operator and agrees: draw the robot's placement |
| `joined`, `align_decided` true | the matches alone were not enough; with the operator's placement they are. Ask the operator to look at the walls: a wrong placement near a wrong match can pass |
| `has_align_off`, `align_off_m`, `align_off_heading_rad` | how far B's origin ended from where the operator put it |
| not joined, `has_transform` | contradicted: the transform is where the evidence puts B. Offer to take it as the placement |
| not joined, no transform | `reply_text` says which: "contradicted ...", "place B more closely" (two answers fit: ask for a finer placement), "NOT checked ..." (no match, or too few: placing it better does not help) |
| not joined, `reply_text` the same as without a placement | the matches contradict each other, and the placement was never judged: placing B again does not help |
| reply `REFUSAL_BAD_ALIGNMENT` | the numbers were not usable: a fault of the control |
| `has_align` false though one was sent | a mapper from before alignments: it joined without it. Say so, and do not offer *Join* on that preview as if the placement had counted |

Show the `reply_text` as it is: it has the distances and the chi-square. `mapcontrol.join_lines` already has a line for the alignment.

**Testing without a robot.** `robo/testing/slam_fake.py` answers joins with an alignment: `join_plan["needs_align"] = True` is a pair the matches
alone cannot place, a placement over about 0.94 m or 19 degrees from the plan is refused, and `knows_align = False` acts as an older mapper.
