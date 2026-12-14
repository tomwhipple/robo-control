# What the pre-push gate costs

`make prepush` (tools/prepush.sh) on the lab server, through `robo-gate`. Numbers from robo-control#155; the table
below is printed from the logs by `python3 tools/gate_cost.py [--last N] [<build/prepush-logs dir> ...]`.

## Before and after

| | before (12:37, others' gates running, load 65 to 150) | after (16:10, 24 spinning CPUs beside it) |
|---|---|---|
| gate wall | 211 s, 2 test failures | 125 s, all gates passed |
| pytest | 211 s (53 s on a quiet machine, 300 s limit hit in 3 of 10 gates) | 108 s (93 s in the push gate of PR 164) |
| wander-test / playback-test / parity-test | 127 / 44 / 50 s | 125 / 42 / 49 s |
| CPU of one whole gate | 1779 CPU s, peak 28 busy CPUs | 425 CPU s, peak 10 |
| CPU of the pytest suite | 1845 s | 274 s |

The gate's wall time is wander-test: the simulator, roverd and the wander follow the wall clock, so 125 s is the
floor until they share a clock that can run faster (not attempted).

## Why pytest took 53 s or 300 s

CPU starvation. Every test process opened numeric thread pools as wide as the machine (a worker held 159 threads)
and the threads spin while waiting, so a gate burned 1779 CPU s to do 274 s of work and two gates starved each
other. The suite spends 1320 s waiting on real time, so its wall time follows the number of workers (8: 175 s, 16:
109 s) while the twin simulator, which gives up simulated time when starved, turned wall-clock bounds into failures.
Fixes: one thread per library (tests/conftest.py), workers per usable CPU, two simulator-stack lanes, waits on
conditions, the wander test counting the twin's clock.

## A gate pinned to 8 logical CPUs (for the slots proposal, docs/gate-slots.patch)

One full gate under `taskset -c 0-3,16-19` (4 physical cores, both threads of each: the slot 1 set of the patch),
`PYTEST_WORKERS` following `nproc` (8), the other 24 logical CPUs burning (`tools/gate_load.py 24`, spinning
processes pinned to them) for the whole run. rover-gate's own load was not part of it.

| CPUs the gate may use | workers | gate wall | pytest | wander / playback / parity | failed tests |
|---|---|---|---|---|---|
| 8 (0-3,16-19) | 8 | 198 s | 198 s | 126 / 42 / 49 s | none, all five gates passed |
| 12 (0-5,16-21) | 6 | 233 s | 233 s | 125 / 42 / 49 s | none |
| 32, unpinned, same load | 16 | 125 s | 108 s | 125 / 42 / 49 s | none |

On 8 CPUs a gate's wall time is pytest's (198 s), under the 4-minute target alone; on 12 CPUs it was longer
because that run used 6 workers (half the CPUs; the default is now one per CPU). Peak use of one gate is 10 busy
CPUs and 7.5 GB at 16 workers, 7 busy and 5 GB at 8 (average 2 busy CPUs over the run). Not measured: two gates pinned side by side, a gate beside rover-bot's
sim tests on 8 workers.

## Alone and beside a second gate, on a quiet machine (2026-12-14, 04:31 to 05:06, main 23a1cf8)

`robo-gate` on a fresh worktree; the second gate was a rover-bot gate (`rover-gate`) started the same second. Load average before
a run: 4 to 7. One gate is about 2 minutes: pytest 112 to 137 s, wander-test 124 to 126 s, playback-test 42 to 43 s and parity-test
49 to 51 s (89 s once, beside) run side by side.

| run | wall (s) | result |
|---|---|---|
| alone 1 (first run: cold builds) | 191 | passed |
| alone 2 | 125 | failed: wander-test `test_wander_in_the_twin[centre]`, `slow_zone_ahead_entries == 0` was 1 |
| alone 3 | 125 | passed |
| alone, re-run 1 | 126 | passed |
| alone, re-run 2 | 124 | passed |
| beside 1 | 126 | failed: pytest `test_console_cli.py::test_input_off_while_stopped_or_an_agent_holds_control` (a 30 s `waitUntil` in `take`) |
| beside 2 | 130 | passed |
| beside 3 | 138 | failed: pytest `test_history_labsessions.py::test_one_lab_server_endpoint_reaches_both_services_only_when_they_are_linked` ("No lab session service answers at tcp/127.0.0.1:22070") |
| beside 4 | 125 | passed |

Time: met. A warm gate alone is 124 to 126 s (under the 3 minute target), and beside a second gate it is 125 to 138 s: the second
gate costs under 15 s. Answer: not yet the same every time. 3 of the 9 runs failed (1 alone, 2 beside), each in a different test, none
reproduced in a re-run (every failed test passed in the next whole gate). The wander failure is on `centre`, not the
`facing-wall-1m` case of the Next list, and has the same assertion (`slow_zone_ahead_entries`) the pose pairing was meant to
steady. The two pytest failures are waits on a Qt widget and on a lab server endpoint in a network namespace that timed out at
30 s while the machine had load 4 to 7.

## Which gates a push runs (tools/gate_plan.py)

Before the gates, `common-rules`, `image-guard`, `generated` and the robots' builds always run. Then the plan:

- A push whose diff against `origin/main` is documents alone (Markdown, PNG, JPEG or SVG files under docs/,
  Markdown files in the repository root, tools/tracked_images.tsv) skips `wander-test`, `playback-test` and
  `parity-test`; `host` and `pytest` still run, so a test that pins a document still sees it.
- Anything else runs every gate: a Makefile, mk/, tools/, tests/, schemas, anything under robo/ or core/, a
  Markdown file outside docs/ and the root, a new directory, a file type with no entry, a diff that cannot be read.
- The output says `gate plan: rule: ...` and `gate plan: skipped: ...`. `PREPUSH_ALL=1` forces every gate.

tests/test_gate_plan.py holds the table of changed-file sets against the gates that must run.

## Gate runs

`python3 tools/gate_cost.py --last 10` prints one row per gate run (seconds per gate, the status of one that did
not pass, the run's wall time) with the median and the worst; pass several `.claude/worktrees/*/build/prepush-logs`
directories to see every checkout's.
