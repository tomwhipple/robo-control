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
