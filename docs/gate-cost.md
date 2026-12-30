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

## Ten gates on main, to be four of them beside a rover-bot gate (2026-12-15, 08:17 to 08:42, main b573760): stopped at six

`robo-gate` on one fresh worktree of main b573760, one run after another. Another session's rover-bot bench (two lanes of
twin runs) had 0 to 2 simulators running throughout. Load average before a run: 3.7 to 10. Logs are
`build/prepush-logs/<dir>` of the worktree.

| run | wall (s) | others' twins at start | result | log dir |
|---|---|---|---|---|
| alone 1 (first run: cold builds) | 198 | 2 | passed | 20261215-081728-4185892 |
| alone 2 | 128 | 0 | passed | 20261215-082107-17948 |
| alone 3 | 126 | 2 | passed | 20261215-082431-41460 |
| alone 4 | 128 | 2 | passed | 20261215-083558-75782 |
| alone 5 | 131 | 1 | passed | 20261215-083807-95086 |
| alone 6 | 126 | 2 | passed | 20261215-084026-115148 |

Six of six passed: pytest 120 to 130 s, wander-test 124 to 126 s, playback-test 42 to 43 s, parity-test 50 to 51 s; a warm
gate is 126 to 131 s. No run was beside a rover-bot gate.

Why it stopped at six: a gate runs up to 7 simulators (`rover_twin.py`) of its own, not 2. wander-test runs 3 at once
(`-n 3`, one per start pose), playback-test 1, parity-test 1, and pytest up to 2 (`SIM_STACK_LANES`). Counted every 2 s
(`ps -eo args | grep -c '[r]over_twin.py'`), the gate's own were 5 to 6 for the first 50 s, while playback-test and
parity-test run, then 3 until wander-test ends. With the bench's 2 that made 8 on the machine, twice the cap of 4
simulators by day. A gate alone on an otherwise idle machine is over the cap; one beside rover-bot's gate, whose sim-test
also runs twins in parallel workers, is further over. So no beside run was started and the series stopped at six.

## Four gates beside a rover-bot gate (2026-12-30, 08:55 to 09:29, robo-control b16057b, rover-bot 8e76152)

`PREPUSH_ALL=1`, both gates started in the same second on fresh worktrees of the two mains, after one run of each alone.
No other simulator was running at a start; a GPU training job ran throughout. A pre-push gate's own simulators do not count
against the cap of 4. The robo gate ran wholly inside the rover gate's time.

| run | robo wall (s) | robo result | rover wall (s) | rover result | most twins | least memory available (GB) | robo log dir | rover log dir |
|---|---|---|---|---|---|---|---|---|
| alone, robo (cold builds) | 209 | passed | | | 6 | 94 | 20261230-085508-515477 | |
| alone, rover (cold builds) | | | 445 | failed: `test_worlds.py::test_true_pose_on_the_bus` | 11 | 89 | | 20261230-085839-541978 |
| beside 1 | 132 | passed | 302 | passed | 15 | 89 | 20261230-090635-598463 | 20261230-090635-598416 |
| beside 2 | 229 | passed | 339 | passed | 15 | 87 | 20261230-091149-666427 | 20261230-091149-666379 |
| beside 3 | 132 | passed | 300 | passed | 15 | 89 | 20261230-091740-735546 | 20261230-091740-735499 |
| beside 4 | 132 | passed | 389 | passed | 15 | 89 | 20261230-092251-803503 | 20261230-092251-803456 |

Four of four passed on each side: with the six alone of 2026-12-15, ten robo-gates in a row.

The rover gate's one failure was in the run alone, and it was the gate's fault: the twin printed READY before it made its
pose log, so a test that opened the log at once found no file. rover-bot PR #331 makes the log first.

A robo gate is as long as its longest part: pytest (131 s) or parity-test, which has a second test since 2026-12-22 (the
off-limits rectangle). parity-test took 111, 228, 121 and 113 s in the four pairs, 121 s in the gate alone, and 110 and 130 s
in two runs of it side by side with nothing else.

The long ones are the first test's wait for Explore to move the rover 0.15 m, not load: with no gate running, 22 of 24 runs
of that test waited 12 to 22 s, one 73 s and one 95 s. In the 95 s the explorer was stopped nine times by VISION_LOST before a
leg got away, and mostly chose nearly the same leg again (rover-bot#332). The robo gates above ran the rover of 84df54c; with
the rover's main of 2026-12-30 (d890f2f) 3 of 12 runs waited 64 to 121 s. A turn of 30 degrees now counts as moving too (that Explore
drives legs is the second test's to show): four runs of the test took 52 to 53 s. `make parity-test` prints each test's time
and any wait of 10 s or more, and the mapper's log when Explore takes over 30 s to move the rover.

## The slow tests first in pytest (the Mac, 18 CPUs, 2026-12-26, main 83c2b4d, robo-control#240)

Under pytest-xdist the tests of tests/slow_tests.tsv run first, longest first (robo/testing/slowfirst.py, called from
tests/conftest.py); a group of `XDIST_GROUPS` moves as one, with the sum of its tests' seconds. The file is a hint
for the order and nothing else: a test missing from it runs in its place in the collection, and one process
(`PYTEST_WORKERS=0`) keeps the collection's order. Write it again when the slow tests have changed:

    make pytest PYTEST_ARGS="tests --junitxml=build/pytest-junit.xml"
    python3 tools/slow_tests.py build/pytest-junit.xml

Why: the tests' own time adds up to 1817 s, 3 to 5 CPUs are busy, so the wall time should be that sum over the
workers. xdist hands a worker its next test while the one before still runs and never takes it back, and in the
collection's order (alphabetical) the slow tests of test_video_from, test_wander and test_maprun come late: a 21 s
test waited behind the 47 s of a simulator-stack lane, and one worker ended at 114 s when the other 23 had ended
between 70 and 93 s.

The pytest gate alone (`make pytest`, seconds as pytest reports them; one run each, three at 24 in the collection's order):

| workers | collection's order | slow tests first |
|---|---|---|
| 16 (the default on this machine) | 125 s | 116 s |
| 24 | 99, 109 and 114 s | 80 s |
| 32 | 106 s | 63 s |

Whole gates (`make prepush`, every gate, nothing else running a gate; run in turn, the collection's order first):

| | gate wall | pytest | wander / playback | result |
|---|---|---|---|---|
| collection's order, 16 workers | 127 and 140 s | 126 and 138 s | 125 / 43 to 44 s | passed, passed |
| slow tests first, 16 workers | 126 and 127 s | 117 and 117 s | 125 / 43 s | passed, passed |
| slow tests first, `PYTEST_WORKERS=24` | 126 and 126 s | 82 and 81 s | 125 / 43 s | passed, passed |
| slow tests first, `PYTEST_WORKERS=32` | 126 and 126 s | 68 and 65 s | 125 / 43 to 44 s | 1 test failed (robo-control#243), passed |

With the slow tests first the gate's wall time on the Mac is wander-test's, 120 s of the twin's clock, as on the lab
server. A push of documents alone runs host and pytest only, so its gate is pytest's time. The default number of
workers is unchanged: more of them shorten only that push (117 s to 82 s at 24), and the one failure of the series
was at 32, a test that reads a fake adapter's events before the last has arrived. Not measured: the lab server.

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
