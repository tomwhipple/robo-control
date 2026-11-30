# Working practices for this repo

*For anyone, human or agent, making changes here. What the system must do is
[requirements.md](requirements.md); how it is being built is [plan.md](plan.md); the contracts between
its parts are [docs/interfaces.md](docs/interfaces.md).*

## Workflow and status

The repo is [tomwhipple/robo-control](https://github.com/tomwhipple/robo-control). **Status lives in
its GitHub issues**: what is being worked on, what is planned, what is open. Each issue says enough for
someone else to pick it up cold: the goal, what is done (commits linked), what is next, what blocks it.
Update the issue when its status changes; everything in progress or planned has one. The plan
([plan.md](plan.md)) holds the design and the order of work, not the status.

**What to work on next** comes from one list across the robot repos, a GitHub Project
([Robots](https://github.com/users/tomwhipple/projects/4), named in `project.json`): `make issues` prints
the open issues of all three repos in the order to take them (priority P0 to P3, then not yet started,
then oldest). The owner sets priorities; `tools/project.py set REPO#N P1` does it from the command
line. After filing an issue in any of the repos, run `make issues-sync` so it is on the list.

A meaningful change goes on a branch and is pushed; small ones (a typo, a doc touch-up) go straight to
`main`. Work on a robot's own repo that the console depends on is tracked here when the console is its
acceptance test.

## The main checkout always launches

`make console ROBOT=rover` (the rover on its local simulation) and `make console` (the New Connection chooser) in the main checkout must always work: they are what the owner runs.

- Work in a worktree (`.claude/worktrees/<task>`), never in the main checkout.
- `main` moves only by fast-forward, and only after `make prepush` passes on the commit being merged.
  The gate includes a launch test that starts the whole simulated stack and drives it.
- A console started from a worktree uses its own bus namespace, so it cannot command a robot the main
  checkout is driving.

## Native windows only

No web UI for a local tool: no Flask page, no browser tab. The console is a Qt window; the History view
is the Rerun viewer, a native application. A camera is an MJPEG stream the console reads, not a page.

## Robots live in their own repos

Robot code (firmware, adapter, simulated twin, description) lives in the robot's repo, in a directory
beside this one (`robots.json`). This repo knows a robot only through its `robo/robot.json` and its
`make robo-control` target. Nothing here imports from a robot repo by path.

## Safety rules are tested on the wire

A test of a safety rule (motion zeroing, stop, control hand-over) asserts the messages a robot adapter
receives, not the state of a widget. The adapter-side rules are in `core/` (C++), the controller-side
rules in `robo/controller.py`; neither is reimplemented elsewhere.

## Recorded data stays out of git

Sessions, video and crash records are never committed, except a small example a document needs.

## Documents describe the current design

No "was X, now Y" in a design document. History is in git.

## Gates

`make prepush` builds what the gates read (`generated`, the rover's `make robo-control`), then runs `host`, `pytest`, `robots-test`, `wander-test` and `playback-test` at the same time, each with its own log in `build/prepush-logs/<stamp>-<pid>/` (`PREPUSH_SERIAL=1`: one at a time). `make test` is `host` and `pytest`. The Python suites run in `PYTEST_WORKERS` pytest-xdist workers (default 8, a capped count; 0 = one process); a test takes its ports from `robo.testing.wire.free_port` and its files from `tmp_path`, starts a process with `robo.testing.procs` (in a group of its own, which `procs.stop` kills whole, on failure too), and a module that cannot share a process is listed in `XDIST_GROUPS` in `tests/conftest.py`. A run fails if a process it started is still alive at its end (`robo.testing.leakcheck`). The robot repos' checkouts are shared by every checkout of this repo (the main one and each worktree), but what a robot repo builds against this checkout (the rover's `roverd`) goes into this checkout's `build/robots/<id>` ([docs/interfaces.md](docs/interfaces.md) §3), so gates in two worktrees run their rover steps at the same time. Within one checkout, each step that builds that directory or runs from it holds its lock (`robo/robot_lock.py`): a build waits for the steps running from it, and a wait says so in the step's log (`robot-lock: ... waits for`). Run `prepush` before merging to `main` and report what it said.

| target | covers |
|---|---|
| `make pytest` | Python tests: bus, controller, console and agent-interface rules on the wire ([docs/agent.md](docs/agent.md)), logger, crash reporting |
| `make host` | the C++ control lease, under ASan/UBSan |
| `make robots-test` | each robot repo's own tests (firmware logic, adapter, twin) |
| `make launch-test` | the simulated stack starts, a test controller drives the twin, everything exits cleanly |
| `make wander-test` | the wander behaviour drives the rover's simulated stack from three start poses without touching what its sensor can see ([docs/autonomy.md](docs/autonomy.md)); `make pytest` leaves these slow tests out |
| `make playback-test` | a session driven in the rover's simulated stack and recorded is replayed into a fresh twin and reproduces the path ([docs/playback.md](docs/playback.md)); `make pytest` leaves it out |
