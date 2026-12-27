# Working practices for this repo

*For anyone, human or agent, making changes here. What the system must do is
[requirements.md](requirements.md); how it is being built is [plan.md](plan.md); the contracts between
its parts are [docs/interfaces.md](docs/interfaces.md).*

<!-- BEGIN common-rules: the same text in biped-robot, robo-control and rover-bot (robo-control#33). Change it in all three together, with the hash in tools/check_common_rules.sh; make prepush checks it. -->
## Common rules (every robot repo)

The robot repos, [biped-robot](https://github.com/tomwhipple/biped-robot),
[robo-control](https://github.com/tomwhipple/robo-control) and
[rover-bot](https://github.com/tomwhipple/rover-bot), share this section word for word; this repo's own
rules follow it. The owner is Tom (GitHub `tomwhipple`). A change to another of these repos follows
that repo's AGENTS.md.

**Identity.** Agents on the lab server (mira) work on GitHub as `hermes-tmw`. The Mac session does its
own GitHub work under its own account once one exists.

**Worktrees.** Never work in a main checkout: it is what the owner runs. Each task gets a fresh
worktree on a new branch from the current default branch (`git fetch`, then
`git worktree add <dir> -b <branch> origin/main`), removed once its work has landed. Never reset, clean,
stash or switch branches in a worktree someone else made.

**Landing a change.**
- A change goes on a branch named `<type>/<issue>-<slug>` (`fix/41-lease-timeout`; the type is `feat`,
  `fix`, `docs`, `test`, `tools`, `infra` or the area it touches) and lands through a pull request whose
  description says `Fixes #N` (`Part of #N` when it does not finish the issue).
- Doc touch-ups (a typo, a wording fix, a corrected number) go straight to the default branch, without
  a branch or pull request, through the pre-push hook like any push.
- Before landing, rebase onto the current default branch. `make prepush` must pass on that rebased
  head, the exact tree that lands; the pull request says what it reported.
- Land by rebase or fast-forward only: `gh pr merge --rebase`, or push the tested commit to the default
  branch as a fast-forward (`git push origin <sha>:main`). No merge commits, no squash.
- Agents land their own work. An open pull request is not waiting on the owner; only `needs-owner`
  holds it. If something breaks after landing, fix it forward the same day or revert it.

**`needs-owner`.** A pull request that lists something only the owner can check before it lands (on
the robot or the bench, a print, a flash, a purchase, a look in CAD or on his Mac, a decision the repo
gives no basis for) carries the `needs-owner` label, starts its description with a
`**Tom:** <what to check>` line and is assigned to him. Agents never land a pull request labelled
`needs-owner`: the owner lands it or removes the label. A check that can wait until after landing needs
no label: land the change and put the check in the issue's **Next**.

**The gate.** `make prepush` is the gate: every check that can run off the robot. The versioned
pre-push hook, `.githooks/pre-push`, runs it before each push (a repo's hook may leave out the gates a
push cannot affect, and says so); `make hooks` turns the hook on once per clone
(`git config core.hooksPath .githooks`, which holds in every worktree). There is no CI: GitHub Actions
runs no gate. A check whose tool is missing says so or fails; it never passes silently. Never
`git push --no-verify`. `make prepush` also checks that this section is unchanged
(`tools/check_common_rules.sh`).

**Issues.** Status lives in GitHub issues and on the
[Robots project](https://github.com/users/tomwhipple/projects/4) (In Progress while someone works on
it, otherwise Todo; priorities are the owner's); documents hold the design, not status. Everything in
progress or planned has an issue, and its body has one shape: **Goal**, **Done so far** (commits, pull
requests and records linked), **Next**, **Blocked by** (what exactly, and by what), **Done when**. When
the status changes, rewrite the body; never stack dated "Updated" notes, and comment only with new
information. When the next step is the owner's, the body's first line is `**Tom:** <action>` and the
issue is assigned to him; unassign him when it is not. Work that needs his Mac (something to look at,
the game pad, macOS) gets the label `agent:mac`, not an assignment. A bloated issue is closed and split
into clear new ones. Labels shared by the three repos: `needs-owner`, `agent:daytime` (for the daytime
run), `agent:mac`, `hold` (leave it alone), `bug`, `enhancement`.

**Hardware.** Agents work on code and in simulation, on the simulated twins. A real robot (its boards,
servos, serial ports and cameras, the rover's Pi) is touched only in a session the owner has set up for
it, under this repo's hardware rules; scheduled and unattended runs never touch it. Anything else that
needs the robot is the owner's next step. Tests and simulations never reach a real robot or the lab's
bus: they use a bus namespace and ports of their own.

**Wiring.** Every circuit board can be unplugged and replaced: a wire reaches a board through a connector
(a header for a crimped housing, a screw terminal, a binding post, a spade tab), never soldered to it.
Choose parts big enough to assemble by hand. Boards already built may keep their soldered leads until
they are replaced (biped-robot#385).

**Documents and data.** Design documents describe the current design only: no "was X, now Y"; history
is in git, and dated records go where this repo keeps them. Recorded data (sessions, video, crash
records) is never committed, except a small example a document needs. A local tool gets a native
window or a terminal, never a web UI.
<!-- END common-rules -->

## Status and what to work on next

The repo is [tomwhipple/robo-control](https://github.com/tomwhipple/robo-control). The plan
([plan.md](plan.md)) holds the design and the order of work, not the status.

**What to work on next** comes from one list across the robot repos, a GitHub Project
([Robots](https://github.com/users/tomwhipple/projects/4), named in `project.json`): `make issues` prints
the open issues of all three repos in the order to take them (priority P0 to P3, then not yet started,
then oldest). The owner sets priorities; `tools/project.py set REPO#N P1` does it from the command
line. After filing an issue in any of the repos, run `make issues-sync` so it is on the list.

Work on a robot's own repo that the console depends on is tracked here when the console is its
acceptance test.

## The main checkout always launches

`make console ROBOT=rover` (the rover on its local simulation) and `make console` (the New Connection chooser) in the main checkout must always work: they are what the owner runs.

- Worktrees go under `.claude/worktrees/<task>`.
- `main` moves by fast-forward. The gate includes a launch test that starts the whole simulated stack
  and drives it.
- A console started from a worktree uses its own bus namespace, so it cannot command a robot the main
  checkout is driving.

## Native windows only

The console is a Qt window; the History view is the Rerun viewer, a native application. A camera is an
MJPEG stream the console reads, not a page.

## Camera images stay on the local network

The owner's rule, 2026-12-11: no image of a floor session leaves his local network without his approval
([docs/privacy.md](docs/privacy.md): what is enforced, where, and what is not). For anyone working here:

- An agent whose model is in the cloud never opens a camera picture (a JPEG, a video, a frame or crop in a container,
  a screenshot that shows one). It works with a local model (Ollama on the lab server or the Mac), or with computed
  measures, and reports in text. The project hook (`.claude/settings.json`, `tools/image_guard.py`) refuses the rest.
- Code that sends a picture to a model calls `robo.egress` first; there is no other path.
- Every tracked picture, video or container of frames is a row of `tools/tracked_images.tsv` (`make image-guard`, in the
  gate). An agent never adds a `camera` row, never writes the approval files
  (`~/.config/robo-control/image-egress-approved`, `~/.config/image-egress/approved`): those are the owner's.

## Robots live in their own repos

Robot code (firmware, adapter, simulated twin, description) lives in the robot's repo, in a directory
beside this one (`robots.json`). This repo knows a robot only through its `robo/robot.json` and its
`make robo-control` target. Nothing here imports from a robot repo by path.

## Safety rules are tested on the wire

A test of a safety rule (motion zeroing, stop, control hand-over) asserts the messages a robot adapter
receives, not the state of a widget. The adapter-side rules are in `core/` (C++), the controller-side
rules in `robo/controller.py`; neither is reimplemented elsewhere.

## Gates

`make prepush` first checks the common rules above (`common-rules`) and the tracked pictures (`image-guard`) and builds what the gates read (`generated`, the rover's and the biped's `make robo-control`: `rover-built`, `biped-built`, which says SKIP when the biped checkout has no `robo/robot.json`), then runs `host`, `pytest`, `wander-test`, `playback-test` and `parity-test` at the same time, each with its own log in `build/prepush-logs/<stamp>-<pid>/` (`PREPUSH_SERIAL=1`: one at a time; a push whose diff against `origin/main` is documents alone skips the three simulator gates, says so, and `PREPUSH_ALL=1` runs everything: `tools/gate_plan.py`, [docs/gate-cost.md](docs/gate-cost.md)). `make test` is `host` and `pytest`. The Python suites run in `PYTEST_WORKERS` pytest-xdist workers (default: one per CPU the process may use, 4 to 16; 0 = one process), with one thread per numeric library in each (`tests/conftest.py`); the modules that start a simulated stack share two `XDIST_GROUPS` lanes, so at most two stacks run at once; under xdist the slow tests run first, longest first (`tests/slow_tests.tsv`, a hint for the order that `tools/slow_tests.py` writes: [docs/gate-cost.md](docs/gate-cost.md)); a test takes its ports from `robo.testing.wire.free_port` and its files from `tmp_path`, starts a process with `robo.testing.procs` (in a group of its own, which `procs.stop` kills whole, on failure too), and a module that cannot share a process is listed in `XDIST_GROUPS` in `tests/conftest.py`. A run fails if a process it started is still alive at its end (`robo.testing.leakcheck`). The robot repos' checkouts are shared by every checkout of this repo (the main one and each worktree), but what a robot repo builds against this checkout (the rover's `roverd`) goes into this checkout's `build/robots/<id>` ([docs/interfaces.md](docs/interfaces.md) §3), so gates in two worktrees run their rover steps at the same time. Within one checkout, each step that builds that directory or runs from it holds its lock (`robo/robot_lock.py`): a build waits for the steps running from it, and a wait says so in the step's log (`robot-lock: ... waits for`).

A robot repo's own tests are that repo's gate, not this one's: `make robots-test` runs them on demand, and
no failure there blocks a change here (nor does this repo's gate run in a robot repo's). `wander-test` and
`playback-test` stay: they test this repo's code, with the rover's twin as a fixture. A test of
platform-specific code (Linux-only, macOS-only) runs on its platform only and elsewhere skips with a
reason.

The pre-push hook (`make hooks` turns it on) runs `make prepush` in the worktree being pushed, whichever
checkout's copy of the hook git runs. On the lab server it runs it only through the sandbox wrapper `ROBO_GATE` names, by default `~/code/claude-runs/bin/robo-gate` (a private
network namespace, the reviewed venv only); without one there it refuses the push.
Run the gate by hand there the same way (`robo-gate -C <worktree>`), not as a plain `make prepush`.

| target | covers |
|---|---|
| `make common-rules` | the common rules at the top of this file are the ones all three robot repos share (`tools/check_common_rules.sh`) |
| `make image-guard` | every tracked picture, video or container of frames is in `tools/tracked_images.tsv` with its kind and checksum; a diagram that looks like a photograph, or a new `camera` row without the owner's approval, fails ([docs/privacy.md](docs/privacy.md)) |
| `make pytest` | Python tests: bus, controller, console and agent-interface rules on the wire ([docs/agent.md](docs/agent.md)), logger, crash reporting, and the biped's simulated stack through its real `bipedd` (`tests/test_launch_biped.py`, which skips with the reason when the biped checkout has no description or bipedd does not build); `PYTEST_ARGS="<files> -k <expr>"` runs a subset |
| `make host` | the C++ control lease, under ASan/UBSan |
| `make robots-test` | each robot repo's tests against this checkout, the target its description names (`test_target`; the rover `make test`, the biped `make bipedd-test`); not in `make prepush` |
| `make launch-test` | the rover's simulated stack starts, a test controller drives the twin, everything exits cleanly |
| `make wander-test` | the wander behaviour drives the rover's simulated stack from three start poses without touching what its sensor can see ([docs/autonomy.md](docs/autonomy.md)); `make pytest` leaves these slow tests out |
| `make parity-test` | a new rover simulator from the lab simulator service is driven with a gamepad's Intents in a square and seen and mapped like the real one: the twin's pose, camera frames, map tiles and trail, keyframes and the objects its labeller names in them (a fake Ollama), Explore and Stop; and on another one a rectangle marked in the console's Map tab is kept out of while exploring and kept by Save and Load ([docs/lab-server.md](docs/lab-server.md)); skips until the rover's recipe starts its mapper; `make pytest` leaves it out |
| `make playback-test` | a session driven in the rover's simulated stack and recorded is replayed into a fresh twin and reproduces the path ([docs/playback.md](docs/playback.md)); `make pytest` leaves it out |
