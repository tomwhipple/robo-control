# Rehearsal of the `robo-core` move (2026-12-25, robo-control#34)

[plan.md](../plan.md) §9 moves `schemas/` and `core/` into a repo of their own that robo-control, rover-bot and biped-robot
pin as a submodule. This is the record of doing it on local clones, with nothing pushed: what builds, what the plan does not
mention, and the steps for the real move.

**Result.** All three repos build and pass their host tests on the submodule. Each repo's change also works beside an
unchanged neighbour, in both directions, so **the three can land one after another**: the plan's "one change, no open
branches anywhere" is not needed. One step only Tom can do comes first: create the empty repo.

Bases: robo-control `0da35c4`, rover-bot `5883b39`, biped-robot `8af1e59`.

## What moves

| What | Where it goes |
|---|---|
| `core/` (`CMakeLists.txt`, two headers, one source, two tests), `schemas/robo_v1.proto` | `robo-core`, same paths, with their 43 commits; the trees are identical to robo-control's |
| new in `robo-core` | `Makefile` (`host`, `proto`, `prepush`), pre-push hook, README, `.gitignore` |
| new in each of the three repos | the submodule `robo-core/`, `tools/robo_core.sh` and `mk/robo_core.mk` (the same files in each) |
| robo-control | `core` and `schemas` become symlinks into `robo-core/`, so no build rule changes; the logger's manifest names robo-core's commit |
| rover-bot, biped-robot | `ROBO_CORE_DIR` (default `robo-core`) replaces `ROBO_CONTROL_DIR` in the CMake projects, the cross build and the deploy |

`ROBO_CONTROL_DIR` stays in both robot repos: their Python tests run in robo-control's venv and import its `robo` package.
After the move an adapter builds without robo-control; its tests still need it.

`docs/interfaces.md` stays here. No shared C++ perception code exists in robo-control today, so none moves.

**History.** `git subtree split` takes one directory and puts it at the root, so the extraction is `git filter-branch` with
an index filter. It also rewrites a bare `#N` in the old messages to `robo-control#N`. Otherwise GitHub would link them to
robo-core's own issues, and two of them ("Fixes #91", "Closes #172") would be closing keywords there.

## What else depends on it

Found by building and trying, not in plan.md:

1. **A pull or a new worktree does not check the submodule out.** `git worktree add` leaves `robo-core/` empty, `git pull`
   moves the pin and leaves the old files. The gate cannot fetch it: its sandbox has no network. `tools/robo_core.sh`, run
   by every Makefile, puts the pinned commit in place from the main checkout's copy, without network (0.04 s; 0.006 s when there is
   nothing to do). It leaves a `robo-core/` at a commit that was never pinned alone, because that is somebody's work.
2. **`git worktree remove` refuses a worktree whose submodule is checked out**, even a clean one; it needs `--force`.
   `git submodule deinit` does not help, and it unregisters the submodule for every worktree of the clone. The weekly clean-up's
   prompt (`claude-runs/prompts/cleanup.md`) forbids `--force`, so it would stop removing worktrees.
3. **Ten lab services run `make proto` in the main checkout when they start.** After a pull they would all try to update the
   submodule together. The script takes a lock; ten copies of it at once were tried and all succeeded (the services themselves were not).
4. **A one-commit schema difference breaks the rover's Python tests** if they use the rover's own pin: `robo.mapcontrol` names
   the newest messages when imported (one commit behind: `REFUSAL_NOT_CONTINUED` missing). The Python tests therefore keep
   using the schema of the robo-control checkout they import, as today; only the C++ uses the robot's pin.
5. **biped-robot's pre-push hook would not run its bipedd gate for a push that only moves the pin**: `robo-core` is not in its path list.
   The patch adds it. The other two repos' `gate_plan.py` already run everything for it.
6. **An empty `robo-core/` answers git questions as the repo around it.** `git -C robo-core rev-parse HEAD` then prints the
   wrong repo's commit, which would go into a deploy manifest or a recording. The logger and the rover's `cross.sh` now check first
   (biped's `cross.sh` already did).
7. **The dirty check of an unpatched robot repo goes blind.** `git status -- core schemas` in robo-control sees only the
   symlinks, so an edited `robo-core/` is reported clean. This lasts until that repo has its own submodule.
8. **The deploy manifest's `robo_control_commit` becomes `robo_core_commit`** (and `_dirty`), in both robots' `manifest.sh`,
   `deploy.sh`, `deploy-send.sh`, `deployed.sh` and tests. `deployed.sh` still reads a manifest with the old names, as the Pis
   hold one until the next deploy. That fallback was run by hand for the rover, not for the biped, and has no test yet.
9. **A `robo-core/` that is not at its pin makes the checkout dirty**: `git describe --dirty` says so, and `robo/crash.py` then
   files no crash issue.
10. **The night training must not need it.** `robot-mjx` is a biped clone that is reset every night. In biped-robot only the
    bipedd, tidy, cross and deploy targets touch the submodule, so training never waits for a fetch.
11. Not caused by the move: robo-control's `biped-built` fails in a fresh biped clone, because the command envelope needs
    `gymnasium`, which robo-control's venv lacks. `make envelope` in the biped repo once cures it.
12. Not caused by the move either: the rover's `pi-test` fails in `test_slam_run` until `make proto` has run in the robo-control
    checkout beside it. It failed so in one rehearsal run and passed (96 of 96) once `proto` was there; the untouched rover repo does the same.

## What was run

`before` is the untouched clones, `after` the moved ones, both on mira in a private network namespace, 8 CPUs, nice 10.

| Repo | Test | before | after |
|---|---|---|---|
| robo-core | `make prepush`: schema for Python and C++, 2 C++ tests under ASan/UBSan | - | 2 passed, 2 s |
| robo-control | `make proto host` | 2 passed | 2 passed, 2 s |
| robo-control | pytest without the simulator tests | 1877 passed, 12 skipped | 1879 passed, 10 skipped, 307 s |
| rover-bot | `make roverd roverslam` | built, 59 s | built, 62 s |
| rover-bot | `roverd-test` | 86 passed | 86 passed, 58 s |
| rover-bot | `roverslam-test`, `slam-cv-test`, `pi-test`, `mypy`, `image-guard` | pass | pass (`pi-test` on its second run, item 12) |
| rover-bot | the 8 wire-format test files of `sim/tests` (no simulator) | 51 passed | 51 passed |
| biped-robot | `make bipedd-gate` (bipedd against the link twin on loopback) | 59 passed | 59 passed, 76 s |
| biped-robot | `tests/test_pi_deploy.py` | 103 passed, 8 skipped | 103 passed, 8 skipped |

The two more passes in robo-control are the biped launch tests, skipped `before` because of item 11.

Also run on the moved clones:

- `make cross-gate` in the pinned image: biped 14 s, rover 112 s, both pass; the manifests name robo-core's commit, clean.
- Old rover-bot and biped-robot beside the new robo-control, through the symlinks: `roverd-test` 86 passed, `bipedd-gate` 59 passed,
  biped's `cross-gate` passed. New ones beside the old robo-control: `roverd-test` 86 passed, `bipedd-gate` 59 passed.
- Both robots pinned one schema commit behind robo-control: the same two test sets pass with the same counts.
- Checkouts already built, moved forward in place, back, and forward again: every build succeeded without a clean.
- clang-tidy on bipedd and on three of the rover's files; the rover's `deploy-dry-run`.

**Not run:** `wander-test`, `playback-test`, `parity-test`, the rover's `sim-test` but for the wire files, and in robo-control
`test_launch.py`, `test_labsim.py`, `test_agent_sim.py` and two launcher tests of `test_logger_service.py` (all start the
rover's twin); the rover's cppcheck, full tidy, OpenCV and sketch gates; biped-robot's other gates; a complete `make prepush`
in any repo; anything on macOS; a real deploy; a fetch from GitHub.

## The real move

The scripts are on mira in `~/code/claude-runs/scratch/robo-core-rehearsal/`, not here: they hold mira's paths, and the patches
go stale as `mk/slam.mk` and the deploy scripts change. `rehearse.sh DIR` does the whole move locally in about 10 s,
`test.sh DIR LABEL REPO...` runs the table above.

| # | Step | Time |
|---|---|---|
| 0 | **Tom:** create the empty public repo `tomwhipple/robo-core` and give `hermes-tmw` write access (an agent's account cannot create it) | 2 min |
| 1 | Put the current `origin/main` commits in `bases.txt`, run `rehearse.sh`, mend any patch that no longer applies, run `test.sh` | 20 min |
| 2 | Push `robo-core`: the history, then the commit with its gate | 2 min |
| 3 | **robo-control**, in a fresh worktree: `git rm -r core schemas`, `git submodule add ../robo-core robo-core`, the symlinks, the patch, the documents; full gate; land | 15 min |
| 4 | On mira's main checkout: pull, `sh tools/robo_core.sh`, restart the lab services one at a time and check them | 5 min |
| 5 | **rover-bot**, the same way; full gate; land; pull the main checkout and run the script | 20 min |
| 6 | **biped-robot**, the same way; full gate; land; pull the main checkout and run the script | 35 min |
| 7 | The common rules in all three repos, the clean-up prompt, plan.md §4 and §9, both robots' README and AGENTS.md | 15 min |

**About two hours, most of it gates.** The gate times are estimates from recent logs and notes, not measured here; the
rehearsed work itself took seconds and its tests about 15 minutes. robo-control goes first because its symlinks keep every
existing rover and biped branch building; stopping after any step leaves everything working. Step 4 needs no recording or
drive in progress.

**Open branches.** No open pull request (none in robo-control, 2 in rover-bot, 12 in biped-robot) touches a file the patches change.
Local branches that do will conflict in a few lines when rebased: 17 in rover-bot, nearly all in `mk/slam.mk`, many of them old;
in biped-robot `fw/88-leg-odom-link` and `console/v2`. A robo-control branch that changes the schema must redo that change
in robo-core; none is waiting today.

## What changes for daily work

- **Worktrees:** created as before; the first `make` fills `robo-core/`. Removing one takes `--force`, after checking that
  `git status` is clean. Never `git submodule deinit` in a worktree.
- **Gates:** `robo-gate` and `rover-gate` need no change. robo-control's gate builds the rover on the *rover's* pin.
- **A schema change** becomes a commit in robo-core and a new pin in each repo that uses it, robo-control first. The schema
  changed in 31 commits in December so far, so this is the move's lasting cost. `ROBO_CORE_DIR=<checkout>` builds
  against an unpinned robo-core meanwhile.
- **Cross builds and `make deploy`:** the same commands. The container mounts `robo-core/core` and `robo-core/schemas`. The next
  deploy to each Pi installs newly built programs and a manifest with the new names.
- **Tom's Mac:** `git pull`, then `make console` as usual; the first `make` fetches robo-core from GitHub, so it needs the
  network once, and again whenever the pin has moved. Git shows `robo-core` as modified between the pull and that `make`.
- **On GitHub's web pages** links into `schemas/` or `core/` from robo-control's documents stop working and should point to robo-core.

## Rollback

Per repo, in any order: revert the two commits (or go back to the
commit before), then `make`. Tried: the files return as real directories and everything builds without a clean. An untracked
`robo-core/` stays behind and can be deleted. A schema change made in robo-core after the move must be copied back by hand.
A Pi needs nothing until its next deploy. The `robo-core` repo can stay, unused.

## Open decisions

| Decision | Recommendation |
|---|---|
| All at once on a cleared night, or one repo after another | **One after another**, robo-control first. Both mixed states were tested |
| Keep the `core` and `schemas` symlinks in robo-control | **Yes**, until no live rover or biped branch predates the move; then decide again |
| The submodule's URL | **Relative (`../robo-core`)**: follows each clone's own origin, https or ssh, and is what was rehearsed |
| Which schema the robots' Python tests use | **robo-control's**, as today (item 4). It also tests old and new pins against each other |
| `robo_core_commit` in `Info` and the console's warning (issue step 3) | **A separate change after the move.** It adds a schema field and touches both adapters and the console; not rehearsed |
| Removing worktrees in the scheduled clean-up | **Allow `--force` only after `git status --porcelain` is empty** and nothing uses the worktree |
| Pushing a pin whose commit is not on GitHub | **Set `push.recurseSubmodules=check` in `make hooks`**, so git refuses such a push; not tried |
| Enforcing "additive only" | **A check in robo-core's gate** that compares the schema with `origin/main`'s, soon after the move |
| robo-core under the common rules | **Yes**: name it in the shared section, with the new hash in all repos |
