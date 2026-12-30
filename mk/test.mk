##@ Tests: prepush runs host, pytest, wander-test and playback-test side by side; each runs alone
.PHONY: flaky-check test pytest host console-test robots-test launch-test wander-test playback-test parity-test prepush rover-built biped-built common-rules image-guard hooks

# pytest-xdist workers: a capped count, never `-n auto`. PYTEST_WORKERS=0 runs one process.
# --dist loadgroup keeps each @pytest.mark.xdist_group on one worker. A venv without
# pytest-xdist (not yet `make venv`) runs one process, with a warning.
# Default: one worker per CPU this process may use (nproc follows a taskset), between 4 and 16. Measured on the lab
# server (robo-control#155): the suite's tests spend 1320 s waiting on real time for 274 s of CPU, so the wall time
# follows the number of workers (8: 175 s, 16: 109 s; 6 workers on 12 CPUs: 233 s), while the CPU they use is small
# (2.5 cores on average at 16 workers, once each library has one thread).
PYTEST_WORKERS ?= $(shell n=$$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 8); w=$$n; \
  [ $$w -gt 16 ] && w=16; [ $$w -lt 4 ] && w=4; echo $$w)
PYTEST_PAR = $(if $(filter 0,$(PYTEST_WORKERS)),-p no:xdist,-n $(PYTEST_WORKERS) --dist loadgroup)

# $(call run_pytest,<env assignments>,<pytest arguments>)
define run_pytest
	@par='$(PYTEST_PAR)'; \
	if [ '$(PYTEST_WORKERS)' != 0 ] && ! $(PY) -c 'import xdist' 2>/dev/null; then \
	  echo "WARNING: pytest-xdist is not installed for $(PY) (make venv); running in one process" >&2; \
	  par=''; \
	fi; \
	echo "$(PY) -m pytest -q $$par $(2)"; \
	$(1) $(PY) -m pytest -q $$par $(2)
endef

ROVER_DIR ?= $(shell $(PY) -c "from robo import launch; print(launch.robot_repo('rover'))" 2>/dev/null)

# The rover's checkout is shared by every robo-control checkout on the machine (the main one, each
# worktree); what it builds against this one (roverd) goes into ROVER_BUILD, a directory of this checkout
# (robo/robot_lock.py's build_dir), so other checkouts' gates run from the rover at the same time. Each
# step that builds ROVER_BUILD or runs from it holds its lock: a build alone, this checkout's steps
# together. A step run by itself builds the rover for this checkout first; prepush's gates do not
# (ROBO_ROVER_BUILT=1): rover-built did, before them.
ROVER_BUILD = $(CURDIR)/build/robots/rover
ROVER_LOCK = $(PY) -m robo.robot_lock --repo $(ROVER_DIR) --robot rover --checkout $(CURDIR) --label $@ $(if $(ROBO_ROVER_BUILT),,--build) --

# The biped (robots.json; ROBO_ROBOT_PATH_BIPED=<checkout> names another): what its `make robo-control`
# builds against this checkout (bipedd) goes into BIPED_BUILD, under its lock, as the rover's does. A biped
# checkout without robo/robot.json is not a robot checkout yet: its steps say so and skip, and the tests
# that start its stack (tests/test_launch_biped.py) skip with the same reason.
# `python -m robo.robots ID` prints `<present 0|1> <repo> <test target>` (the description's test_target).
BIPED_INFO := $(shell $(PY) -m robo.robots biped 2>/dev/null)
BIPED_DIR = $(word 2,$(BIPED_INFO))
BIPED_TEST = $(word 3,$(BIPED_INFO))
BIPED_BUILD = $(CURDIR)/build/robots/biped
BIPED_LOCK = $(PY) -m robo.robot_lock --repo $(BIPED_DIR) --robot biped --checkout $(CURDIR) --label $@ --build --
BIPED_SKIP = echo "SKIP: $@, the biped: $(if $(BIPED_DIR),$(BIPED_DIR) has no robo/robot.json,robots.json names no biped) (ROBO_ROBOT_PATH_BIPED=<checkout> names one that has)"
ROVER_TEST = $(or $(word 3,$(shell $(PY) -m robo.robots rover 2>/dev/null)),test)

test: host pytest ## every test in this repo: host, then pytest (the robots' own tests: robots-test)

# PYTEST_ARGS: what pytest runs instead of all of tests/ (`PYTEST_ARGS="tests/test_controller.py -k arm"`).
PYTEST_ARGS ?= tests

pytest: proto ## the Python tests (tests/) but the slow wander_sim ones: bus, controller and console rules on the wire, logger, crash reporting, launch; PYTEST_WORKERS=<n> sets the xdist workers (default one per CPU, 4 to 16; 0 = one process); PYTEST_ARGS="<files> -k <expr>" a subset
	$(call run_pytest,$(ROVER_LOCK),-m 'not wander_sim and not playback_sim and not sim_parity' $(PYTEST_ARGS))

# REPEAT=<n> PYTEST_ARGS="<test ids>": the tests n times, one process each time, and how many runs passed. For proving a
# test holds under load (robo-control#155): start a synthetic load (tools/gate_load.py) beside it.
REPEAT ?= 10
FLAKY_PAR ?= -p no:xdist
MARKS ?= not wander_sim and not playback_sim and not sim_parity
flaky-check: rover-built biped-built ## REPEAT=<n> PYTEST_ARGS="<test ids>": run those tests n times in one process each and count the passes (the load-sensitivity check of robo-control#155)
	@pass=0; i=0; while [ $$i -lt $(REPEAT) ]; do i=$$((i+1)); \
	  if $(PY) -m robo.robot_lock --repo $(ROVER_DIR) --robot rover --checkout $(CURDIR) --label $@ -- \
	       $(PY) -m pytest -q $(FLAKY_PAR) -p no:cacheprovider -m '$(MARKS)' $(PYTEST_ARGS) > build/flaky-run-$$i.log 2>&1; \
	  then pass=$$((pass+1)); echo "run $$i: passed"; else echo "run $$i: FAILED (build/flaky-run-$$i.log)"; fi; done; \
	echo "flaky-check: $$pass of $(REPEAT) passed"; [ $$pass = $(REPEAT) ]

host: core ## core/'s C++ tests, under ASan/UBSan
	ctest --test-dir $(CORE_BUILD) --output-on-failure

console-test: proto ## the controller, console and crash-reporting tests
	$(call run_pytest,QT_QPA_PLATFORM=offscreen,tests/test_controller.py tests/test_console*.py tests/test_crash.py)

robots-test: proto ## each robot repo's tests against this checkout, the target its description names (test_target; the rover: make test, the biped: make bipedd-test); not a gate here: a robot's tests are its repo's gate
	$(ROVER_LOCK) $(MAKE) -C $(ROVER_DIR) $(ROVER_TEST) ROBO_CONTROL_DIR=$(CURDIR) ROBO_CONTROL_BUILD=$(ROVER_BUILD) PY=$(PY)
	@if [ "$(word 1,$(BIPED_INFO))" != 1 ]; then $(BIPED_SKIP); else \
	  echo "$(MAKE) -C $(BIPED_DIR) $(BIPED_TEST)"; \
	  $(BIPED_LOCK) $(MAKE) -C $(BIPED_DIR) $(BIPED_TEST) ROBO_CONTROL_DIR=$(CURDIR) ROBO_CONTROL_BUILD=$(BIPED_BUILD) \
	    PY=$(firstword $(wildcard $(abspath $(BIPED_DIR))/.venv/bin/python) $(PY)) ROBO_PY=$(PY); fi

launch-test: proto ## the simulated stack starts and can be driven
	$(call run_pytest,$(ROVER_LOCK),tests/test_launch.py)

# One simulated stack per start pose, all at once (3 poses, about 2 min).
wander-test: proto ## the wander behaviour in the rover's simulated stack, from several start poses (WANDER_PLOTS=dir keeps the paths)
	@echo "$(PY) -m pytest -q -n 3 -m wander_sim tests/test_wander_sim.py"; \
	$(ROVER_LOCK) $(PY) -m pytest -q -s -n 3 -m wander_sim tests/test_wander_sim.py

# A drive recorded by the logger in one simulated stack, replayed into a second (about 1 min).
playback-test: proto ## a driven session replayed into a fresh rover twin reproduces the path (docs/playback.md)
	@echo "$(PY) -m pytest -q -s -m playback_sim tests/test_playback_sim.py"; \
	$(ROVER_LOCK) $(PY) -m pytest -q -s -m playback_sim tests/test_playback_sim.py

# A new rover simulator from the lab service, with its camera and mapper, driven by a gamepad's Intents (robo-control#153).
parity-test: proto ## a new rover simulator is driven, seen and mapped like the real one: square, camera frames, map, Explore and Stop (needs the rover's recipe with its mapper)
	@echo "$(PY) -m pytest -q -s --durations=0 -m sim_parity tests/test_sim_parity.py"; \
	$(ROVER_LOCK) $(PY) -m pytest -q -s --durations=0 -m sim_parity tests/test_sim_parity.py

# The rover side the gates run from (make robo-control into ROVER_BUILD): built once, alone, before them.
rover-built: generated
	$(PY) -m robo.robot_lock --repo $(ROVER_DIR) --robot rover --checkout $(CURDIR) --label $@ --build

# The biped's side (bipedd into BIPED_BUILD), before the gates, so tests/test_launch_biped.py finds it
# built (it builds it again, quickly, under the same lock). A failed build does not stop the gate here:
# the biped's launch tests then skip, saying the build failed; its own repo's gate is where bipedd is held.
biped-built: generated ## the biped's `make robo-control` into build/robots/biped (SKIP with the reason when the biped checkout has no description)
	@if [ "$(word 1,$(BIPED_INFO))" != 1 ]; then $(BIPED_SKIP); \
	elif ! $(PY) -m robo.robot_lock --repo $(BIPED_DIR) --robot biped --checkout $(CURDIR) --label $@ --build; then \
	  echo "SKIP: $@: the biped's make robo-control failed in $(BIPED_DIR) (above); the biped's launch tests skip"; fi

prepush: ## every gate before main moves: common-rules, image-guard, generated and the robots' builds first, then host, pytest, wander-test, playback-test and parity-test at the same time (PREPUSH_SERIAL=1: one at a time)
	@ROBO_ROVER_BUILT=1 sh tools/prepush.sh "common-rules image-guard generated rover-built biped-built" host pytest wander-test playback-test parity-test

image-guard: ## every tracked picture, video or container of frames is in tools/tracked_images.tsv with its kind and checksum; no camera image is added without the operator's approval (docs/privacy.md)
	@$(PY) -I tools/image_guard.py --check-tracked

common-rules: ## AGENTS.md's common rules are the ones all three robot repos share (tools/check_common_rules.sh)
	@sh tools/check_common_rules.sh

# core.hooksPath is relative, so it holds in every worktree of the clone.
hooks: ## enable the pre-push hook for every worktree of this clone; it runs make prepush (on the lab server through robo-gate)
	git config core.hooksPath .githooks
	@echo "pre-push hook enabled (core.hooksPath = .githooks)"
