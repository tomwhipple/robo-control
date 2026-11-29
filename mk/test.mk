##@ Tests: prepush runs host, pytest, robots-test, wander-test and playback-test side by side; each runs alone
.PHONY: test pytest host console-test robots-test launch-test wander-test playback-test prepush rover-built

# pytest-xdist workers: a capped count, never `-n auto`. PYTEST_WORKERS=0 runs one process.
# --dist loadgroup keeps each @pytest.mark.xdist_group on one worker. A venv without
# pytest-xdist (not yet `make venv`) runs one process, with a warning.
PYTEST_WORKERS ?= 8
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
# worktree), and its build is for one of them. So each step that builds it or runs from it holds its lock
# (robo/robot_lock.py): a build alone, and the steps of one checkout together, never another checkout's
# build while they run. A step run by itself builds the rover for this checkout first; prepush's gates
# do not (ROBO_ROVER_BUILT=1): rover-built did, before them.
ROVER_LOCK = $(PY) -m robo.robot_lock --repo $(ROVER_DIR) --checkout $(CURDIR) --label $@ $(if $(ROBO_ROVER_BUILT),,--build) --

test: host pytest ## every test in this repo: host, then pytest (the robots' own tests: robots-test)

pytest: proto ## the Python tests (tests/) but the slow wander_sim ones: bus, controller and console rules on the wire, logger, crash reporting, launch; PYTEST_WORKERS=<n> sets the xdist workers (default 8, 0 = one process)
	$(call run_pytest,$(ROVER_LOCK),-m 'not wander_sim and not playback_sim' tests)

host: core ## core/'s C++ tests, under ASan/UBSan
	ctest --test-dir $(CORE_BUILD) --output-on-failure

console-test: proto ## the controller, console and crash-reporting tests
	$(call run_pytest,QT_QPA_PLATFORM=offscreen,tests/test_controller.py tests/test_console*.py tests/test_crash.py)

robots-test: proto ## each robot repo's own tests (the rover's make test)
	$(ROVER_LOCK) $(MAKE) -C $(ROVER_DIR) test ROBO_CONTROL_DIR=$(CURDIR) PY=$(PY)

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

# The rover side the gates run from (make robo-control): built once for this checkout, alone, before them.
rover-built: generated
	$(PY) -m robo.robot_lock --repo $(ROVER_DIR) --checkout $(CURDIR) --label $@ --build

prepush: ## every gate before main moves: generated and the rover's build first, then host, pytest, robots-test, wander-test and playback-test at the same time (PREPUSH_SERIAL=1: one at a time)
	@ROBO_ROVER_BUILT=1 sh tools/prepush.sh "generated rover-built" host pytest robots-test wander-test playback-test
