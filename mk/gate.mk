ROVER_DIR ?= $(shell $(PY) -c "from robo import launch; print(launch.robot_repo('rover'))" 2>/dev/null)

robots-test: proto ## each robot repo's own tests
	$(MAKE) -C $(ROVER_DIR) robo-test ROBO_CONTROL_DIR=$(CURDIR) PY=$(PY)

launch-test: proto ## the simulated stack starts and can be driven
	$(PY) -m pytest -q tests/test_launch.py

gate: core-test test robots-test ## everything that must pass before main moves
	@echo "gate: all passed"
