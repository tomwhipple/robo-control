# robo-control. `make` lists the targets and variables.
#
# GNU Make 3.81 (macOS /usr/bin/make) or newer. Runs from the repo root.

.DEFAULT_GOAL := help

##@ Variables
## ROBOT=name   the robot console opens (console; default rover, the names in robots.json)
## SIM=0|1      console: 1 (default) attaches to the robot's local simulation, 0 to the real robot
## ARGS="..."   more arguments for the program behind the target (console, cameras, console-fake, logger)
## DEMO=1       console-fake: add the demo agent
## SESSIONS=dir where logger writes and history reads session directories (default ~/robo-sessions)
## PYTEST_WORKERS=n  pytest-xdist workers for pytest, console-test, launch-test (default 8, a capped count; 0 = one process)
## PREPUSH_SERIAL=1  prepush: run the gates one at a time, not side by side
## PY=path      the Python interpreter (default: the main checkout's .venv)
## VENV=dir     the virtual environment venv creates (default: the main checkout's .venv)
## ROVER_DIR=dir the rover repo robots-test runs (default: where robots.json or ROBO_ROBOT_PATH_ROVER says)

MAIN    := $(abspath $(shell git rev-parse --path-format=absolute --git-common-dir)/..)
VENV    ?= $(MAIN)/.venv
PY      ?= $(VENV)/bin/python
BUILD   := build
GEN_PY  := $(BUILD)/gen/py
ROBOT   ?= rover
SIM     ?= 1
export PYTHONPATH := $(CURDIR):$(CURDIR)/$(GEN_PY)

include mk/run.mk mk/console.mk mk/logger.mk mk/build.mk mk/core.mk mk/test.mk mk/housekeeping.mk
