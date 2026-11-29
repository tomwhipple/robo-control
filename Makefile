# robo-control. `make` lists the targets and variables.
#
# GNU Make 3.81 (macOS /usr/bin/make) or newer. Runs from the repo root.

.DEFAULT_GOAL := help

##@ Variables
## ROBOT=name   the robot console opens (a name in robots.json); none: the New Connection chooser
## SIM=0|1      console ROBOT=...: 1 (default) starts the robot's local simulation, 0 the real robot
## ARGS="..."   more arguments for the program behind the target (console, cameras, console-fake, logger)
## DEMO=1       console-fake: add the demo agent
## SESSIONS=dir where logger writes and history reads session directories (default ~/robo-sessions)
## LAB_NS=ns    lab-logger-*: the bus namespace the lab server's logger service records (default robo)
## LAB_PORT=n   lab-logger-install: the TCP port the service listens on (default 7448; 0 = any free one)
## LAB_SESSIONS=dir lab-logger-install: the service writes LAB_SESSIONS/LAB_NS (default ~/lab-sessions)
## PYTEST_WORKERS=n  pytest-xdist workers for pytest, console-test, launch-test (default 8, a capped count; 0 = one process)
## WANDER_PLOTS=dir wander-test: keep a PNG of each simulated path there
## PREPUSH_SERIAL=1  prepush: run the gates one at a time, not side by side
## PY=path      the Python interpreter (default: the main checkout's .venv)
## VENV=dir     the virtual environment venv creates (default: the main checkout's .venv)
## ROVER_DIR=dir the rover repo robots-test runs (default: where robots.json or ROBO_ROBOT_PATH_ROVER says)

MAIN    := $(abspath $(shell git rev-parse --path-format=absolute --git-common-dir)/..)
VENV    ?= $(MAIN)/.venv
PY      ?= $(VENV)/bin/python
BUILD   := build
GEN_PY  := $(BUILD)/gen/py
ROBOT   ?=
SIM     ?= 1
export PYTHONPATH := $(CURDIR):$(CURDIR)/$(GEN_PY)

include mk/run.mk mk/console.mk mk/autonomy.mk mk/logger.mk mk/build.mk mk/core.mk mk/test.mk mk/issues.mk mk/housekeeping.mk
