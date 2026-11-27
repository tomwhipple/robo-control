# robo-control. `make help` lists the targets.
MAIN    := $(abspath $(shell git rev-parse --path-format=absolute --git-common-dir)/..)
VENV    ?= $(MAIN)/.venv
PY      := $(VENV)/bin/python
BUILD   := build
GEN_PY  := $(BUILD)/gen/py
ROBOT   ?= rover
SIM     ?= 0
export PYTHONPATH := $(CURDIR):$(CURDIR)/$(GEN_PY)

.PHONY: help venv proto core test run-console clean
help:
	@grep -E '^[a-z-]+:.*##' $(MAKEFILE_LIST) | sed -E 's/:.*## /\t/'

$(VENV)/.stamp: requirements.txt
	test -x $(PY) || uv venv -q --python 3.14 $(VENV)
	uv pip install -q --python $(PY) -r requirements.txt
	touch $@
venv: $(VENV)/.stamp ## create or refresh the Python environment

$(GEN_PY)/robo_v1_pb2.py: schemas/robo_v1.proto
	mkdir -p $(GEN_PY)
	protoc -Ischemas --python_out=$(GEN_PY) --pyi_out=$(GEN_PY) $<
proto: $(GEN_PY)/robo_v1_pb2.py ## generate the Python message classes

clean: ## remove build/
	rm -rf $(BUILD)

-include mk/*.mk
