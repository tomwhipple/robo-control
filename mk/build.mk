##@ Build
.PHONY: generated venv proto

generated: venv proto core ## everything the tests build from: the venv, the message classes, the control library

$(VENV)/.stamp: requirements.txt
	test -x $(PY) || uv venv -q --python 3.14 $(VENV)
	uv pip install -q --python $(PY) --upgrade-package protobuf -r requirements.txt
	touch $@
venv: $(VENV)/.stamp ## create or refresh the Python environment

$(GEN_PY)/robo_v1_pb2.py: schemas/robo_v1.proto
	mkdir -p $(GEN_PY)/new
	protoc -Ischemas --python_out=$(GEN_PY)/new --pyi_out=$(GEN_PY)/new $<
	@! test -x $(PY) || PYTHONPATH=$(GEN_PY)/new $(PY) -c 'import robo_v1_pb2' || { \
	  echo "proto: $(PY) cannot load what $$(protoc --version) generates (above): its protobuf is older than protoc." >&2; \
	  echo "proto: upgrade it: uv pip install --python $(PY) --upgrade 'protobuf<8'. The classes in $(GEN_PY) are unchanged." >&2; exit 1; }
	mv $(GEN_PY)/new/robo_v1_pb2.py $(GEN_PY)/new/robo_v1_pb2.pyi $(GEN_PY)/
proto: $(GEN_PY)/robo_v1_pb2.py ## generate the Python message classes
