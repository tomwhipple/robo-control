##@ Build
.PHONY: generated venv proto

generated: venv proto core ## everything the tests build from: the venv, the message classes, the control library

$(VENV)/.stamp: requirements.txt
	test -x $(PY) || uv venv -q --python 3.14 $(VENV)
	uv pip install -q --python $(PY) --upgrade-package protobuf -r requirements.txt
	touch $@
venv: $(VENV)/.stamp ## create or refresh the Python environment

$(GEN_PY)/robo_v1_pb2.py: schemas/robo_v1.proto
	mkdir -p $(GEN_PY)
	@# Into a directory of this run's own, then renamed into place: several runs at once (the lab's units) each succeed.
	@new=$$(mktemp -d $(GEN_PY)/new.XXXXXX) && echo "protoc -Ischemas --python_out=$$new --pyi_out=$$new $<" && \
	protoc -Ischemas --python_out=$$new --pyi_out=$$new $< && \
	{ ! test -x $(PY) || PYTHONPATH=$$new $(PY) -B -c 'import robo_v1_pb2' || { \
	  echo "proto: $(PY) cannot load what $$(protoc --version) generates (above): its protobuf is older than protoc." >&2; \
	  echo "proto: it needs a protobuf no older than protoc. Here: uv pip install --python $(PY) --upgrade 'protobuf<8'." >&2; \
	  echo "proto: on the lab server: a dependency review first (docs/lab-server.md). The classes in $(GEN_PY) are unchanged." >&2; \
	  false; }; } && mv $$new/robo_v1_pb2.py $$new/robo_v1_pb2.pyi $(GEN_PY)/; \
	status=$$?; rm -f $$new/robo_v1_pb2.py $$new/robo_v1_pb2.pyi; rmdir $$new; exit $$status
proto: $(GEN_PY)/robo_v1_pb2.py ## generate the Python message classes
