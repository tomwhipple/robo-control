# Recording (still the Run section).
SESSIONS ?= $(if $(ROBO_SESSIONS_DIR),$(ROBO_SESSIONS_DIR),$(HOME)/robo-sessions)

.PHONY: logger history labeller
logger: proto ## record the bus into session directories (SESSIONS=dir)
	$(PY) -m robo.logger --dir "$(SESSIONS)" $(ARGS)

history: proto ## open the newest recorded session in Rerun
	@d=$$(ls -1dt "$(SESSIONS)"/*/ 2>/dev/null | head -1); \
	test -n "$$d" || { echo "no sessions in $(SESSIONS)"; exit 1; }; \
	$(PY) -m robo.logger.to_rerun --session "$$d"

labeller: proto ## name what the robots' keyframes show with the local vision model and publish the objects (ARGS="--model M --host URL"; docs/labeller.md)
	$(PY) -m robo.labeller $(ARGS)
