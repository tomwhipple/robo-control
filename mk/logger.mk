# Recording (still the Run section).
SESSIONS ?= $(if $(ROBO_SESSIONS_DIR),$(ROBO_SESSIONS_DIR),$(HOME)/robo-sessions)

.PHONY: logger history
logger: proto ## record the bus into session directories (SESSIONS=dir)
	$(PY) -m robo.logger --dir "$(SESSIONS)" $(ARGS)

history: proto ## open the newest recorded session in Rerun
	@d=$$(ls -1dt "$(SESSIONS)"/*/ 2>/dev/null | head -1); \
	test -n "$$d" || { echo "no sessions in $(SESSIONS)"; exit 1; }; \
	$(PY) -m robo.logger.to_rerun --session "$$d"

# The lab server's logger service (docs/lab-server.md): a systemd --user unit running from the main checkout.
LAB_NS       ?= robo
LAB_PORT     ?= 7448
LAB_SESSIONS ?= $(HOME)/lab-sessions
UNIT_DIR     := $(HOME)/.config/systemd/user
SYSTEMCTL    := XDG_RUNTIME_DIR=$${XDG_RUNTIME_DIR:-/run/user/$$(id -u)} systemctl --user
LAB_UNIT     := robo-logger@$(LAB_NS).service

.PHONY: lab-logger-install lab-logger-status lab-logger-uninstall
lab-logger-install: proto ## lab server: install, enable and (re)start the logger service (LAB_NS, LAB_PORT, LAB_SESSIONS)
	@test "$(realpath $(CURDIR))" = "$(realpath $(MAIN))" || { \
	  echo "lab-logger-install: the service runs from the main checkout $(MAIN); run it there"; exit 1; }
	mkdir -p "$(UNIT_DIR)" "$(HOME)/.config/robo-control" "$(LAB_SESSIONS)"
	sed -e 's|@CHECKOUT@|$(MAIN)|g' -e 's|@SESSIONS@|$(LAB_SESSIONS)|g' \
	    -e 's|@PATH@|$(patsubst %/,%:,$(dir $(shell command -v protoc)))/usr/local/bin:/usr/bin:/bin|g' \
	    lab/systemd/robo-logger@.service > "$(UNIT_DIR)/robo-logger@.service"
	printf 'ROBO_ZENOH_LISTEN=tcp/[::]:%s\n' "$(LAB_PORT)" > "$(HOME)/.config/robo-control/logger-$(LAB_NS).env"
	$(SYSTEMCTL) daemon-reload
	$(SYSTEMCTL) enable $(LAB_UNIT)
	$(SYSTEMCTL) restart $(LAB_UNIT)
	@$(SYSTEMCTL) --no-pager status $(LAB_UNIT) | head -4

lab-logger-status: ## lab server: the logger service's unit state, and whether it answers on the bus (LAB_NS)
	-@$(SYSTEMCTL) --no-pager status $(LAB_UNIT) | head -12
	ROBO_NS=$(LAB_NS) $(PY) -m robo.logger.service

lab-logger-uninstall: ## lab server: stop and disable the logger service instance LAB_NS (its sessions stay)
	-$(SYSTEMCTL) disable --now $(LAB_UNIT)
	rm -f "$(HOME)/.config/robo-control/logger-$(LAB_NS).env"
