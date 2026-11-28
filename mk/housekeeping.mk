##@ Housekeeping
.PHONY: help all clean distclean

help: ## list the targets and variables
	@awk 'BEGIN {FS = ":.*## "} \
	  /^##@ / {printf "\n%s\n", substr($$0, 5); next} \
	  /^## / {printf "  %s\n", substr($$0, 4); next} \
	  /^[a-z][a-z0-9-]*:.*## / {printf "  make %-14s %s\n", $$1, $$2}' $(MAKEFILE_LIST)

all: generated ## everything a fresh checkout needs before the tests or a run

clean: ## delete everything generated that git does not track
	rm -rf $(BUILD)
	find . -name __pycache__ -type d -not -path './.git/*' -not -path './.claude/*' -prune -exec rm -rf {} +

# The venv belongs to the main checkout and every worktree uses it.
distclean: ## clean, plus the venv (main checkout only: worktrees share it)
	@test "$(realpath $(CURDIR))" = "$(realpath $(MAIN))" || { \
	  echo "distclean: this is a worktree; the venv $(VENV) belongs to the main checkout $(MAIN) and is shared. Run it there."; exit 1; }
	$(MAKE) clean
	rm -rf $(VENV)
