##@ Issues: one prioritized list across the robot repos (a GitHub Project; project.json)
.PHONY: issues issues-sync

issues: ## the open issues in the order to take them (ARGS="-n 30", ARGS="--repo rover-bot")
	@$(PY) tools/project.py next $(ARGS)

issues-sync: ## add every open issue of the robot repos that is not on the list yet
	@$(PY) tools/project.py sync $(ARGS)
