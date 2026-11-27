run-console: venv proto ## open a robot's console: make run-console ROBOT=rover [SIM=1]
	$(PY) -m robo.launch --robot $(ROBOT) $(if $(filter 1,$(SIM)),--sim) $(ARGS)
