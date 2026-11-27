run-console: venv proto ## open a robot's console: make run-console ROBOT=rover [SIM=1]
	$(PY) -m robo.launch --robot $(ROBOT) $(if $(filter 1,$(SIM)),--sim) $(ARGS)

run-cameras: venv proto ## open the external-cameras window (cameras.json in the settings directory)
	$(PY) -m robo.console.cameras $(ARGS)
