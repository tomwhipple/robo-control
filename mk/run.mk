##@ Run
.PHONY: console cameras

console: venv proto ## the New Connection chooser; with ROBOT, its console on its local simulation (SIM=0: the real robot)
	$(PY) -m robo.launch $(if $(ROBOT),--robot $(ROBOT) $(if $(filter 1,$(SIM)),--sim)) $(ARGS)

cameras: venv proto ## open the external-cameras window (cameras.json in the settings directory)
	$(PY) -m robo.console.cameras $(ARGS)
