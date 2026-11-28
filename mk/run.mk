##@ Run
.PHONY: console cameras

console: venv proto ## open ROBOT's console: on its local simulation (SIM=0: the real robot); builds the robot repo's side first
	$(PY) -m robo.launch --robot $(ROBOT) $(if $(filter 1,$(SIM)),--sim) $(ARGS)

cameras: venv proto ## open the external-cameras window (cameras.json in the settings directory)
	$(PY) -m robo.console.cameras $(ARGS)
