##@ Run
.PHONY: console cameras

console: venv proto ## the New Connection chooser; with ROBOT, its console on its local simulation (SIM=0: the real robot; VIDEO=1: the simulated cameras record into the session)
	$(PY) -m robo.launch $(if $(ROBOT),--robot $(ROBOT) $(if $(filter 1,$(SIM)),--sim)) $(if $(filter 1,$(VIDEO)),--video) $(ARGS)

cameras: venv proto ## open the external-cameras window (cameras.json in the settings directory)
	$(PY) -m robo.console.cameras $(ARGS)

.PHONY: lab-services
lab-services: venv proto ## on the lab server: install, enable and restart its systemd --user services (lab/systemd; ARGS="--camera NAME=URL")
	$(PY) tools/lab_services.py install $(ARGS)
