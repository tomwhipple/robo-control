##@ Run
.PHONY: console cameras

console: venv proto ## the New Connection chooser; with ROBOT, its console on its local simulation (SIM=0: the real robot; VIDEO=1: the simulated cameras record into the session)
	$(PY) -m robo.launch $(if $(ROBOT),--robot $(ROBOT) $(if $(filter 1,$(SIM)),--sim)) $(if $(filter 1,$(VIDEO)),--video) $(ARGS)

cameras: venv proto ## open the external-cameras window (cameras.json in the settings directory)
	$(PY) -m robo.console.cameras $(ARGS)

.PHONY: lab-services
lab-services: venv proto ## on the lab server: install, enable and restart its systemd --user services (lab/systemd; ARGS="--camera NAME=URL")
	$(PY) tools/lab_services.py install $(ARGS)

.PHONY: lab-tags-sheet lab-calibrate
lab-tags-sheet: ## the lab's tags and the camera calibration board, print-ready: build/lab-tags/lab-tags.pdf (docs/lab-tags.md)
	PYTHONPATH=. $(PY) -m robo.lab.sheet -o build/lab-tags

lab-calibrate: ## a lab camera's intrinsics from the printed board shown to it (ARGS="--camera emeet"; docs/lab-tags.md)
	PYTHONPATH=. $(PY) -m robo.lab.calibrate $(ARGS)
