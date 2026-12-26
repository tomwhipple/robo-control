##@ Run
.PHONY: console cameras install uninstall

console: venv proto ## the New Connection chooser; with ROBOT, its console on its local simulation (SIM=0: the real robot; VIDEO=1: the simulated cameras record into the session)
	$(PY) -m robo.launch $(if $(ROBOT),--robot $(ROBOT) $(if $(filter 1,$(SIM)),--sim)) $(if $(filter 1,$(VIDEO)),--video) $(ARGS)

cameras: venv proto ## open the external-cameras window (cameras.json in the settings directory)
	$(PY) -m robo.console.cameras $(ARGS)

# The installed app runs the checkout it came from; a worktree is removed once its work lands.
install: venv proto ## install the console as an app running this checkout: macOS /Applications/Robo Control.app (APPS=dir), Linux the XDG menu
	@test "$(realpath $(CURDIR))" = "$(realpath $(MAIN))" || { \
	  echo "install: this is a worktree, which goes away; install from the main checkout $(MAIN)"; exit 1; }
	$(PY) -m robo.console.install $(if $(APPS),--apps $(APPS))

uninstall: ## remove what make install wrote (APPS=dir as for install)
	$(PY) -m robo.console.install --uninstall $(if $(APPS),--apps $(APPS))

.PHONY: lab-services
# Not `venv`: the lab server's environment is installed from reviewed, hash-pinned files only, never by a pull.
lab-services: proto ## on the lab server: install, enable and restart its systemd --user services (lab/systemd; ARGS="--camera NAME=URL")
	@test -x $(PY) || { echo "lab-services: no $(PY): install the reviewed environment first (docs/lab-server.md)" >&2; exit 1; }
	$(PY) tools/lab_services.py install $(ARGS)

.PHONY: lab-tags-sheet lab-calibrate
lab-tags-sheet: ## the lab's tags and the camera calibration board, print-ready: build/lab-tags/lab-tags.pdf (docs/lab-tags.md)
	PYTHONPATH=. $(PY) -m robo.lab.sheet -o build/lab-tags

lab-calibrate: ## a lab camera's intrinsics from the printed board shown to it (ARGS="--camera emeet"; docs/lab-tags.md)
	PYTHONPATH=. $(PY) -m robo.lab.calibrate $(ARGS)
