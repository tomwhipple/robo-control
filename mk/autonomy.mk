# Autonomy (still the Run section): a behaviour drives the robot by itself (docs/autonomy.md).
.PHONY: wander

wander: proto ## the rover drives itself around its SIMULATION (ARGS="--for 60 --speed 0.3"; start one first: make console ROBOT=rover)
	$(PY) -m robo.autonomy.wander --robot $(or $(ROBOT),rover) $(ARGS)

.PHONY: playback
playback: proto ## replay a recorded session into the rover's SIMULATION and compare (SESSION=<session dir>; ARGS="--report-dir out"; docs/playback.md)
	@test -n "$(SESSION)" || { echo "usage: make playback SESSION=<session directory> [ROBOT=rover] [ARGS=...]"; exit 2; }
	$(PY) -m robo.playback "$(SESSION)" $(if $(ROBOT),--robot $(ROBOT)) $(ARGS)
