# Autonomy (still the Run section): a behaviour drives the robot by itself (docs/autonomy.md).
.PHONY: wander

wander: proto ## the rover drives itself around its SIMULATION (ARGS="--for 60 --speed 0.3"; start one first: make console ROBOT=rover)
	$(PY) -m robo.autonomy.wander --robot $(or $(ROBOT),rover) $(ARGS)
