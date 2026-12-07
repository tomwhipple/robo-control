# Autonomy (still the Run section): a behaviour drives the robot by itself (docs/autonomy.md).
.PHONY: wander

wander: proto ## the rover drives itself around its SIMULATION (ARGS="--for 60 --speed 0.3"; start one first: make console ROBOT=rover)
	$(PY) -m robo.autonomy.wander --robot $(or $(ROBOT),rover) $(ARGS)

.PHONY: map-run
map-run: proto ## the Map tab's commands without a window: CMD="explore --wait --time-limit 300", "stop", "new-map", "save NAME", "status" (ROBOT=rover, HOST=rover.local; docs/console.md)
	@test -n "$(CMD)" || { echo 'usage: make map-run CMD="explore --wait" [ROBOT=rover] [HOST=rover.local]   (CMD: explore [--box X0 Y0 X1 Y1] [--time-limit S] [--speed MPS] [--wait] | stop | new-map | save NAME | status)'; exit 64; }
	$(PY) -m robo.maprun --robot $(or $(ROBOT),rover) $(if $(HOST),--connect $(HOST)) $(ARGS) $(CMD)

.PHONY: playback
playback: proto ## replay a recorded session into the rover's SIMULATION and compare (SESSION=<session dir>; ARGS="--report-dir out"; docs/playback.md)
	@test -n "$(SESSION)" || { echo "usage: make playback SESSION=<session directory> [ROBOT=rover] [ARGS=...]"; exit 2; }
	$(PY) -m robo.playback "$(SESSION)" $(if $(ROBOT),--robot $(ROBOT)) $(ARGS)

# The agent interface (docs/agent.md): an MCP server; MCP clients start tools/robo-agent themselves.
.PHONY: agent-chat
BASE_URL ?= http://localhost:11434/v1
agent-chat: proto ## a model behind an OpenAI-compatible endpoint drives the SIMULATION through the agent interface (MODEL=qwen3.5:ctx96k PROMPT="..." [BASE_URL=...] [ARGS="--images"])
	@test -n "$(MODEL)" -a -n "$(PROMPT)" || { echo 'usage: make agent-chat MODEL=<model> PROMPT="<what to do>" [BASE_URL=$(BASE_URL)]'; exit 2; }
	$(PY) -m robo.agent.chat --base-url "$(BASE_URL)" --model "$(MODEL)" $(ARGS) "$(PROMPT)" -- --sim
