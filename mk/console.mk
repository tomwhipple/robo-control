# Console helpers (still the Run section).
.PHONY: console-fake console-shots console-shots-late console-shots-director console-shots-join tick-probe
CONSOLE_SHOTS := $(BUILD)/console-shots

console-fake: proto ## the console against a fake rover, no robot repo (DEMO=1: with the demo agent)
	$(PY) -m robo.testing.fake_session $(if $(filter 1,$(DEMO)),--demo-agent) $(ARGS)

console-shots: proto ## screenshots of the console's tabs (offscreen; the Map tab at its smallest and largest size) into build/console-shots/
	mkdir -p $(CONSOLE_SHOTS)
	for tab in state events setup; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --demo-agent -- --tab $$tab \
	    --screenshot $(CONSOLE_SHOTS)/$$tab.png --screenshot-after 5 --exit-after 6 || exit 1; \
	done
	for size in 1220x760 2560x1440; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --slam --slam-speed 2 -- --tab map --size $$size \
	    --screenshot $(CONSOLE_SHOTS)/map-$$size.png --screenshot-after 24 --exit-after 25 || exit 1; \
	done
	for size in 1220x760 2560x1440; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --mapper --mapper-speed 3 -- --tab map --size $$size \
	    --fill map_tab.map_name=kitchen:3 --press map_tab.explore_button:5 \
	    --screenshot $(CONSOLE_SHOTS)/mapper-exploring-$$size.png --screenshot-after 13 --exit-after 14 || exit 1; \
	done
	QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	$(PY) -m robo.testing.fake_session --mapper --mapper-speed 3 -- --tab map --size 1220x760 \
	  --fill map_tab.map_name=kitchen:3 --press map_tab.explore_button:5 --press map_tab.save_button:21 \
	  --screenshot $(CONSOLE_SHOTS)/mapper-done-1220x760.png --screenshot-after 23 --exit-after 24 || exit 1
	QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	$(PY) -m robo.testing.fake_session --slam-recording robo/testing/data/rover_tour_b_map.bin --slam-speed 2 -- --tab map --size 1220x760 \
	  --screenshot $(CONSOLE_SHOTS)/map-recorded-1220x760.png --screenshot-after 27 --exit-after 28 || exit 1
	# The wheel-grip layer on its own (occupancy off), from the fake room (the recorded map has no such layer).
	QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	$(PY) -m robo.testing.fake_session --slam --slam-speed 2 -- --tab map --size 1220x760 \
	  --tick map_tab.layer_boxes.surface_gain:3 --tick map_tab.layer_boxes.occupancy=0:3 \
	  --screenshot $(CONSOLE_SHOTS)/map-surface-gain-1220x760.png --screenshot-after 24 --exit-after 25 || exit 1
	# New map while the mapper restarts (silent for 12 s, as roverslam is): the tab says so, in place of a lost robot.
	QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	$(PY) -m robo.testing.fake_session --mapper --mapper-speed 3 --mapper-restart 12 -- --tab map --size 1220x760 \
	  --press map_tab.explore_button:4 --press map_tab.stop_button:9 --press map_tab.new_map_button:12 \
	  --screenshot $(CONSOLE_SHOTS)/mapper-restarting-1220x760.png --screenshot-after 18 --exit-after 19 || exit 1
	# Off limits: two rectangles marked while the mapper explores (as two drags in marking mode), at both sizes.
	for size in 1220x760 2560x1440; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --mapper --mapper-speed 3 -- --tab map --size $$size \
	    --press map_tab.explore_button:5 --mark '0.9 -0.95 1.6 -0.3:7' --mark '-0.9 1.2 -0.2 1.8:9' \
	    --screenshot $(CONSOLE_SHOTS)/mapper-off-limits-$$size.png --screenshot-after 15 --exit-after 16 || exit 1; \
	done
	# The robot's viewpoint: the camera inset (the fake mast camera, on by default) and the field-of-view wedge while
	# the mapper explores, on a rover whose range sensor hears no echo (no sonar cone), at both sizes.
	for size in 1220x760 2560x1440; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg-camera ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --mapper --mapper-speed 3 --no-sonar -- --tab map --size $$size \
	    --press map_tab.explore_button:5 \
	    --screenshot $(CONSOLE_SHOTS)/map-camera-$$size.png --screenshot-after 13 --exit-after 14 || exit 1; \
	done
	# A clicked label: the frame the crate was seen in, its box outlined, in the side panel.
	for size in 1220x760 2560x1440; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg-camera ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --mapper --mapper-speed 3 --no-sonar -- --tab map --size $$size \
	    --press map_tab.explore_button:5 --click '1.9 0.9:11' \
	    --screenshot $(CONSOLE_SHOTS)/map-object-frame-$$size.png --screenshot-after 14 --exit-after 15 || exit 1; \
	done
	# The mouse over the crate: its keyframe picture (robo/testing/keyframe_server.py), at both sizes.
	for size in 1220x760 2560x1440; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --mapper --mapper-speed 3 -- --tab map --size $$size \
	    --press map_tab.explore_button:5 --hover '1.9 0.9:11' \
	    --screenshot $(CONSOLE_SHOTS)/map-object-picture-$$size.png --screenshot-after 13 --exit-after 14 || exit 1; \
	done
	# The biped (robo/testing/fake_biped.py): taken and armed, at both sizes; then the setup tab; then a fall.
	for size in 1220x760 1440x900; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg-biped ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --description robo/testing/fake_biped.json -- --tab state --size $$size \
	    --press bar.take:2 --press bar.arm:3 \
	    --screenshot $(CONSOLE_SHOTS)/biped-armed-$$size.png --screenshot-after 5 --exit-after 6 || exit 1; \
	done
	QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg-biped ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	$(PY) -m robo.testing.fake_session --description robo/testing/fake_biped.json -- --tab setup \
	  --screenshot $(CONSOLE_SHOTS)/biped-setup.png --screenshot-after 4 --exit-after 5 || exit 1
	# The biped's command line (the Command line tab): taken, `tether` and `stat` answered, `run` refused under its
	# line, at both sizes; then a STOP, which turns the input off and says why.
	for size in 1220x760 1440x900; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg-biped ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --description robo/testing/fake_biped.json -- --tab cli --size $$size \
	    --press bar.take:2 --fill cli_tab.line=tether:3 --press cli_tab.send_button:3.2 \
	    --fill cli_tab.line=stat:3.6 --press cli_tab.send_button:3.8 --fill cli_tab.line=run:4.2 \
	    --press cli_tab.send_button:4.4 --fill 'cli_tab.line=help:4.8' \
	    --screenshot $(CONSOLE_SHOTS)/biped-cli-$$size.png --screenshot-after 6 --exit-after 7 || exit 1; \
	done
	QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg-biped ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	$(PY) -m robo.testing.fake_session --description robo/testing/fake_biped.json -- --tab cli --size 1220x760 \
	  --press bar.take:2 --fill cli_tab.line=tether:3 --press cli_tab.send_button:3.2 --press bar.stop:4 \
	  --screenshot $(CONSOLE_SHOTS)/biped-cli-stopped-1220x760.png --screenshot-after 6 --exit-after 7 || exit 1
	# The fall at the default size and at the smallest (1220 asks for the window's minimum, which a robot
	# with ARM raises a little): the safety bar at its most crowded.
	for size in 1220x760 1440x900; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg-biped ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --description robo/testing/fake_biped.json --biped-fall 5 -- --tab state \
	    --size $$size --press bar.take:2 --press bar.arm:3 \
	    --screenshot $(CONSOLE_SHOTS)/biped-fallen-$$size.png --screenshot-after 8 --exit-after 9 || exit 1; \
	done
	$(MAKE) --no-print-directory console-shots-late
	$(MAKE) --no-print-directory console-shots-director
	$(MAKE) --no-print-directory console-shots-join

# Two saved maps of the fake room in the join preview (rover-bot#164), B placed by hand: not checked yet (the robot's answer dashed),
# then checked, then far off and contradicted.
console-shots-join: proto ## screenshots of the Map tab's join preview with map B placed by hand into build/console-shots/
	mkdir -p $(CONSOLE_SHOTS)
	for shot in "placed 1220x760 0.5 0.3 12 99" "placed 2560x1440 0.5 0.3 12 99" "checked 1220x760 0.3 0.2 5 20" \
	    "contradicted 1220x760 1.6 0.3 12 20"; do \
	  set -- $$shot; \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --mapper --mapper-speed 3 -- --tab map --size $$2 \
	    --press map_tab.explore_button:4 --press map_tab.stop_button:10 --fill map_tab.map_name=lab:11 --press map_tab.save_button:12 \
	    --fill map_tab.map_name=hall:13.5 --press map_tab.save_button:14.5 --press map_tab.preview_button:16 \
	    --press map_tab.place_button:18 --place-b "$$3 $$4 $$5:19" --press map_tab.check_button:$$6 \
	    --screenshot $(CONSOLE_SHOTS)/join-$$1-$$2.png --screenshot-after 22 --exit-after 22.5 || exit 1; \
	done

# A console that joins 7 s into a run (21 s of the room's time): the home marker (MapStatus.home_map) and the path driven
# before it existed, which the rover's MapTrail brings (robo-control#148, rover-bot#163).
console-shots-late: proto ## screenshot of a console that joined mid-run: home marker and the path so far, into build/console-shots/
	mkdir -p $(CONSOLE_SHOTS)
	QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	$(PY) -m robo.testing.fake_session --mapper --mapper-speed 3 --mapper-head-start 7 -- --tab map --size 1220x760 \
	  --screenshot $(CONSOLE_SHOTS)/map-late-home-trail-1220x760.png --screenshot-after 7 --exit-after 8

# The instruction row of the Map tab (robo-control#122): External chosen, a goal and two hints sent to a real director
# (stand-in model), then a run; the row shows what the director holds and its last choice. Both sizes.
console-shots-director: proto ## screenshots of the Map tab's instruction to the director into build/console-shots/
	mkdir -p $(CONSOLE_SHOTS)
	for size in 1220x760 2560x1440; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --mapper --mapper-speed 3 --director -- --tab map --size $$size \
	    --fill map_tab.director_combo=External:3 --fill map_tab.map_name=kitchen:3 \
	    --fill 'map_tab.instruction_edit=Find the bedroom. Try exploring through the door.:7' --press map_tab.set_goal_button:8 \
	    --fill 'map_tab.instruction_edit=the hallway has different carpet:9' --press map_tab.add_hint_button:10 \
	    --fill 'map_tab.instruction_edit=the doorway, not the door: the door stands open at 90 degrees:11' --press map_tab.add_hint_button:12 \
	    --press map_tab.explore_button:14 --fill 'map_tab.instruction_edit=a half-typed hint:15' \
	    --screenshot $(CONSOLE_SHOTS)/director-instruction-$$size.png --screenshot-after 21 --exit-after 22 || exit 1; \
	done
	# A question to the director (robo-control#173) during a run: asked of the fake rover's simulated cameras and the map, the
	# stand-in model's answer listed under the row with the pictures' times and the measured pose; a second one being typed.
	for size in 1220x760 2560x1440; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --mapper --mapper-speed 3 --director -- --tab map --size $$size \
	    --press map_tab.explore_button:5 --fill 'map_tab.question_edit=Is the rover facing the crate, and how far from it?:9' \
	    --press map_tab.ask_button:10 --fill 'map_tab.question_edit=What is behind the rover?:14' \
	    --screenshot $(CONSOLE_SHOTS)/director-question-$$size.png --screenshot-after 16 --exit-after 17 || exit 1; \
	done

tick-probe: proto ## measure the console's 20 Hz tick with its window active, in the background, minimised and hidden (ARGS="--phases ...")
	$(PY) -m robo.testing.tick_probe $(ARGS)
