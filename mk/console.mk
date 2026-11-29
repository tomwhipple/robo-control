# Console helpers (still the Run section).
.PHONY: console-fake console-shots tick-probe
CONSOLE_SHOTS := $(BUILD)/console-shots

console-fake: proto ## the console against a fake rover, no robot repo (DEMO=1: with the demo agent)
	$(PY) -m robo.testing.fake_session $(if $(filter 1,$(DEMO)),--demo-agent) $(ARGS)

console-shots: proto ## screenshots of the console's tabs (offscreen) into build/console-shots/
	mkdir -p $(CONSOLE_SHOTS)
	for tab in state events setup; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --demo-agent -- --tab $$tab \
	    --screenshot $(CONSOLE_SHOTS)/$$tab.png --screenshot-after 5 --exit-after 6 || exit 1; \
	done

tick-probe: proto ## measure the console's 20 Hz tick with its window active, in the background, minimised and hidden (ARGS="--phases ...")
	$(PY) -m robo.testing.tick_probe $(ARGS)
