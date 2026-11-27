# Console helpers. `run-console` and `test` live in the top-level Makefile.
.PHONY: console-fake console-shots console-test
CONSOLE_SHOTS := $(BUILD)/console-shots

console-fake: proto ## the console against a fake rover, no robot repo: make console-fake [DEMO=1]
	$(PY) -m robo.testing.fake_session $(if $(filter 1,$(DEMO)),--demo-agent) $(ARGS)

console-shots: proto ## screenshots of the console's tabs (offscreen) into build/console-shots/
	mkdir -p $(CONSOLE_SHOTS)
	for tab in state events setup; do \
	  QT_QPA_PLATFORM=offscreen ROBO_CONFIG_DIR=$(CONSOLE_SHOTS)/cfg ROBO_CRASH_DIR=$(CONSOLE_SHOTS)/crashes \
	  $(PY) -m robo.testing.fake_session --demo-agent -- --tab $$tab \
	    --screenshot $(CONSOLE_SHOTS)/$$tab.png --screenshot-after 5 --exit-after 6 || exit 1; \
	done

console-test: proto ## the controller, console and crash-reporting tests
	QT_QPA_PLATFORM=offscreen $(PY) -m pytest -q tests/test_controller.py tests/test_console.py \
	  tests/test_console_launch.py tests/test_crash.py
