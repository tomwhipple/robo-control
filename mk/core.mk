# core/: the C++ control rules shared by every adapter. Built with ASan/UBSan for the tests;
# adapters build their own copy through add_subdirectory(core).
CORE_BUILD := $(BUILD)/core

.PHONY: core core-test
$(CORE_BUILD)/CMakeCache.txt: core/CMakeLists.txt
	cmake -S core -B $(CORE_BUILD) -DCMAKE_BUILD_TYPE=Debug -DROBO_SANITIZE=ON -DROBO_WERROR=ON >/dev/null

core: $(CORE_BUILD)/CMakeCache.txt ## build core/ (C++ control lease) into build/core
	cmake --build $(CORE_BUILD) --parallel

core-test: core ## build and run core/'s tests
	ctest --test-dir $(CORE_BUILD) --output-on-failure
