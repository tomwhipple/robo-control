# core/: the C++ control rules shared by every adapter. Built with ASan/UBSan for the tests;
# adapters build their own copy through add_subdirectory(core). `make host` runs its tests.
CORE_BUILD := $(BUILD)/core

.PHONY: core
$(CORE_BUILD)/CMakeCache.txt: core/CMakeLists.txt
	cmake -S core -B $(CORE_BUILD) -DCMAKE_BUILD_TYPE=Debug -DROBO_SANITIZE=ON -DROBO_WERROR=ON >/dev/null

core: $(CORE_BUILD)/CMakeCache.txt ## build core/ (C++ control lease) into build/core
	cmake --build $(CORE_BUILD) --parallel
