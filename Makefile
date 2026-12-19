# Support both Rack/plugins/word-generator and a plugin inside the SDK.
RACK_DIR ?= $(if $(wildcard ../plugin.mk),..,../..)

# FLAGS will be passed to both the C and C++ compiler
FLAGS +=
CFLAGS +=
CXXFLAGS +=

# Careful about linking to shared libraries, since you can't assume much about the user's environment and library search path.
# Static libraries are fine, but they should be added to this plugin's build system.
LDFLAGS +=

# Add .cpp files to the build
SOURCES += $(wildcard src/*.cpp)

# Add files to the ZIP package when running `make dist`
# The compiled plugin and "plugin.json" are automatically added.
DISTRIBUTABLES += $(wildcard LICENSE*) $(filter-out res/%Text.svg,$(wildcard res/*.svg))
DISTRIBUTABLES += $(wildcard presets)

# Include the VCV Rack plugin build system
include $(RACK_DIR)/plugin.mk

# Exercise the module's process() method without starting the Rack UI.
.PHONY: test
test: build/test-sequencer
	LD_LIBRARY_PATH="$(RACK_DIR)$${LD_LIBRARY_PATH:+:$$LD_LIBRARY_PATH}" \
	DYLD_LIBRARY_PATH="$(RACK_DIR)$${DYLD_LIBRARY_PATH:+:$$DYLD_LIBRARY_PATH}" \
	./build/test-sequencer

build/test-sequencer: build/tests/Sequencer.cpp.o $(OBJECTS)
	$(CXX) $(CXXFLAGS) -o $@ $^ -L$(RACK_DIR) -lRack

-include build/tests/Sequencer.cpp.d
