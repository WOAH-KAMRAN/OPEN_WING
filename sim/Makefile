# OpenWing SITL simulator. Builds the real firmware sources against the simulated HAL.
#   make            build build/openwing_sim
#   make run S=scenarios/01_fbwa_flight.scn
#   make test       run every scenario, print a PASS/FAIL table (exit 1 on failure)
CXX      ?= g++
FW       := ../firmware/src
CXXFLAGS ?= -O2 -g
CXXFLAGS += -std=gnu++17 -pthread -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers
INCLUDES := -I hal -I $(FW) -I src -I ../firmware/lib/mavlink

FW_SRCS  := $(filter-out $(FW)/io/webserver.cpp,$(wildcard $(FW)/*.cpp $(FW)/*/*.cpp))
SIM_SRCS := $(wildcard src/*.cpp) hal/hal.cpp hal/rtos_sim.cpp stubs/webserver_sim.cpp

FW_OBJS  := $(patsubst $(FW)/%.cpp,build/fw/%.o,$(FW_SRCS))
SIM_OBJS := $(patsubst %.cpp,build/sim/%.o,$(SIM_SRCS))
DEPS     := $(FW_OBJS:.o=.d) $(SIM_OBJS:.o=.d)

build/openwing_sim: $(FW_OBJS) $(SIM_OBJS)
	$(CXX) $(CXXFLAGS) $^ -o $@

# Firmware is compiled with warnings relaxed: it is built as-is, not linted here.
build/fw/%.o: $(FW)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -w $(INCLUDES) -MMD -MP -c $< -o $@

build/sim/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -MMD -MP -c $< -o $@

run: build/openwing_sim
	./build/openwing_sim $(S)

test: build/openwing_sim
	./run_all.sh

clean:
	rm -rf build

.PHONY: run test clean
-include $(DEPS)
