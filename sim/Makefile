# OpenWing SITL simulator. Builds the real firmware sources against the simulated HAL.
#   make            build build/openwing_sim (in-house flight model only)
#   make JSBSIM=1   build build-jsbsim/openwing_sim with the JSBSim backend
#                   (run tools/get_jsbsim.sh once first)
#   make run S=scenarios/01_fbwa_flight.scn
#   make test       run every scenario, print a PASS/FAIL table (exit 1 on failure)
CXX      ?= g++
FW       := ../firmware/src
CXXFLAGS ?= -O2 -g
CXXFLAGS += -std=gnu++17 -pthread -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers
INCLUDES := -I hal -I $(FW) -I src -isystem ../firmware/lib/mavlink

FW_SRCS  := $(filter-out $(FW)/io/webserver.cpp,$(wildcard $(FW)/*.cpp $(FW)/*/*.cpp))
SIM_SRCS := $(wildcard src/*.cpp) hal/hal.cpp hal/rtos_sim.cpp stubs/webserver_sim.cpp

B        := build
LDLIBS   :=
ifeq ($(JSBSIM),1)
B        := build-jsbsim
JSB      := $(abspath third_party/jsbsim)
CXXFLAGS += -DOW_JSBSIM -DOW_JSBSIM_ROOT_DEFAULT='"$(abspath third_party/jsbsim-root)"'
INCLUDES += -I $(JSB)/include/JSBSim
LDLIBS   += $(JSB)/lib/libJSBSim.a
endif

FW_OBJS  := $(patsubst $(FW)/%.cpp,$(B)/fw/%.o,$(FW_SRCS))
SIM_OBJS := $(patsubst %.cpp,$(B)/sim/%.o,$(SIM_SRCS))
DEPS     := $(FW_OBJS:.o=.d) $(SIM_OBJS:.o=.d)

$(B)/openwing_sim: $(FW_OBJS) $(SIM_OBJS)
	$(CXX) $(CXXFLAGS) $^ $(LDLIBS) -o $@

# Firmware is compiled with warnings relaxed: it is built as-is, not linted here.
$(B)/fw/%.o: $(FW)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -w $(INCLUDES) -MMD -MP -c $< -o $@

$(B)/sim/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -MMD -MP -c $< -o $@

run: $(B)/openwing_sim
	./$(B)/openwing_sim $(S)

test: $(B)/openwing_sim
	./run_all.sh

clean:
	rm -rf build build-jsbsim

.PHONY: run test clean
-include $(DEPS)
