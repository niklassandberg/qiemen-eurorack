PACKAGES       = stages/test stmlib/utils stages stmlib/dsp tides2/ramp

VPATH          = $(PACKAGES)

TARGET         = stages_test
PERF_TARGET    = stages_perf
CLI_TARGET     = stages_cli
BUILD_ROOT     = build/
BUILD_DIR      = $(BUILD_ROOT)$(TARGET)/
COMMON_CC	   = \
		ramp_extractor.cc \
    segment_generator.cc \
		resources.cc \
		units.cc \
		random.cc \
		quantizer.cc \
		braids_quantizer.cc
CC_FILES       = stages_test.cc $(COMMON_CC)
OBJ_FILES      = $(CC_FILES:.cc=.o)
OBJS           = $(patsubst %,$(BUILD_DIR)%,$(OBJ_FILES)) $(STARTUP_OBJ)
DEPS           = $(OBJS:.o=.d)
DEP_FILE       = $(BUILD_DIR)depends.mk
OPEN           = $(shell type -p open || echo xdg-open)

PERF_CC_FILES  = stages_perf.cc $(COMMON_CC)
PERF_OBJ_FILES = $(PERF_CC_FILES:.cc=.o)
PERF_OBJS      = $(patsubst %,$(BUILD_DIR)%,$(PERF_OBJ_FILES)) $(STARTUP_OBJ)
PERF_DEPS      = $(PERF_OBJS:.o=.d)

CLI_CC_FILES   = stages_cli.cc $(COMMON_CC)
CLI_OBJ_FILES  = $(CLI_CC_FILES:.cc=.o)
CLI_OBJS       = $(patsubst %,$(BUILD_DIR)%,$(CLI_OBJ_FILES)) $(STARTUP_OBJ)
CLI_DEPS       = $(CLI_OBJS:.o=.d)

all:  stages_test

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)%.o: %.cc
	g++ -c -DTEST -g -Wall -Werror -msse2 -Wno-unused-variable -O2 -I. $< -o $@

$(BUILD_DIR)%.d: %.cc
	g++ -MM -DTEST -I. $< -MF $@ -MT $(@:.d=.o)

stages_test:  $(OBJS)
	g++ -g -o $(TARGET) $(OBJS) -Wl,-no-pie -lm -lprofiler -L/opt/local/lib

stages_perf: $(PERF_OBJS)
	g++ -g -o $(PERF_TARGET) $(PERF_OBJS) -lm -lprofiler -L/opt/local/lib

depends:  $(DEPS)
	cat $(DEPS) > $(DEP_FILE)

$(DEP_FILE):  $(BUILD_DIR) $(DEPS)
	cat $(DEPS) > $(DEP_FILE)

profile:	stages_perf
	env CPUPROFILE_FREQUENCY=10000 CPUPROFILE=$(BUILD_DIR)/stages.prof ./$(PERF_TARGET) && pprof --pdf ./$(PERF_TARGET) $(BUILD_DIR)/stages.prof > profile.pdf && ${OPEN} profile.pdf

cli: $(CLI_OBJS)
	g++ -g -o $(CLI_TARGET) $(CLI_OBJS) -lm -lprofiler -lboost_program_options -L/opt/local/lib

valgrind:	stages_test
	valgrind --tool=callgrind ./stages_test

perf:		stages_perf
	./stages_perf

clean:
	-rm $(BUILD_DIR)*.*

# Unit tests
UNIT_DIR      = stages/test/unit
UNIT_SOURCES  = $(wildcard $(UNIT_DIR)/*.cc)
UNIT_TARGETS  = $(patsubst $(UNIT_DIR)/%.cc,%,$(UNIT_SOURCES))

UNIT_COMMON_OBJS = $(BUILD_DIR)envelope.o $(BUILD_DIR)resources.o

unit: $(BUILD_DIR) $(UNIT_TARGETS)
	@for t in $(UNIT_TARGETS); do $(BUILD_DIR)$$t || exit 1; done

coverage: clean $(BUILD_DIR)resources.o
	g++ -c -DTEST -g -Wall -Werror -msse2 -Wno-unused-variable -O2 -I. -fprofile-arcs -ftest-coverage stages/envelope.cc -o $(BUILD_DIR)envelope.o
	g++ -c -DTEST -g -Wall -Werror -msse2 -Wno-unused-variable -O2 -I. -fpermissive -fprofile-arcs -ftest-coverage $(UNIT_DIR)/test_envelope.cc -o $(BUILD_DIR)test_envelope.o
	g++ -g -o $(BUILD_DIR)test_envelope $(BUILD_DIR)test_envelope.o $(BUILD_DIR)envelope.o $(BUILD_DIR)resources.o -lm -fprofile-arcs -ftest-coverage
	$(BUILD_DIR)test_envelope
	@gcov -o $(BUILD_DIR) $(BUILD_DIR)envelope.o

$(BUILD_DIR)%.o: $(UNIT_DIR)/%.cc
	g++ -c -DTEST -g -Wall -Werror -msse2 -Wno-unused-variable -O2 -I. -fpermissive $(CXXFLAGS) $< -o $(BUILD_DIR)$(@F)

$(UNIT_TARGETS): %: $(BUILD_DIR)%.o $(UNIT_COMMON_OBJS)
	g++ -g -o $(BUILD_DIR)$@ $(BUILD_DIR)$(@F).o $(UNIT_COMMON_OBJS) -lm $(LINKFLAGS)

unitclean:
	rm -f $(BUILD_DIR)*.o $(BUILD_DIR)/test_envelope

# Functional tests: the firmware's own classes, driven the way stages.cc does,
# checked against the behaviour described in stages/README.md.
FUNC_DIR       = stages/test/functional
FUNC_BUILD_DIR = $(BUILD_DIR)functional/
FUNC_CXXFLAGS  = -DTEST -g -Wall -Werror -msse2 -Wno-unused-variable -O2
FUNC_TARGETS   = $(FUNC_BUILD_DIR)test_segment_generator \
		$(FUNC_BUILD_DIR)test_envelope_mode \
		$(FUNC_BUILD_DIR)test_module_segments \
		$(FUNC_BUILD_DIR)test_module_harmonic \
		$(FUNC_BUILD_DIR)test_module_chain
FUNC_HEADERS   = $(wildcard stages/*.h $(UNIT_DIR)/*.h $(FUNC_DIR)/*.h) \
		$(shell find $(FUNC_DIR)/stub -name '*.h')

FUNC_SG_SOURCES = $(FUNC_DIR)/test_segment_generator.cc \
		stages/segment_generator.cc \
		stages/quantizer.cc \
		stages/resources.cc \
		tides2/ramp/ramp_extractor.cc \
		stmlib/dsp/units.cc \
		stmlib/utils/random.cc

FUNC_EG_SOURCES = $(FUNC_DIR)/test_envelope_mode.cc \
		stages/envelope_mode.cc \
		stages/envelope_manager.cc \
		stages/envelope.cc \
		stages/settings.cc \
		stages/resources.cc

$(FUNC_BUILD_DIR)test_segment_generator: $(FUNC_SG_SOURCES) $(FUNC_HEADERS)
	mkdir -p $(FUNC_BUILD_DIR)
	g++ $(FUNC_CXXFLAGS) -I. $(FUNC_SG_SOURCES) -o $@ -lm

# Built with stub/eg and stub/common first in the include path: the buttons/
# LEDs and the flash are replaced by test versions, everything else is the
# firmware's code.
$(FUNC_BUILD_DIR)test_envelope_mode: $(FUNC_EG_SOURCES) $(FUNC_HEADERS)
	mkdir -p $(FUNC_BUILD_DIR)
	g++ $(FUNC_CXXFLAGS) -I$(FUNC_DIR)/stub/eg -I$(FUNC_DIR)/stub/common -I. \
		$(FUNC_EG_SOURCES) -o $@ -lm

# Whole-module tests (module.h): the real firmware, stages.cc included, with
# only the hardware drivers replaced (stub/hardware) and the flash in memory
# (stub/common). stages.cc is built on its own with its main() renamed, as
# that is the firmware's endless main loop (module.h runs its body). C++17
# for the test panel; -Wno-unused-local-typedefs as in the firmware build.
FUNC_MODULE_CXXFLAGS = $(FUNC_CXXFLAGS) -std=gnu++17 \
		-Wno-unused-local-typedefs \
		-I$(FUNC_DIR)/stub/hardware -I$(FUNC_DIR)/stub/common -I.

FUNC_MODULE_SOURCES = stages/chain_state.cc \
		stages/cv_reader.cc \
		stages/envelope.cc \
		stages/envelope_manager.cc \
		stages/envelope_mode.cc \
		stages/quantizer.cc \
		stages/resources.cc \
		stages/segment_generator.cc \
		stages/settings.cc \
		stages/ui.cc \
		tides2/ramp/ramp_extractor.cc \
		stmlib/dsp/units.cc \
		stmlib/system/system_clock.cc \
		stmlib/utils/random.cc \
		$(FUNC_DIR)/stub/hardware/factory_test_stub.cc

$(FUNC_BUILD_DIR)stages_main.o: stages/stages.cc $(FUNC_HEADERS)
	mkdir -p $(FUNC_BUILD_DIR)
	g++ $(FUNC_MODULE_CXXFLAGS) -Dmain=stages_main -c $< -o $@

$(FUNC_BUILD_DIR)test_module_%: $(FUNC_DIR)/test_module_%.cc \
		$(FUNC_BUILD_DIR)stages_main.o $(FUNC_MODULE_SOURCES) $(FUNC_HEADERS)
	g++ $(FUNC_MODULE_CXXFLAGS) $< $(FUNC_BUILD_DIR)stages_main.o \
		$(FUNC_MODULE_SOURCES) -o $@ -lm

functional: $(FUNC_TARGETS)
	@for t in $(FUNC_TARGETS); do $$t || exit 1; done

# The whole Stages test suite: unit tests, functional tests, and the render
# test (writes the stages_*.wav files to listen to).
test: unit functional stages_test
	./$(TARGET)

.PHONY: unit functional test
