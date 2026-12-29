# Build and run the library regression tests.
#
#   make host            build and run on the host (SIL-like configuration)
#   make target          build and run on a Cortex-M4F in QEMU (firmware-like configuration)
#   make target-compile  compile every library source with the firmware compiler flags
#
# OPT selects the optimization level for the target (default -O3, like the Release build).
# CONFIG selects the library configuration (#206):
#   default   the defaults of the library headers
#   firmware  as the sensor firmware and the SIL build the library
#             (sw_sensor sw_stm32/Core/Inc/system_configuration.h)

LIB      := ..
OPT      ?= -O3
CONFIG   ?= default
BUILD    := build/$(CONFIG)

INCLUDES := -Istubs -I$(LIB)/Generic_Algorithms -I$(LIB)/NAV_Algorithms \
            -I$(LIB)/Output_Formatter -I$(LIB)/Persistent_Data -I$(LIB)/ARM_math \
            -I$(LIB)/INSLIB

# the software CRC32 also on ARM hosts and in QEMU (the firmware uses the STM32 CRC unit)
DEFINES  := -DCRC32_SOFTWARE

LIB_SOURCES := $(wildcard $(LIB)/Generic_Algorithms/*.cpp $(LIB)/NAV_Algorithms/*.cpp \
                          $(LIB)/Output_Formatter/*.cpp $(LIB)/Persistent_Data/*.cpp)
ARM_MATH_SOURCES := $(wildcard $(LIB)/ARM_math/*.c)
TEST_SOURCES := test_regression.cpp $(LIB)/Output_Formatter/ascii_support.cpp \
                $(LIB)/Output_Formatter/NMEA_format.cpp \
                $(LIB)/Persistent_Data/CRC16_table.cpp $(LIB)/Persistent_Data/CRC32_software.cpp \
                $(LIB)/Persistent_Data/flexible_log_file.cpp $(LIB)/Persistent_Data/persistent_data.cpp \
                $(LIB)/Generic_Algorithms/microphone_analysis.cpp \
                $(wildcard $(LIB)/NAV_Algorithms/*.cpp)
# INSLIB C sources needed by the tested library parts
INSLIB_SOURCES := $(LIB)/INSLIB/kalman_udu.c $(LIB)/INSLIB/linalg.c $(LIB)/INSLIB/miniblas.c \
                  $(LIB)/INSLIB/magnetic_model.c

ifeq ($(CONFIG),firmware)
# the firmware's main AHRS is AHRS_ins_vel_t (INSLIB ins_vel)
CONFIG_DEFINES := -DINS_VEL_2ND_AHRS=1 -DINS_VEL_MAIN_AHRS=1 -DSUPPORT_D_GNSS_ACCURACY=1
INSLIB_SOURCES += $(LIB)/INSLIB/ins_vel.c $(LIB)/INSLIB/geodetic_toolbox.c
else ifneq ($(CONFIG),default)
$(error CONFIG must be default or firmware)
endif
DEFINES  += $(CONFIG_DEFINES)

# language standards and flags as in sw_sensor's release builds (see its README, "Release toolchain")
CXXSTD   := -std=gnu++14 -fno-exceptions -fno-rtti
CSTD     := -std=gnu11

# like sw_sensor's STM32CubeIDE project
TARGET_PREFIX := arm-none-eabi-
TARGET_FLAGS  := -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb
QEMU          := qemu-system-arm -M mps2-an386 -nographic -semihosting-config enable=on,target=native

.PHONY: host target target-compile clean

host:
	mkdir -p $(BUILD)/host
	@for f in $(INSLIB_SOURCES) $(ARM_MATH_SOURCES); do \
	  $(CC) $(CSTD) -O2 -Wall $(INCLUDES) -c $$f -o $(BUILD)/host/$$(basename $$f).o || exit 1; \
	done
	$(CXX) $(CXXSTD) -O2 -Wall -DDEVELOPMENT_ADDITIONS=1 $(DEFINES) $(INCLUDES) $(TEST_SOURCES) \
	  $(patsubst %,$(BUILD)/host/%.o,$(notdir $(INSLIB_SOURCES) $(ARM_MATH_SOURCES))) -lm -o $(BUILD)/test_host
	$(BUILD)/test_host

target:
	mkdir -p $(BUILD)
	$(TARGET_PREFIX)gcc $(TARGET_FLAGS) -O2 $(CSTD) -c target/startup.c -o $(BUILD)/startup.o
	mkdir -p $(BUILD)/target$(OPT)
	@for f in $(INSLIB_SOURCES) $(ARM_MATH_SOURCES); do \
	  $(TARGET_PREFIX)gcc $(TARGET_FLAGS) $(OPT) $(CSTD) -Wall $(INCLUDES) -c $$f -o $(BUILD)/target$(OPT)/$$(basename $$f).o || exit 1; \
	done
	$(TARGET_PREFIX)g++ $(TARGET_FLAGS) $(OPT) $(CXXSTD) -Wall $(DEFINES) $(INCLUDES) --specs=rdimon.specs \
	  -T target/mps2_an386.ld -Wl,--no-warn-rwx-segments $(TEST_SOURCES) \
	  $(patsubst %,$(BUILD)/target$(OPT)/%.o,$(notdir $(INSLIB_SOURCES) $(ARM_MATH_SOURCES))) $(BUILD)/startup.o -lm -o $(BUILD)/test_target$(OPT).elf
	timeout 600 $(QEMU) -kernel $(BUILD)/test_target$(OPT).elf

target-compile:
	mkdir -p $(BUILD)/objects
	@for f in $(LIB_SOURCES); do \
	  echo "$$f"; \
	  $(TARGET_PREFIX)g++ $(TARGET_FLAGS) $(OPT) $(CXXSTD) $(CONFIG_DEFINES) $(INCLUDES) -c $$f -o $(BUILD)/objects/$$(basename $$f).o || exit 1; \
	done
	@for f in $(ARM_MATH_SOURCES) $(INSLIB_SOURCES); do \
	  echo "$$f"; \
	  $(TARGET_PREFIX)gcc $(TARGET_FLAGS) $(OPT) $(CSTD) $(INCLUDES) -c $$f -o $(BUILD)/objects/$$(basename $$f).o || exit 1; \
	done

clean:
	rm -rf build
