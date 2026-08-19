# ============================================================================
#  MSP432 Rider Assistance System -- firmware build
#
#  Targets:
#    make            Build the host unit tests + SIL harness (default)
#    make test       Build and run all unit tests
#    make sil        Build the software-in-the-loop harness (build/sil)
#    make run-sil    Build and run the SIL harness
#    make firmware   Cross-compile the MSP432 image (needs arm-none-eabi-gcc)
#    make size       Report the firmware section sizes
#    make clean      Remove all build artefacts
#
#  The host tools (tests, SIL) build with the native gcc; `firmware` uses the
#  ARM bare-metal toolchain. Missing the ARM toolchain does not block tests.
# ============================================================================

BUILD      := build
FW         := firmware
INC        := -I$(FW)/include -I$(FW)

# ---- Source groups ---------------------------------------------------------
CORE_SRC := \
  $(FW)/src/util/ring_buffer.c \
  $(FW)/src/util/filters.c \
  $(FW)/src/util/mathutil.c \
  $(FW)/src/util/crc.c \
  $(FW)/src/util/log.c \
  $(FW)/src/fusion/matrix.c \
  $(FW)/src/fusion/kalman.c \
  $(FW)/src/fusion/attitude_kf.c \
  $(FW)/src/fusion/nav_kf.c \
  $(FW)/src/fusion/range_kf.c \
  $(FW)/src/drivers/mpu6050.c \
  $(FW)/src/drivers/gps_nmea.c \
  $(FW)/src/drivers/vision.c \
  $(FW)/src/drivers/ultrasonic.c \
  $(FW)/src/drivers/motor.c \
  $(FW)/src/app/perception.c \
  $(FW)/src/app/hazard_fsm.c \
  $(FW)/src/app/telemetry.c \
  $(FW)/src/app/scheduler.c \
  $(FW)/src/app/health.c \
  $(FW)/src/app/rider_system.c

SIM_SRC  := $(FW)/src/hal/hal_host.c $(FW)/src/sim/imu_model.c

# ---- Host toolchain --------------------------------------------------------
CC       := gcc
HOSTFLAGS := -std=c11 -O2 -g -DRAS_HOST $(INC) -Itests \
  -Wall -Wextra -Werror -Wshadow -Wconversion -Wno-sign-conversion \
  -Wpointer-arith -Wcast-align -Wstrict-prototypes -Wundef
LDLIBS   := -lm

TESTS := test_matrix test_filters test_gps test_hazard test_fusion test_vision test_system

# ---- Cross toolchain (MSP432 / Cortex-M4F) --------------------------------
CROSS    := arm-none-eabi-
ARMCC    := $(CROSS)gcc
ARMOBJCOPY := $(CROSS)objcopy
ARMSIZE  := $(CROSS)size
ARCHFLAGS := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
ARMFLAGS := $(ARCHFLAGS) -std=c11 -Os -g -DRAS_TARGET $(INC) \
  -ffunction-sections -fdata-sections -Wall -Wextra \
  -Wno-unused-parameter
ARMLDFLAGS := $(ARCHFLAGS) -T$(FW)/ld/msp432p401r.ld -nostartfiles \
  -Wl,--gc-sections -Wl,-Map=$(BUILD)/firmware.map --specs=nano.specs -lm

TARGET_SRC := $(CORE_SRC) \
  $(FW)/src/hal/hal_msp432.c \
  $(FW)/src/app/main.c \
  $(FW)/board/startup_msp432p401r.c

# ---------------------------------------------------------------------------
.PHONY: all test sil run-sil firmware size clean dirs

all: test sil

dirs:
	@mkdir -p $(BUILD)

# ---- Unit tests ------------------------------------------------------------
define TEST_RULE
$(BUILD)/$(1): tests/$(1).c $(CORE_SRC) $(SIM_SRC) | dirs
	$(CC) $(HOSTFLAGS) $$^ -o $$@ $(LDLIBS)
endef
$(foreach t,$(TESTS),$(eval $(call TEST_RULE,$(t))))

test: $(addprefix $(BUILD)/,$(TESTS))
	@echo "-------------------------------------------------------------"
	@fail=0; for t in $(TESTS); do \
	  echo "Running $$t"; ./$(BUILD)/$$t || fail=1; echo; \
	done; \
	if [ $$fail -eq 0 ]; then echo "ALL TESTS PASSED"; else echo "TESTS FAILED"; exit 1; fi

# ---- SIL harness -----------------------------------------------------------
sil: $(BUILD)/sil
$(BUILD)/sil: tools/sil_main.c $(CORE_SRC) $(SIM_SRC) | dirs
	$(CC) $(HOSTFLAGS) $^ -o $@ $(LDLIBS)

run-sil: sil
	./$(BUILD)/sil

# ---- Cross-compiled firmware ----------------------------------------------
firmware: $(BUILD)/firmware.elf
$(BUILD)/firmware.elf: $(TARGET_SRC) | dirs
	$(ARMCC) $(ARMFLAGS) $^ -o $@ $(ARMLDFLAGS)
	$(ARMOBJCOPY) -O binary $@ $(BUILD)/firmware.bin
	$(ARMOBJCOPY) -O ihex   $@ $(BUILD)/firmware.hex

size: $(BUILD)/firmware.elf
	$(ARMSIZE) -A -x $<
	@$(ARMSIZE) $<

clean:
	rm -rf $(BUILD)
