# Clean-room Makefile for Ryobi 40V OP40605 V1.4 Open BMS (LPC824M201JHI33 + BQ7693003)

ARM_CC      := arm-none-eabi-gcc
ARM_OBJCOPY := arm-none-eabi-objcopy
ARM_SIZE    := arm-none-eabi-size
HOST_CC     := gcc
PYTHON      := python3

BUILD_DIR   := build
TARGET      := $(BUILD_DIR)/ryobi_40v_open_bms

# Set CONFIG_REQUIRE_BUTTON_WAKE=1 on the command line for button-gated wake variant
CONFIG_REQUIRE_BUTTON_WAKE ?= 0

ARM_CFLAGS  := -std=c11 -mcpu=cortex-m0plus -mthumb -Os -ffunction-sections -fdata-sections \
               -Wall -Wextra -Werror -Wno-unused-parameter \
               -DCONFIG_REQUIRE_BUTTON_WAKE=$(CONFIG_REQUIRE_BUTTON_WAKE) \
               -Isrc

ARM_LDFLAGS := -mcpu=cortex-m0plus -mthumb -Tlinker/lpc824.ld -nostartfiles \
               -Wl,--gc-sections -Wl,-Map=$(TARGET).map

ARM_SRCS    := src/startup_lpc824.c \
               src/lpc824_hal.c \
               src/bq76930.c \
               src/ntc.c \
               src/balancer.c \
               src/bms_core.c \
               src/ryobi_proto.c \
               src/telemetry.c \
               src/main.c

ARM_OBJS    := $(patsubst src/%.c,$(BUILD_DIR)/%.o,$(ARM_SRCS))

HOST_CFLAGS := -std=c11 -O2 -Wall -Wextra -Werror -Isrc
HOST_SRCS   := tests/test_bms.c src/bq76930.c src/ntc.c src/balancer.c src/bms_core.c src/ryobi_proto.c

.PHONY: all firmware test clean

all: firmware test

firmware: $(TARGET).bin

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: src/%.c | $(BUILD_DIR)
	$(ARM_CC) $(ARM_CFLAGS) -c $< -o $@

$(TARGET).elf: $(ARM_OBJS) linker/lpc824.ld
	$(ARM_CC) $(ARM_LDFLAGS) $(ARM_OBJS) -o $@
	$(ARM_SIZE) $@

$(TARGET).bin: $(TARGET).elf
	$(ARM_OBJCOPY) -O binary $< $@
	$(PYTHON) tools/patch_checksum.py $@

test: $(BUILD_DIR)/test_bms
	./$(BUILD_DIR)/test_bms

$(BUILD_DIR)/test_bms: $(HOST_SRCS) | $(BUILD_DIR)
	$(HOST_CC) $(HOST_CFLAGS) $(HOST_SRCS) -o $@

clean:
	rm -rf $(BUILD_DIR)
