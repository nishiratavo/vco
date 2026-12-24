# VCO firmware - STM32F103C8 (Blue Pill)
#
#   make            build build/vco.elf and build/vco.bin
#   make test       build and run the host tests for the pitch math
#   make flash      write build/vco.bin with st-flash
#   make clean
#
# Uses the startup/linker files from STM32-base and the HAL from
# STM32-base-STM32Cube, but compiles C as C (the STM32-base makefile used
# g++ for everything) and only rebuilds what changed.

DEVICE      = STM32F103xB
MAPPED      = STM32F103xB
BASE        = STM32-base
CUBE        = STM32-base-STM32Cube
BUILD       = build

TOOLCHAIN  ?= ../tools/bin/arm-none-eabi-
CC          = $(TOOLCHAIN)gcc
OBJCOPY     = $(TOOLCHAIN)objcopy
SIZE        = $(TOOLCHAIN)size
HOSTCC     ?= gcc

APP_SRC     = $(wildcard src/*.c)
HAL_SRC     = $(filter-out %_template.c,$(wildcard $(CUBE)/HAL/STM32F1xx/src/*.c))
CMSIS_SRC   = $(CUBE)/CMSIS/STM32F1xx/src/system_stm32f1xx.c
STARTUP     = $(BASE)/startup/STM32F1xx/$(MAPPED).s

APP_OBJ     = $(APP_SRC:%.c=$(BUILD)/%.o)
LIB_OBJ     = $(HAL_SRC:%.c=$(BUILD)/%.o) $(CMSIS_SRC:%.c=$(BUILD)/%.o)
OBJ         = $(APP_OBJ) $(LIB_OBJ) $(BUILD)/startup.o

ARCH        = -mcpu=cortex-m3 -mthumb
CPPFLAGS    = -D$(MAPPED) -DUSE_HAL_DRIVER \
              -Iinc -I$(CUBE)/CMSIS/ARM/inc -I$(CUBE)/CMSIS/STM32F1xx/inc \
              -I$(CUBE)/HAL/STM32F1xx/inc
CFLAGS      = $(ARCH) -std=gnu11 -O2 -g3 -ffunction-sections -fdata-sections \
              -ffreestanding -MMD -MP
APP_WARN    = -Wall -Wextra -Wshadow -Wdouble-promotion
LDFLAGS     = $(ARCH) -specs=nano.specs -specs=nosys.specs -nostartfiles \
              -L$(BASE)/linker -T$(BASE)/linker/STM32F1xx/$(DEVICE).ld \
              -Wl,--gc-sections -Wl,--no-warn-rwx-segments -Wl,-Map=$(BUILD)/vco.map

HOST_SRC    = tests/test_pitch.c src/pitch.c src/pitch_table.c src/dco_math.c src/pw.c src/settings.c

.PHONY: all test flash clean
.DELETE_ON_ERROR:

all: $(BUILD)/vco.bin
	@$(SIZE) $(BUILD)/vco.elf

$(BUILD)/vco.elf: $(OBJ)
	$(CC) $(LDFLAGS) $^ -o $@

# the settings page (SETTINGS_FLASH_ADDR, 0x0800FC00) must stay clear of the code
$(BUILD)/vco.bin: $(BUILD)/vco.elf
	$(OBJCOPY) -O binary $< $@
	@test $$(stat -c %s $@) -le 64512 || { echo "error: image overlaps the settings page"; exit 1; }

$(APP_OBJ): $(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(APP_WARN) -c $< -o $@

# vendor code: compiled quietly
$(LIB_OBJ): $(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	@echo "CC $<"
	@$(CC) $(CPPFLAGS) $(CFLAGS) -w -c $< -o $@

$(BUILD)/startup.o: $(STARTUP)
	@mkdir -p $(dir $@)
	$(CC) $(ARCH) -I$(BASE)/startup -Wa,--defsym,CALL_ARM_SYSTEM_INIT=1 -c $< -o $@

test: $(BUILD)/host/test_pitch
	$<

$(BUILD)/host/test_pitch: $(HOST_SRC) $(wildcard inc/*.h)
	@mkdir -p $(dir $@)
	$(HOSTCC) -std=c11 -O2 -Wall -Wextra -Iinc $(HOST_SRC) -lm -o $@

src/pitch_table.c: scripts/gen_pitch_table.py
	python3 $< > $@

flash: $(BUILD)/vco.bin
	st-flash --reset write $< 0x08000000

clean:
	rm -rf $(BUILD)

-include $(OBJ:.o=.d)
