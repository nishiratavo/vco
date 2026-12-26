# VCO firmware - STM32F103C8 (Blue Pill)
#
#   make            build build/A/vco.elf and build/A/vco.bin
#   make test       build and run the host tests
#   make flash      write the image with st-flash
#   make all-fw     build and test every variant
#   make clean
#
# Pick what is wired up with FW (see inc/config.h):
#   FW=A            pots straight on the ADC pins, no DAC (default)
#   FW=B            A + MCP4728
#   FW=C            B + MCP6004 input stages
#   FW=D            B with the knobs through a 74HC4051, and the FM inputs
#   FW=E            C with the same: the finished module
#   FW=C RF=33      (or E) with 33k instead of 39k in the pitch inputs
# e.g. make flash FW=C RF=33
#
# Uses the startup/linker files from STM32-base and the HAL from
# STM32-base-STM32Cube, but compiles C as C (the STM32-base makefile used
# g++ for everything) and only rebuilds what changed.

DEVICE      = STM32F103xB
MAPPED      = STM32F103xB
BASE        = STM32-base
CUBE        = STM32-base-STM32Cube

FW         ?= A
RF         ?= 39
ifeq ($(filter $(FW),A B C D E),)
$(error FW must be A, B, C, D or E, not "$(FW)")
endif
ifeq ($(filter $(RF),30 33 39 40 47),)
$(error RF must be 30, 33, 39, 40 or 47 (kOhm), not "$(RF)")
endif
VARIANT     = $(FW)$(if $(filter C E,$(FW)),$(if $(filter-out 39,$(RF)),-$(RF)k))
FW_FLAGS    = -DHW_FW=HW_FW_$(FW) -DHW_PITCH_RF_K=$(RF)

BUILD       = build/$(VARIANT)
LIB         = build/lib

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
LIB_OBJ     = $(HAL_SRC:%.c=$(LIB)/%.o) $(CMSIS_SRC:%.c=$(LIB)/%.o)
OBJ         = $(APP_OBJ) $(LIB_OBJ) $(LIB)/startup.o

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

HOST_SRC    = src/pitch.c src/pitch_table.c src/dco_math.c src/pw.c src/settings.c src/debounce.c src/ramp.c \
              src/knobs.c src/fm.c

.PHONY: all all-fw test flash clean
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
	$(CC) $(CPPFLAGS) $(FW_FLAGS) $(CFLAGS) $(APP_WARN) -c $< -o $@

# vendor code: compiled quietly
$(LIB_OBJ): $(LIB)/%.o: %.c
	@mkdir -p $(dir $@)
	@echo "CC $<"
	@$(CC) $(CPPFLAGS) $(CFLAGS) -w -c $< -o $@

$(LIB)/startup.o: $(STARTUP)
	@mkdir -p $(dir $@)
	$(CC) $(ARCH) -I$(BASE)/startup -Wa,--defsym,CALL_ARM_SYSTEM_INIT=1 -c $< -o $@

HOST_TESTS  = $(BUILD)/host/test_pitch $(BUILD)/host/test_ramp $(BUILD)/host/test_knobs

test: $(HOST_TESTS)
	@for t in $^; do echo $$t; $$t || exit 1; done

$(HOST_TESTS): $(BUILD)/host/%: tests/%.c $(HOST_SRC) $(wildcard inc/*.h)
	@mkdir -p $(dir $@)
	$(HOSTCC) -std=c11 -O2 -Wall -Wextra -Iinc $(FW_FLAGS) $< $(HOST_SRC) -lm -o $@

src/pitch_table.c: scripts/gen_pitch_table.py
	python3 $< > $@

flash: $(BUILD)/vco.bin
	st-flash --reset write $< 0x08000000

all-fw:
	$(MAKE) all test FW=A
	$(MAKE) all test FW=B
	$(MAKE) all test FW=C
	$(MAKE) all test FW=C RF=33
	$(MAKE) all test FW=D
	$(MAKE) all test FW=E

clean:
	rm -rf build

-include $(OBJ:.o=.d)
