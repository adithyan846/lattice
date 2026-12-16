# Standalone VEGA THEJAS32 UART2 communication test.
#
#   make                         build ELF/BIN/HEX under build/
#   make test                    run host-side line parser tests
#   make flash                   upload BIN over the ARIES xmodem loader
#   make clean                   remove build artefacts
#
# Overrides:
#   make VEGA_UART2_BAUD=9600
#   make VEGA_UART2_CLOCK_HZ=100000000
#   make SERIAL_PORT=/dev/ttyUSB0 TOOLCHAIN_BIN=/path/to/bin
#   make FLASH_TOOL=/path/to/flasher.bat

VEGA_DIR := $(CURDIR)
ROOT     := $(abspath $(VEGA_DIR)/../..)

TARGET_NAME ?= vega_uart2_test
BUILD_DIR   ?= $(VEGA_DIR)/build
CROSS_COMPILE ?= riscv32-vega-elf

VEGA_TOOLS ?= $(HOME)/vega-tools
TOOLCHAIN_BIN_CANDIDATES := \
  $(VEGA_TOOLS)/bin \
  $(VEGA_TOOLS)/toolchain/bin \
  $(HOME)/.arduino15/packages/vega/tools/riscv32-vega-elf-gcc/002/bin \
  $(HOME)/project/riscv_toolchain/riscv_toolchain/toolchain/bin
TOOLCHAIN_BIN ?= $(firstword \
  $(foreach d,$(TOOLCHAIN_BIN_CANDIDATES),$(if $(wildcard $(d)/$(CROSS_COMPILE)-gcc),$(d))) \
  $(VEGA_TOOLS)/bin)
TOOLCHAIN_LIB ?= $(HOME)/vega-tools/lib

ifneq ($(strip $(TOOLCHAIN_LIB)),)
  export LD_LIBRARY_PATH := $(TOOLCHAIN_LIB)$(if $(LD_LIBRARY_PATH),:$(LD_LIBRARY_PATH))
endif

CC      := $(TOOLCHAIN_BIN)/$(CROSS_COMPILE)-gcc
OBJCOPY := $(TOOLCHAIN_BIN)/$(CROSS_COMPILE)-objcopy
OBJDUMP := $(TOOLCHAIN_BIN)/$(CROSS_COMPILE)-objdump
SIZE    := $(TOOLCHAIN_BIN)/$(CROSS_COMPILE)-size

ARCH   := -march=rv32im_zicsr
ABI    := -mabi=ilp32
CMODEL := -mcmodel=medany

DEMO      := $(ROOT)/freertos-thejas32/Demo/RISCV_CDAC_THEJAS32
BSP       := $(DEMO)/thejas32_hal/drivers/vega-sdk_freertos_thejas32/bsp
RISCV_HAL := $(DEMO)/thejas32_hal/riscv_hal
LDSCRIPT  := $(DEMO)/riscv-thejas32.ld

# Baud and UART clock are overridable so they can be changed without editing
# source. Defaults match uart_test/README.md.
VEGA_UART2_BAUD     ?= 115200UL
VEGA_UART2_CLOCK_HZ ?= 100000000UL

DEFINES := -DNOT_MSCC_STDIO_THRU_CORE_UART_APB \
           -DVEGA_UART2_BAUD=$(VEGA_UART2_BAUD) \
           -DVEGA_UART2_CLOCK_HZ=$(VEGA_UART2_CLOCK_HZ)
INCLUDES := \
  -I$(VEGA_DIR) \
  -I$(DEMO) \
  -I$(BSP) \
  -I$(BSP)/include \
  -I$(RISCV_HAL)
COMMON_FLAGS := \
  $(ARCH) $(ABI) $(CMODEL) $(DEFINES) \
  -ffunction-sections -fdata-sections \
  -fno-builtin-printf -fno-builtin-puts -fno-builtin-memcmp -fno-builtin-memcpy \
  -Wall
OPT ?= -Og -g
CFLAGS   := $(COMMON_FLAGS) $(INCLUDES) $(OPT) -std=gnu11 -MMD -MP
ASMFLAGS := $(COMMON_FLAGS) $(INCLUDES) $(OPT) -MMD -MP

C_SOURCES := \
  $(VEGA_DIR)/vega_uart2_test.c \
  $(VEGA_DIR)/uart_line.c \
  $(VEGA_DIR)/trap_stubs.c \
  $(RISCV_HAL)/init.c \
  $(BSP)/drivers/uart/uart.c
ASM_SOURCES := $(RISCV_HAL)/entry.S

OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o) $(ASM_SOURCES:.S=.o)))

ELF := $(BUILD_DIR)/$(TARGET_NAME).elf
BIN := $(BUILD_DIR)/$(TARGET_NAME).bin
HEX := $(BUILD_DIR)/$(TARGET_NAME).hex

LDFLAGS := \
  $(ARCH) $(ABI) $(CMODEL) \
  -T$(LDSCRIPT) \
  -nostartfiles \
  -Wl,--gc-sections \
  -Wl,-Map=$(BUILD_DIR)/$(TARGET_NAME).map \
  -Wl,--print-memory-usage
LDLIBS := -Wl,--start-group -lgcc -lc -lm -Wl,--end-group

SERIAL_PORT ?= /dev/ttyUSB0
FLASH_TOOL_CANDIDATES := \
  $(HOME)/Desktop/vega-flasher/flasher.bat \
  $(HOME)/vega-flasher/flasher.bat \
  $(HOME)/flasher/vega-flasher/flasher.bat
FLASH_TOOL ?= $(firstword $(wildcard $(FLASH_TOOL_CANDIDATES)) \
  $(HOME)/vega-flasher/flasher.bat)
FLASH_DIR   := $(dir $(FLASH_TOOL))
FLASH_RESET := $(FLASH_DIR)reset
FLASH_XMODEM := $(FLASH_DIR)xmodemflasher

.PHONY: all build test clean flash check-toolchain check-serial

.DEFAULT_GOAL := all
all: build

check-toolchain:
	@command -v $(CC) >/dev/null 2>&1 || { \
	    echo "error: compiler not found: $(CC)"; \
	    echo "       set TOOLCHAIN_BIN=/path/to/riscv32-vega-elf/bin"; \
	    exit 1; }
	@echo 'int main(void){return 0;}' | $(CC) $(ARCH) $(ABI) $(CMODEL) \
	    -x c -c - -o /dev/null 2>/tmp/.vega-uart-tc.log || { \
	    echo "error: toolchain cannot compile for $(ARCH) $(ABI)."; \
	    sed 's/^/       /' /tmp/.vega-uart-tc.log; \
	    rm -f /tmp/.vega-uart-tc.log; \
	    exit 1; }
	@rm -f /tmp/.vega-uart-tc.log

build: check-toolchain $(BIN) $(HEX)
	@echo ""
	@echo "Built:"
	@echo "  ELF : $(ELF)"
	@echo "  BIN : $(BIN)"
	@echo "  HEX : $(HEX)"

test:
	@mkdir -p $(BUILD_DIR)
	@cc -Wall -Wextra -I$(VEGA_DIR) \
	    $(VEGA_DIR)/tests/test_uart_line.c $(VEGA_DIR)/uart_line.c \
	    -o $(BUILD_DIR)/test_uart_line
	@$(BUILD_DIR)/test_uart_line

$(BUILD_DIR)/%.o: $(VEGA_DIR)/%.c
	@mkdir -p $(@D)
	@echo "  CC      $<"
	@$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: $(RISCV_HAL)/%.c
	@mkdir -p $(@D)
	@echo "  CC      $<"
	@$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: $(BSP)/drivers/uart/%.c
	@mkdir -p $(@D)
	@echo "  CC      $<"
	@$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: $(RISCV_HAL)/%.S
	@mkdir -p $(@D)
	@echo "  AS      $<"
	@$(CC) $(ASMFLAGS) -c $< -o $@

$(ELF): $(OBJECTS) $(LDSCRIPT)
	@echo "  LD      $@"
	@$(CC) $(LDFLAGS) $(OBJECTS) $(LDLIBS) -o $@
	@$(SIZE) $@

$(BIN): $(ELF)
	@echo "  OBJCOPY $@"
	@$(OBJCOPY) -I elf32-littleriscv -O binary $< $@

$(HEX): $(ELF)
	@echo "  OBJCOPY $@"
	@$(OBJCOPY) -I elf32-littleriscv -O ihex $< $@

check-serial:
	@test -e "$(SERIAL_PORT)" || { \
	    echo "error: serial port $(SERIAL_PORT) not found."; \
	    echo "       set SERIAL_PORT=/dev/ttyUSB0 (or the ARIES port)."; \
	    exit 1; }

flash: $(BIN) check-serial
	@if [ ! -x "$(FLASH_TOOL)" ]; then \
	    echo "error: flash tool not found/executable: $(FLASH_TOOL)"; \
	    echo "       set FLASH_TOOL=/path/to/vega-flasher/flasher.bat"; \
	    exit 1; \
	fi
	@if [ -x "$(FLASH_RESET)" ] && "$(FLASH_RESET)" >/dev/null 2>&1; then \
	    "$(FLASH_XMODEM)" $(SERIAL_PORT) $(BIN); \
	else \
	    $(FLASH_TOOL) $(SERIAL_PORT) $(BIN); \
	fi

clean:
	@rm -rf $(BUILD_DIR)

-include $(OBJECTS:.o=.d)
