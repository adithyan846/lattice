# ============================================================================
#  FreeRTOS on CDAC VEGA "THEJAS32" (ARIES) - Makefile
#  Replaces the original Eclipse Managed Build (.cproject / .settings) flow.
#
#  Targets
#    make            -> build   (build/<name>.elf/.bin/.hex + map + listing)
#    make clean      -> remove all build artefacts
#    make flash      -> upload the .bin over the ARIES xmodem loader
#    make flash HEX  -> same as above (kept as an alias for convenience)
#    make run        -> build + flash
#    make monitor    -> flash + open the serial console (picocom, 115200)
#    make size       -> print size of the linked ELF
#    make disasm     -> regenerate the disassembly listing
#    make info       -> print the resolved toolchain / board configuration
#
#  Everything below is overridable from the command line, e.g.
#    make TOOLCHAIN_BIN=/opt/vega-tools-rv32/toolchain/bin
#    make SERIAL_PORT=/dev/ttyACM0 BAUD=921600
# ============================================================================

# ---------------------------------------------------------------------------
# Build mode selection
# ---------------------------------------------------------------------------
WITH_FREERTOS ?= 0

# ---------------------------------------------------------------------------
# Board / toolchain selection
# ---------------------------------------------------------------------------
TARGET            ?= THEJAS32
CROSS_COMPILE     ?= riscv32-vega-elf

# Base install of vega-tools-rv32. Override if you moved it.
VEGA_TOOLS        ?= $(HOME)/vega-tools
# Either point directly at .../toolchain/bin, or let it be derived from the
# VEGA_TOOLS root above.
# Use the first location that actually has $(CROSS_COMPILE)-gcc. The Arduino
# "vega" board package ships a working rv32 toolchain; ~/vega-tools may only
# hold the riscv64 one, which cannot link rv32 firmware.
TOOLCHAIN_BIN_CANDIDATES := \
  $(VEGA_TOOLS)/bin \
  $(VEGA_TOOLS)/toolchain/bin \
  $(HOME)/.arduino15/packages/vega/tools/riscv32-vega-elf-gcc/002/bin
TOOLCHAIN_BIN     ?= $(firstword \
  $(foreach d,$(TOOLCHAIN_BIN_CANDIDATES),$(if $(wildcard $(d)/$(CROSS_COMPILE)-gcc),$(d))) \
  $(VEGA_TOOLS)/bin)
TOOLCHAIN_PREFIX  ?= $(VEGA_TOOLS)/

CC       := $(TOOLCHAIN_BIN)/$(CROSS_COMPILE)-gcc
OBJCOPY  := $(TOOLCHAIN_BIN)/$(CROSS_COMPILE)-objcopy
OBJDUMP  := $(TOOLCHAIN_BIN)/$(CROSS_COMPILE)-objdump
SIZE     := $(TOOLCHAIN_BIN)/$(CROSS_COMPILE)-size
GDB      := $(TOOLCHAIN_BIN)/$(CROSS_COMPILE)-gdb

# ---------------------------------------------------------------------------
# gcc runtime dependencies
#
# The vega gcc 13.x cc1 links against libisl.so.22, which is not shipped by
# current distributions (only libisl.so.23 is). Point this at a directory
# holding libisl.so.22 (e.g. a locally built isl-0.22 install) if the
# compiler dies with "error while loading shared libraries: libisl.so.22".
# Leave empty to use whatever the system loader provides.
# ---------------------------------------------------------------------------
TOOLCHAIN_LIB     ?= $(HOME)/vega-tools/lib

# ---------------------------------------------------------------------------
# Architecture / ABI  (per the vega-sdk bsp/common/config.mk: THEJAS32)
# ---------------------------------------------------------------------------
ifeq ($(TARGET),THEJAS32)
  ARCH    := -march=rv32im_zicsr
  ABI     := -mabi=ilp32
  XLEN    := 32
endif
CMODEL   ?= -mcmodel=medany

# ---------------------------------------------------------------------------
# Project layout
# ---------------------------------------------------------------------------
ROOT := $(CURDIR)
FREERTOS_DIR := $(ROOT)/freertos-thejas32

# Hardware test programs (tests/<name>.c): `make flash TEST=<name>` builds and
# flashes that test instead of the flight firmware (its own main(), own build
# folder).  Plain `make` / `make flash` build the flight firmware as before.
TEST ?=
ifneq ($(TEST),)
    ifeq ($(wildcard tests/$(TEST).c),)
        $(error tests/$(TEST).c not found - see `make list-tests`)
    endif
    BUILD_DIR ?= $(ROOT)/build/test-$(TEST)$(if $(VARIANT),-$(VARIANT))
    APP_MAIN  := tests/$(TEST).c
else
    APP_MAIN  := app/src/main.c
endif

# RECEIVER AND PORTS (platform/thejas32/board/board.h has the table).
#   RC=ibus   FlySky on UART1 (default)
#   RC=ppm    PPM receiver on GPIO3; UART1 is then free and goes to the GPS
#   LINK      who gets UART2: radio (default), esp32 (bench only: not allowed in
#             the competition) or none
#   GPS_ON_UART1, GPS_ON_UART2   1 = the GPS is there
# Two owners for one port stop the build, here and again in board.h.  Every
# combination has its own build folder so objects of different kinds never mix.
RC ?= $(if $(filter ppm_%,$(TEST)),ppm,ibus)
GPS_ON_UART2 ?= 0
GPS_ON_UART1 ?= $(if $(filter ppm,$(RC)),$(if $(filter 1,$(GPS_ON_UART2)),0,1),0)
LINK ?= $(if $(filter 1,$(GPS_ON_UART2)),none,radio)
ifeq ($(filter $(RC),ibus ppm),)
    $(error RC must be ibus or ppm, not "$(RC)")
endif
ifeq ($(filter $(LINK),radio esp32 none),)
    $(error LINK must be radio, esp32 or none, not "$(LINK)")
endif
ifneq ($(filter-out 0 1,$(GPS_ON_UART1) $(GPS_ON_UART2)),)
    $(error GPS_ON_UART1 and GPS_ON_UART2 must be 0 or 1)
endif
UART1_OWNERS := $(if $(filter ibus,$(RC)),iBUS-receiver) $(if $(filter 1,$(GPS_ON_UART1)),GPS)
UART2_OWNERS := $(filter-out none,$(LINK)) $(if $(filter 1,$(GPS_ON_UART2)),GPS)
GPS_PORTS    := $(filter 1,$(GPS_ON_UART1) $(GPS_ON_UART2))
ifneq ($(words $(UART1_OWNERS)),$(words $(firstword $(UART1_OWNERS))))
    $(error UART1 has two owners: $(UART1_OWNERS))
endif
ifneq ($(words $(UART2_OWNERS)),$(words $(firstword $(UART2_OWNERS))))
    $(error UART2 has two owners: $(UART2_OWNERS))
endif
ifeq ($(words $(GPS_PORTS)),2)
    $(error the GPS is on two ports: GPS_ON_UART1 and GPS_ON_UART2)
endif
LINK_ESP32 := $(if $(filter esp32,$(LINK)),1,0)
LINK_RADIO := $(if $(filter radio,$(LINK)),1,0)

empty :=
space := $(empty) $(empty)
VARIANT := $(subst $(space),-,$(strip \
    $(if $(filter ppm,$(RC)),ppm $(if $(GPS_PORTS),,nogps)) \
    $(if $(filter 1,$(GPS_ON_UART2)),gps-uart2) \
    $(if $(filter esp32,$(LINK)),link-esp32) \
    $(if $(filter none,$(LINK)),$(if $(filter 1,$(GPS_ON_UART2)),,link-none))))
ifneq ($(VARIANT),)
    BUILD_DIR ?= $(ROOT)/build/$(VARIANT)
endif
BUILD_DIR   ?= $(ROOT)/build
TARGET_NAME ?= firmware

DEMO        := $(FREERTOS_DIR)/Demo/RISCV_CDAC_THEJAS32
SDK         := $(DEMO)/thejas32_hal/drivers/vega-sdk_freertos_thejas32
BSP         := $(SDK)/bsp
RISCV_HAL   := $(DEMO)/thejas32_hal/riscv_hal
FREERTOS    := $(FREERTOS_DIR)/FreeRTOS_Source

CHIP_EXT    := $(FREERTOS)/portable/GCC/RISC-V/chip_specific_extensions/VEGA-THEJA32-ARIES

# Explicit Lattice sources (using wildcard function for subdirs)
LATTICE_SRCS := \
	$(APP_MAIN) \
	app/src/orchestrator.c \
	app/src/preflight.c \
	app/src/gcs_link.c \
	app/src/params.c \
	app/src/param_store.c \
	app/src/events.c \
	app/src/tune_link.c \
	app/src/mavlink_out.c \
	app/src/mav_link.c \
	$(wildcard core/*.c) \
	$(wildcard devices/*.c) \
	$(wildcard interfaces/*.c) \
	$(wildcard hal/*.c) \
	$(wildcard utils/*.c) \
	$(wildcard control/*.c) \
	platform/thejas32/board/board.c \
	platform/thejas32/gpio.c \
	platform/thejas32/timer.c \
	platform/thejas32/uart.c \
	platform/thejas32/irq.c \
	platform/thejas32/edge_capture.c \
	platform/thejas32/flash.c \
	platform/thejas32/pwm.c \
	platform/thejas32/div64.c

# Select I2C HAL based on build mode
ifeq ($(WITH_FREERTOS),1)
    LATTICE_SRCS += platform/thejas32/i2c_freertos.c
else
    LATTICE_SRCS += platform/thejas32/i2c.c
endif

# Select SPI HAL based on build mode
ifeq ($(WITH_FREERTOS),1)
    LATTICE_SRCS += platform/thejas32/spi_freertos.c
else
    LATTICE_SRCS += platform/thejas32/spi_baremetal.c
endif

LATTICE_INCLUDES := \
	-I$(ROOT)/app/include \
	-I$(ROOT)/app/src \
	-I$(ROOT)/core/include \
	-I$(ROOT)/devices/bmp280 \
	-I$(ROOT)/devices/esc \
	-I$(ROOT)/devices/ibus \
	-I$(ROOT)/devices/ppm \
	-I$(ROOT)/devices/lsm6dso \
	-I$(ROOT)/control \
	-I$(ROOT)/devices/mpu6050 \
	-I$(ROOT)/devices/ist8310 \
	-I$(ROOT)/devices/qmc5883l \
	-I$(ROOT)/devices/hmc5883l \
	-I$(ROOT)/devices/lis3mdl \
	-I$(ROOT)/interfaces/barometer \
	-I$(ROOT)/interfaces/compass \
	-I$(ROOT)/interfaces/imu \
	-I$(ROOT)/interfaces/gps \
	-I$(ROOT)/interfaces/rc \
	-I$(ROOT)/devices/m10q \
	-I$(ROOT)/hal/include \
	-I$(ROOT)/utils/include \
	-I$(ROOT)/platform/thejas32 \
	-I$(ROOT)/platform/thejas32/board \
	-isystem $(ROOT)/third_party/mavlink

# OLD: Unused rwildcard and LATTICE_DIRS approach (commented out)
# define rwildcard
# $(foreach d,$(wildcard $(1)/*), \
# 	$(call rwildcard,$(d),$(2))) \
# 	$(wildcard $(1)/$(2))
# endef
#
# LATTICE_DIRS := \
# 				app \
# 				core \
# 				devices \
# 				interfaces \
# 			    hal \
# 				utils \
# 				platform
#
# LATTICE_SRCS := $(foreach dir,$(LATTICE_DIRS), \
# 			$(call rwildcard,$(LATTICE)/$(dir),*.c))

# ---------------------------------------------------------------------------
# Sources
# ---------------------------------------------------------------------------
C_SOURCES := \
  $(LATTICE_SRCS) \
  $(RISCV_HAL)/init.c \
  $(BSP)/common/stdlib.c \
  $(BSP)/common/rawfloat.c \
  $(BSP)/drivers/at25sf161_flash/at25sf161.c \
  $(BSP)/drivers/gpio/gpio.c \
  $(BSP)/drivers/gpio/led.c \
  $(BSP)/drivers/i2c/i2c.c \
  $(BSP)/drivers/interrupt/interrupt.c \
  $(BSP)/drivers/pwm/pwmc.c \
  $(BSP)/drivers/qspi/qspi.c \
  $(BSP)/drivers/spi/spi.c \
  $(BSP)/drivers/timer/timer.c \
  $(BSP)/drivers/uart/debug_uart.c \
  $(BSP)/drivers/uart/uart.c \
  $(ROOT)/interfaces/barometer/barometer.c \
  $(ROOT)/interfaces/compass/compass.c \
  $(ROOT)/interfaces/imu/imu.c \
  $(ROOT)/interfaces/gps/gps.c \
  $(ROOT)/interfaces/rc/rc_input.c \
  $(ROOT)/devices/bmp280/bmp280.c \
  $(ROOT)/devices/esc/esc.c \
  $(ROOT)/devices/hmc5883l/hmc5883l.c \
  $(ROOT)/devices/ibus/ibus.c \
  $(ROOT)/devices/ppm/ppm.c \
  $(ROOT)/devices/ist8310/ist8310.c \
  $(ROOT)/devices/lis3mdl/lis3mdl.c \
  $(ROOT)/devices/lsm6dso/lsm6dso.c \
  $(ROOT)/devices/m10q/m10q.c \
  $(ROOT)/devices/qmc5883l/qmc5883l.c \
  $(wildcard $(ROOT)/devices/mpu6050/*.c) \
  $(FREERTOS)/tasks.c \
  $(FREERTOS)/list.c \
  $(FREERTOS)/queue.c \
  $(FREERTOS)/timers.c \
  $(FREERTOS)/event_groups.c \
  $(FREERTOS)/stream_buffer.c \
  $(FREERTOS)/croutine.c \
  $(FREERTOS)/portable/MemMang/heap_4.c \
  $(FREERTOS)/portable/GCC/RISC-V/port.c

ASM_SOURCES := \
  $(RISCV_HAL)/entry.S \
  $(FREERTOS)/portable/GCC/RISC-V/portASM.S

# Object paths preserve the source tree layout under $(BUILD_DIR).
OBJECTS := $(addprefix $(BUILD_DIR)/,$(C_SOURCES:.c=.o)) \
           $(addprefix $(BUILD_DIR)/,$(ASM_SOURCES:.S=.o))

# ---------------------------------------------------------------------------
# Flags
# ---------------------------------------------------------------------------
# Include order matters: the BSP ships its own stdlib.h / printf which must
# shadow newlib, exactly as the Eclipse build had them ordered.
INCLUDES := \
  $(LATTICE_INCLUDES) \
  -I$(FREERTOS_DIR) \
  -I$(DEMO) \
  -I$(FREERTOS_DIR)/Demo/Common/include \
  -I$(FREERTOS)/include \
  -I$(FREERTOS)/portable/GCC/RISC-V \
  -I$(CHIP_EXT) \
  -I$(BSP) \
  -I$(BSP)/include \
  -I$(RISCV_HAL)

# NOT_MSCC_STDIO_THRU_CORE_UART_APB keeps hw_platform.h from demanding a
# CoreUART-apb STDIO mapping that this board does not have.
DEFINES := -DNOT_MSCC_STDIO_THRU_CORE_UART_APB -DRC_PPM=$(if $(filter ppm,$(RC)),1,0) \
  -DGPS_ON_UART1=$(GPS_ON_UART1) -DGPS_ON_UART2=$(GPS_ON_UART2) \
  -DLINK_ESP32=$(LINK_ESP32) -DLINK_RADIO=$(LINK_RADIO)

# -fno-builtin-* stops gcc from turning the BSP's own memset/memcpy/printf
# into self-referential calls.
COMMON_FLAGS := \
  $(ARCH) $(ABI) $(CMODEL) \
  $(DEFINES) \
  -ffunction-sections -fdata-sections \
  -fno-builtin-printf -fno-builtin-puts -fno-builtin-memcmp -fno-builtin-memcpy \
  -Wall

OPT ?= -Og -g

CFLAGS      := $(COMMON_FLAGS) $(INCLUDES) $(OPT) -std=gnu11 -MMD -MP $(EXTRA_CFLAGS)
ifeq ($(WITH_FREERTOS),1)
    CFLAGS += -DWITH_FREERTOS
endif
# The FreeRTOS port selects its chip-specific macros via the *assembler*
# include path, so ASM gets INCLUDES too (harmless, and keeps it simple).
ASMFLAGS    := $(COMMON_FLAGS) $(INCLUDES) $(OPT) -MMD -MP

# Project copy of the demo script, linked at 0x202000 where the ARIES v3
# bootloader really places the image (see the header of the .ld file).
LDSCRIPT := $(ROOT)/platform/thejas32/thejas32.ld

LDFLAGS := \
  $(ARCH) $(ABI) $(CMODEL) \
  -T$(LDSCRIPT) \
  -nostartfiles \
  -Wl,--gc-sections \
  -Wl,-Map=$(BUILD_DIR)/$(TARGET_NAME).map \
  -Wl,--print-memory-usage

# libgcc is needed for the compiler's soft helpers. We deliberately do not
# pass -nostdlib: newlib supplies crt0 glue we do not want alongside the
# custom entry.S, but -nostartfiles already keeps crt0.o out.
# printf/puts/memset/memcpy come from the BSP, which overrides newlib's
# archive members because they are defined in an object file directly.
LDLIBS := -Wl,--start-group -lgcc -lc -lm -Wl,--end-group

# ---------------------------------------------------------------------------
# Flash configuration (ARIES / THEJAS32 board)
# ---------------------------------------------------------------------------
# The ARIES v3 USB chip is a CP2102N with the reset GPIO (it registers a
# "cp210x" gpiochip); the ESP32 DevKit's CP2102 does not.  So the ARIES is the
# ttyUSB that sits on the same USB interface as that gpiochip - found here so
# plugging the ESP32 in first (it then takes ttyUSB0) cannot send the firmware
# to the wrong board.  Falls back to /dev/ttyUSB0.
ARIES_TTY := $(firstword $(shell for c in /sys/class/gpio/gpiochip*; do \
  [ "$$(cat $$c/label 2>/dev/null)" = cp210x ] || continue; \
  ls "$$(readlink -f $$c/device)" 2>/dev/null | grep '^ttyUSB'; done))
SERIAL_PORT ?= /dev/$(if $(ARIES_TTY),$(ARIES_TTY),ttyUSB0)
# flasher.bat pulses the board into its loader (sudo reset) and then runs
# xmodemflasher, so no RESET press is needed. It asks for the sudo password.
FLASH_TOOL_CANDIDATES := \
  $(HOME)/vega-flasher/flasher.bat \
  $(HOME)/flasher/vega-flasher/flasher.bat
FLASH_TOOL  ?= $(firstword $(wildcard $(FLASH_TOOL_CANDIDATES)) \
  $(HOME)/vega-flasher/flasher.bat)

# flasher.bat's two steps, so they can run without sudo once
# tools/udev/99-aries-cp210x-gpio.rules is installed.
FLASH_DIR   := $(dir $(FLASH_TOOL))
FLASH_RESET := $(FLASH_DIR)reset
FLASH_XMODEM := $(FLASH_DIR)xmodemflasher

# The reset tool pulses the first CP210x GPIO chip it finds; it cannot be told
# which one.  If a CP210x GPIO chip belongs to some other device than
# SERIAL_PORT, it would reset the wrong board and the flasher waits forever.
# Prints: own   = the only CP210x GPIO chip belongs to SERIAL_PORT (safe)
#         other = a CP210x GPIO chip of another device exists (do not reset)
#         none  = no CP210x GPIO chip at all
FLASH_GPIO_STATE := port=$$(dirname "$$(readlink -f /sys/class/tty/$(notdir $(SERIAL_PORT))/device 2>/dev/null)"); \
  own=0; other=0; \
  for c in /sys/class/gpio/gpiochip*; do \
    [ "$$(cat $$c/label 2>/dev/null)" = cp210x ] || continue; \
    if [ -n "$$port" ] && [ "$$(readlink -f $$c/device)" = "$$port" ]; then own=1; else other=1; fi; \
  done; \
  if [ $$other = 1 ]; then echo other; elif [ $$own = 1 ]; then echo own; else echo none; fi
FLASH_BAUD  ?= 115200

# Serial console used by `make monitor`.
MONITOR_BAUD ?= 115200
PICOCOM      ?= picocom

# ---------------------------------------------------------------------------
# Artifacts
# ---------------------------------------------------------------------------
ELF := $(BUILD_DIR)/$(TARGET_NAME).elf
BIN := $(BUILD_DIR)/$(TARGET_NAME).bin
HEX := $(BUILD_DIR)/$(TARGET_NAME).hex
LST := $(BUILD_DIR)/$(TARGET_NAME).lst
DMP := $(BUILD_DIR)/$(TARGET_NAME).dump

# ---------------------------------------------------------------------------
# Toolchain environment (libisl.so.22 shim)
# ---------------------------------------------------------------------------
ifneq ($(strip $(TOOLCHAIN_LIB)),)
  export LD_LIBRARY_PATH := $(TOOLCHAIN_LIB)$(if $(LD_LIBRARY_PATH),:$(LD_LIBRARY_PATH))
endif

# ---------------------------------------------------------------------------
# Rules
# ---------------------------------------------------------------------------
.PHONY: all build clean distclean flash run monitor size disasm info help check-toolchain check-serial test-host list-tests esp32-build
.DEFAULT_GOAL := all

.PHONY: sources

sources:
	@printf '%s\n' $(LATTICE_SRCS)

all: build

# Fail early and with a useful message instead of a wall of make errors.
# Note: `$(CC) --version` is not enough to validate the toolchain - the driver
# works even when cc1 cannot load libisl.so.22. So we actually compile.
check-toolchain:
	@command -v $(CC) >/dev/null 2>&1 || { \
	    echo "error: compiler not found: $(CC)"; \
	    echo "       set TOOLCHAIN_BIN=/path/to/vega-tools-rv32/toolchain/bin"; \
	    exit 1; }
	@echo 'int main(void){return 0;}' | $(CC) $(ARCH) $(ABI) $(CMODEL) \
	    -x c -c - -o /dev/null 2>/tmp/.vega-tc-check.log || { \
	    echo "error: toolchain cannot compile for $(ARCH) $(ABI)."; \
	    sed 's/^/       /' /tmp/.vega-tc-check.log; \
	    if grep -q 'libisl' /tmp/.vega-tc-check.log; then \
	      echo "       vega gcc 13.x needs libisl.so.22 (distros ship only .23)."; \
	      echo "       point TOOLCHAIN_LIB at an isl-0.22 install, e.g."; \
	      echo "           make TOOLCHAIN_LIB=/opt/isl-0.22/install/lib"; \
	    fi; \
	    rm -f /tmp/.vega-tc-check.log; \
	    exit 1; }
	@rm -f /tmp/.vega-tc-check.log

build: check-toolchain $(BIN) $(HEX)
	@echo ""
	@echo "Built:"
	@echo "  ELF : $(ELF)"
	@echo "  BIN : $(BIN)"
	@echo "  HEX : $(HEX)"
	@echo "  MAP : $(BUILD_DIR)/$(TARGET_NAME).map"
	@echo ""

$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(@D)
	@echo "  CC      $<"
	@$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: %.S
	@mkdir -p $(@D)
	@echo "  AS      $<"
	@$(CC) $(ASMFLAGS) -c $< -o $@

$(ELF): $(OBJECTS) $(LDSCRIPT)
	@echo "  LD      $@"
	@$(CC) $(LDFLAGS) $(OBJECTS) $(LDLIBS) -o $@
	@$(SIZE) $@
	@$(OBJDUMP) -d $@ > $(DMP)
	@$(OBJDUMP) --source --all-headers --demangle --line-numbers --wide $@ > $(LST)

# BIN/HEX used to be side effects of the ELF recipe, which left make with no
# rule to satisfy `flash: $(BIN)` on a clean tree. Give them real rules so
# `make flash` / `make monitor` depend on them properly.
$(BIN): $(ELF)
	@echo "  OBJCOPY $@"
	@$(OBJCOPY) -I elf$(XLEN)-littleriscv -O binary $< $@

$(HEX): $(ELF)
	@echo "  OBJCOPY $@"
	@$(OBJCOPY) -I elf$(XLEN)-littleriscv -O ihex   $< $@

size: $(ELF)
	@$(SIZE) -A $(ELF)

disasm: $(ELF)
	@$(OBJDUMP) -d $(ELF) > $(DMP)
	@$(OBJDUMP) --source --all-headers --demangle --line-numbers --wide $(ELF) > $(LST)
	@echo "  DMP : $(DMP)"
	@echo "  LST : $(LST)"

# Pre-flight for the serial port. The ARIES board enumerates as a CP2102 on
# /dev/ttyUSB0, which is root:dialout mode 0660, so a user who is not in the
# dialout group gets a bare "open: Permission denied" from the flash tool.
# Catch it here and print the actual fix instead.
check-serial:
	@test -e "$(SERIAL_PORT)" || { \
	    echo "error: serial port $(SERIAL_PORT) not found."; \
	    echo "       plug in the ARIES board and set SERIAL_PORT=..."; \
	    ls -1 /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | sed 's/^/       found: /'; \
	    exit 1; }
	@test -r "$(SERIAL_PORT)" && test -w "$(SERIAL_PORT)" || { \
	    echo "error: no read/write access to $(SERIAL_PORT)"; \
	    ls -l "$(SERIAL_PORT)" | sed 's/^/       /'; \
	    echo "       your groups: $$(id -nG)"; \
	    if ! id -nG | tr ' ' '\n' | grep -qx dialout; then \
	        echo "       fix: sudo usermod -aG dialout $$(whoami)"; \
	        echo "            then log out and back in (group changes need a new login)."; \
	    fi; \
	    echo "       temporary workaround without sudo:"; \
	    echo "           sudo chmod a+rw $(SERIAL_PORT)"; \
	    exit 1; }

flash: $(BIN) check-serial
	@echo "  FLASH  $(BIN) -> $(SERIAL_PORT)"
	@if [ ! -x "$(FLASH_TOOL)" ]; then \
	    echo "error: flash tool not found/executable: $(FLASH_TOOL)"; \
	    echo "       set FLASH_TOOL=/path/to/vega-flasher/flasher.bat"; \
	    exit 1; \
	fi
	@gpio=$$($(FLASH_GPIO_STATE)); \
	if [ "$$gpio" = other ]; then \
	    echo "  RESET  the reset GPIO belongs to another USB device: not using the reset tool."; \
	    echo "         >>> Press the RESET button on the ARIES now. <<<"; \
	    "$(FLASH_XMODEM)" $(SERIAL_PORT) $(BIN); \
	elif [ "$$gpio" = own ] && [ -x "$(FLASH_RESET)" ] && "$(FLASH_RESET)" >/dev/null 2>&1; then \
	    echo "  RESET  board put into loader (no sudo)"; \
	    "$(FLASH_XMODEM)" $(SERIAL_PORT) $(BIN); \
	else \
	    echo "  RESET  needs root - running $(notdir $(FLASH_TOOL)) (sudo)."; \
	    echo "         Install tools/udev/99-aries-cp210x-gpio.rules to skip the password."; \
	    $(FLASH_TOOL) $(SERIAL_PORT) $(BIN); \
	fi

run: flash

# Flash first, then hand the serial port over to picocom.
monitor: flash
	@command -v $(PICOCOM) >/dev/null 2>&1 || { \
	    echo "error: $(PICOCOM) not found in PATH."; \
	    echo "       install it (e.g. 'sudo apt install picocom') or set PICOCOM=..."; \
	    exit 1; }
	@echo "  MONITOR $(SERIAL_PORT) @ $(MONITOR_BAUD) baud (Ctrl-A Ctrl-Q to quit)"
	@$(PICOCOM) --baud $(MONITOR_BAUD) --flow n --echo $(SERIAL_PORT)

clean:
	@echo "  CLEAN  $(BUILD_DIR)"
	@rm -rf $(BUILD_DIR)

distclean: clean

info:
	@echo "Target        : $(TARGET)"
	@echo "Prefix        : $(CROSS_COMPILE)"
	@echo "Toolchain bin : $(TOOLCHAIN_BIN)"
	@echo "CC            : $(CC)"
	@echo "Arch / ABI    : $(ARCH) $(ABI) $(CMODEL)"
	@echo "Linker script : $(LDSCRIPT)"
	@echo "Serial port   : $(SERIAL_PORT)"
	@echo "Flash tool    : $(FLASH_TOOL)"
	@echo "Monitor       : $(PICOCOM) --baud $(MONITOR_BAUD) $(SERIAL_PORT)"
	@echo "Access        : $$([ -r "$(SERIAL_PORT)" ] && [ -w "$(SERIAL_PORT)" ] \
	    && echo ok || echo 'DENIED (need dialout group)')"
	@echo "C sources     : $(words $(C_SOURCES))"
	@echo "ASM sources   : $(words $(ASM_SOURCES))"

# Host unit tests: each new firmware module on its own with fake hardware
# (tests/host), plus the Python ground-station tests.  No board needed.
test-host:
	@$(MAKE) --no-print-directory -C tests/host run
	@LATTICE_MAVLINK_GEN=$(ROOT)/build/host-tests/test_mavlink python3 -m pytest -q tests/host
	@cd tools/tuner && python3 -m pytest -q tests

# ESP32 logger firmware: compile check (needs arduino-cli with esp32:esp32
# 2.0.x installed; see tools/tuner/README.md).  Upload is separate.
ESP32_FQBN ?= esp32:esp32:esp32:PartitionScheme=no_ota
ARDUINO_CLI ?= arduino-cli
esp32-build:
	@$(ARDUINO_CLI) compile -b $(ESP32_FQBN) --warnings default \
	    --output-dir $(ROOT)/build/esp32 tools/tuner/lattice_esp32 2>&1 | grep -v setlocale

list-tests:
	@echo "Hardware tests - build + flash one with: make flash TEST=<name>"
	@for f in tests/*.c; do \
	    n=$$(basename $$f .c); \
	    d=$$(sed -n 's/^ \* DESCRIPTION *: *//p' $$f | head -1); \
	    printf '  %-22s %s\n' "$$n" "$$d"; \
	done
	@echo "Host unit tests (no board): make test-host"

help:
	@echo "make            build the firmware (bare-metal SPI HAL)"
	@echo "make WITH_FREERTOS=1  build with FreeRTOS SPI HAL (mutex + timeout)"
	@echo "make clean      remove build artefacts"
	@echo "make flash      upload the .bin to the ARIES board over xmodem"
	@echo "make run        build + flash"
	@echo "make monitor    flash, then open the serial console in picocom"
	@echo "                (Ctrl-A Ctrl-Q quits picocom)"
	@echo "make size       show section sizes"
	@echo "make disasm     regenerate disassembly listings"
	@echo "make info       show resolved configuration"
	@echo "make check-serial  verify the serial port is present and accessible"
	@echo "make test-host  host unit tests + Python tests (no board needed)"
	@echo "make RC=ppm          PPM receiver on GPIO3 (J2 pin 16), GPS on UART1"
	@echo "make LINK=esp32      ESP32 link on UART2 instead of the telemetry radio (bench only)"
	@echo "make GPS_ON_UART2=1  UART2 for the GPS, no radio and no ESP32 link"
	@echo "make list-tests list the hardware test programs in tests/"
	@echo "make esp32-build  compile check of the ESP32 logger firmware (arduino-cli)"
	@echo "make flash TEST=<name>  build + flash tests/<name>.c instead of the firmware"

-include $(OBJECTS:.o=.d)
