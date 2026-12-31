# Host unit tests: each firmware module on its own, compiled for the laptop
# with fake hardware (tests/host/fakes).  Run from the repo root:
#     make test-host            (or: make -C tests/host)
# Every test is its own program because the modules keep static state.

ROOT    := ../..
OUT     := $(ROOT)/build/host-tests
CC      := gcc
CFLAGS  := -std=c11 -O1 -g -Wall -Wextra -Werror -Wno-unused-function \
           -fsanitize=address,undefined -fno-omit-frame-pointer
INC     := -I. -Ifakes -I$(ROOT)/app/src -I$(ROOT)/control -I$(ROOT)/hal/include \
           -I$(ROOT)/platform/thejas32/board -I$(ROOT)/devices/ibus -I$(ROOT)/devices/esc \
           -I$(ROOT)/interfaces/gps -I$(ROOT)/interfaces/imu -I$(ROOT)/interfaces/barometer \
           -I$(ROOT)/interfaces/compass -I$(ROOT)/devices/m10q -I$(ROOT)/devices/bmp280 \
           -I$(ROOT)/devices/ads1015 -I$(ROOT)/platform/thejas32 \
           -isystem $(ROOT)/third_party/mavlink

FAKE_HAL  := fakes/fake_hal.c
FAKE_ORCH := fakes/fake_orchestrator.c
CONTROL   := $(ROOT)/control/fix16.c $(ROOT)/control/filter.c
# the real flight loop and everything it calls (receiver and ESC drivers included)
FLIGHT    := $(ROOT)/app/src/orchestrator.c $(ROOT)/control/angle.c \
             $(ROOT)/control/attitude.c $(ROOT)/control/gyro_cal.c \
             $(ROOT)/control/mixer.c $(ROOT)/control/pid.c \
             $(ROOT)/control/alt_hold.c $(ROOT)/control/fs_descent.c \
             $(ROOT)/control/heading.c $(ROOT)/control/battery.c \
             $(ROOT)/control/pos_est.c $(ROOT)/control/nav.c fakes/fake_adc.c

# test name -> sources under test (+ fakes)
SRC_test_events      := $(ROOT)/app/src/events.c $(FAKE_HAL)
SRC_test_params      := $(ROOT)/app/src/params.c $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_param_store := $(ROOT)/app/src/param_store.c $(ROOT)/app/src/params.c \
                        $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_tune_link   := $(ROOT)/app/src/tune_link.c $(ROOT)/app/src/esp_link.c $(ROOT)/app/src/params.c \
                        $(ROOT)/app/src/param_store.c $(ROOT)/app/src/events.c \
                        $(ROOT)/app/src/mavlink_out.c $(ROOT)/interfaces/gps/gps.c \
                        $(ROOT)/devices/m10q/m10q.c $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_mavlink     := $(SRC_test_tune_link)
SRC_test_tune_link_not_safe := $(SRC_test_tune_link)
SRC_test_preflight_uart2 := $(ROOT)/app/src/preflight.c $(ROOT)/devices/ibus/ibus.c \
                        $(ROOT)/devices/esc/esc.c $(SRC_test_tune_link)
SRC_test_esp_link    := $(SRC_test_tune_link)
# These watch the ESP32 link on a fake UART (UART2, no GPS); test_esp_link does I2C.
DEF_test_tune_link   := -DPORT_ESP_I2C=PORT_NONE -DPORT_ESP_UART=2 -DPORT_GPS_UART=PORT_NONE
DEF_test_tune_link_not_safe := $(DEF_test_tune_link)
DEF_test_preflight_uart2 := $(DEF_test_tune_link)
DEF_test_mavlink     := $(DEF_test_tune_link)
SRC_test_pid         := $(ROOT)/control/pid.c $(CONTROL)
# the UART2 test also runs the flight loop: the real orchestrator, not the fake
SRC_test_preflight_uart2 := $(filter-out $(FAKE_ORCH),$(SRC_test_preflight_uart2)) $(FLIGHT)
# armed flight loop with the real I2C register code (included by the test)
SRC_test_flight_i2c  := $(SRC_test_preflight_uart2)
SRC_test_attitude    := $(ROOT)/control/attitude.c $(CONTROL)
SRC_test_alt_hold    := $(ROOT)/control/alt_hold.c $(CONTROL)
SRC_test_fs_descent  := $(ROOT)/control/fs_descent.c $(CONTROL)
SRC_test_heading     := $(ROOT)/control/heading.c $(CONTROL)
SRC_test_battery     := $(ROOT)/control/battery.c
# test_ads1015.c includes adc_bus.c itself, to put a fake controller under it
SRC_test_ads1015     := $(ROOT)/devices/ads1015/ads1015.c $(ROOT)/control/battery.c
SRC_test_flight_battery = $(SRC_test_rc_loss) $(ROOT)/app/src/params.c
SRC_test_nav         := $(ROOT)/control/nav.c $(ROOT)/control/pos_est.c \
                        $(ROOT)/control/fs_descent.c $(CONTROL)
SRC_test_pos_est     := $(ROOT)/control/pos_est.c $(ROOT)/control/attitude.c $(CONTROL)
SRC_test_ibus        := $(ROOT)/devices/ibus/ibus.c $(FAKE_HAL)
# runs the real flight loop with a fake receiver
SRC_test_rc_loss     := $(FLIGHT) $(ROOT)/app/src/events.c \
                        $(ROOT)/devices/ibus/ibus.c $(ROOT)/devices/esc/esc.c $(FAKE_HAL) $(CONTROL)
# when arming and level calibration are refused, same loop with a movable IMU
SRC_test_arm_checks  := $(SRC_test_rc_loss)
SRC_test_esc         := $(ROOT)/devices/esc/esc.c $(FAKE_HAL)
# motors against prints and a hung IMU; esc.c and pwm.c are included by the test
SRC_test_motor_stop  := $(filter-out %/esc.c,$(SRC_test_rc_loss))
DEF_test_motor_stop  := -Wl,--wrap=events_post -iquote $(ROOT)/freertos-thejas32/Demo/RISCV_CDAC_THEJAS32/thejas32_hal/drivers/vega-sdk_freertos_thejas32/bsp/include
# the same loop with the real compass and blocking I2C code (i2c.c: included by the test)
SRC_test_flight_compass := $(SRC_test_rc_loss) $(ROOT)/app/src/gcs_link.c \
                        $(ROOT)/interfaces/compass/compass.c $(ROOT)/devices/ist8310/ist8310.c \
                        $(ROOT)/interfaces/gps/gps.c $(ROOT)/devices/m10q/m10q.c
DEF_test_flight_compass := -I$(ROOT)/devices/ist8310 -I$(ROOT)/devices/qmc5883l \
                        -I$(ROOT)/devices/hmc5883l -I$(ROOT)/devices/lis3mdl

TESTS := test_events test_params test_param_store test_tune_link test_tune_link_not_safe \
         test_preflight_uart2 test_esp_link test_flight_i2c \
         test_pid test_attitude test_ibus test_rc_loss test_esc test_flight_compass test_motor_stop \
         test_arm_checks test_alt_hold test_fs_descent test_mavlink test_pos_est test_heading \
         test_battery test_ads1015 test_flight_battery test_nav

.PHONY: all build run run-parallel clean
all: run

# A test rebuilds when any of its .c files or headers changes: gcc -MM lists
# them all in <test>.d, read back below.  The Makefile is a prerequisite too,
# so a change of flags or of a source list also rebuilds.
$(OUT)/%: %.c Makefile
	@mkdir -p $(OUT)
	@$(CC) $(CFLAGS) $(DEF_$*) $(INC) -MM -MP -MT $@ $< $(SRC_$*) > $@.d
	$(CC) $(CFLAGS) $(DEF_$*) $(INC) -o $@ $< $(SRC_$*) -lm

-include $(addprefix $(OUT)/,$(addsuffix .d,$(TESTS)))

run: $(addprefix $(OUT)/,$(TESTS))
	@fail=0; sh check_ports.sh || fail=1; for t in $(TESTS); do echo "== $$t"; $(OUT)/$$t || fail=1; done; \
	if [ $$fail = 0 ]; then echo "ALL HOST TESTS PASSED"; else echo "HOST TESTS FAILED"; exit 1; fi

# The same checks, each on its own: make -j8 run-parallel.  Output and exit
# code of each go to $(LOGDIR).
build: $(addprefix $(OUT)/,$(TESTS))
LOGDIR ?= $(OUT)/logs
PAR := $(addprefix par-,$(TESTS)) par-check_ports par-python
.PHONY: $(PAR)
run-parallel: $(PAR)
par-check_ports: CMD = sh check_ports.sh
par-python: CMD = LATTICE_MAVLINK_GEN=$(abspath $(OUT))/test_mavlink python3 -m pytest -q .
par-python: build
$(addprefix par-,$(TESTS)): par-%: $(OUT)/%
$(PAR): CMD ?= $(OUT)/$(@:par-%=%)
$(PAR):
	@mkdir -p $(LOGDIR); ( $(CMD) ) >$(LOGDIR)/$(@:par-%=%).log 2>&1; rc=$$?; \
	    echo $$rc >$(LOGDIR)/$(@:par-%=%).rc; exit $$rc

clean:
	rm -rf $(OUT)
