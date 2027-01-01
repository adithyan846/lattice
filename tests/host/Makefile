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
           -I$(ROOT)/platform/thejas32/board -I$(ROOT)/devices/ibus -I$(ROOT)/devices/esc

FAKE_HAL  := fakes/fake_hal.c
FAKE_ORCH := fakes/fake_orchestrator.c
CONTROL   := $(ROOT)/control/fix16.c $(ROOT)/control/filter.c

# test name -> sources under test (+ fakes)
SRC_test_events      := $(ROOT)/app/src/events.c $(FAKE_HAL)
PARAMS    := $(ROOT)/app/src/params.c $(ROOT)/app/src/rc_cal.c $(ROOT)/devices/ibus/ibus.c
SRC_test_params      := $(PARAMS) $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_param_store := $(ROOT)/app/src/param_store.c $(PARAMS) \
                        $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_tune_link   := $(ROOT)/app/src/tune_link.c $(ROOT)/app/src/esp_link.c $(PARAMS) \
                        $(ROOT)/app/src/param_store.c $(ROOT)/app/src/events.c \
                        $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_tune_link_not_safe := $(SRC_test_tune_link)
SRC_test_esp_link    := $(SRC_test_tune_link)
# These two watch the ESP32 link on a fake UART; test_esp_link does I2C.
DEF_test_tune_link   := -DPORT_ESP_I2C=PORT_NONE -DPORT_ESP_UART=2 -DPORT_GPS_UART=PORT_NONE
DEF_test_tune_link_not_safe := $(DEF_test_tune_link)
SRC_test_pid         := $(ROOT)/control/pid.c $(CONTROL)
SRC_test_heading     := $(ROOT)/control/heading.c $(CONTROL)
SRC_test_ibus        := $(ROOT)/devices/ibus/ibus.c $(FAKE_HAL)
SRC_test_esc         := $(ROOT)/devices/esc/esc.c $(FAKE_HAL)
# the real flight loop, compass and blocking I2C code (i2c.c: included by the test).
# No GPS: the search for a missing one blocks the disarmed loop for about 1.3 s.
SRC_test_flight_compass := $(ROOT)/app/src/orchestrator.c $(ROOT)/app/src/events.c \
                        $(ROOT)/app/src/gcs_link.c $(ROOT)/app/src/param_store.c \
                        $(PARAMS) $(ROOT)/devices/esc/esc.c \
                        $(ROOT)/control/angle.c $(ROOT)/control/attitude.c \
                        $(ROOT)/control/gyro_cal.c $(ROOT)/control/mixer.c \
                        $(ROOT)/control/pid.c $(ROOT)/control/heading.c $(FAKE_HAL) $(CONTROL) \
                        $(ROOT)/interfaces/compass/compass.c $(ROOT)/devices/ist8310/ist8310.c \
                        $(ROOT)/interfaces/gps/gps.c $(ROOT)/devices/m10q/m10q.c
DEF_test_flight_compass := -DPORT_GPS_UART=PORT_NONE $(addprefix -I$(ROOT)/,interfaces/imu interfaces/barometer interfaces/compass interfaces/gps devices/bmp280 devices/m10q) \
                        -I$(ROOT)/devices/ist8310 -I$(ROOT)/devices/qmc5883l \
                        -I$(ROOT)/devices/hmc5883l -I$(ROOT)/devices/lis3mdl
# receiver calibration: the real flight loop, PC link and flash store, fake sensors
SRC_test_rc_cal      := $(ROOT)/app/src/orchestrator.c $(ROOT)/app/src/events.c \
                        $(ROOT)/app/src/gcs_link.c $(ROOT)/app/src/param_store.c \
                        $(PARAMS) $(ROOT)/devices/esc/esc.c \
                        $(ROOT)/control/angle.c $(ROOT)/control/attitude.c \
                        $(ROOT)/control/gyro_cal.c $(ROOT)/control/mixer.c \
                        $(ROOT)/control/pid.c $(ROOT)/control/heading.c $(FAKE_HAL) $(CONTROL)
DEF_test_rc_cal      := $(DEF_test_flight_compass)

TESTS := test_rc_cal test_events test_params test_param_store test_tune_link test_tune_link_not_safe test_esp_link \
         test_pid test_ibus test_esc test_flight_compass test_heading

.PHONY: all run clean
all: run

$(OUT)/%: %.c $(wildcard fakes/*) test.h tune_link_helpers.h
	@mkdir -p $(OUT)
	$(CC) $(CFLAGS) $(DEF_$*) $(INC) -o $@ $< $(SRC_$*) -lm

run: $(addprefix $(OUT)/,$(TESTS))
	@fail=0; for t in $(TESTS); do echo "== $$t"; $(OUT)/$$t || fail=1; done; \
	if [ $$fail = 0 ]; then echo "ALL HOST TESTS PASSED"; else echo "HOST TESTS FAILED"; exit 1; fi

clean:
	rm -rf $(OUT)
