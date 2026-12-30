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
           -I$(ROOT)/platform/thejas32/board -I$(ROOT)/devices/ibus -I$(ROOT)/devices/ppm \
           -I$(ROOT)/interfaces/rc -I$(ROOT)/devices/esc \
           -I$(ROOT)/interfaces/gps -I$(ROOT)/interfaces/imu -I$(ROOT)/interfaces/barometer \
           -I$(ROOT)/interfaces/compass -I$(ROOT)/devices/m10q -I$(ROOT)/devices/bmp280 \
           -isystem $(ROOT)/third_party/mavlink

FAKE_HAL  := fakes/fake_hal.c
FAKE_ORCH := fakes/fake_orchestrator.c
# the receiver interface with the iBUS driver behind it
RC        := $(ROOT)/interfaces/rc/rc_input.c $(ROOT)/devices/ibus/ibus.c
RC_PPM    := $(ROOT)/interfaces/rc/rc_input.c $(ROOT)/devices/ppm/ppm.c
CONTROL   := $(ROOT)/control/fix16.c $(ROOT)/control/filter.c

# test name -> sources under test (+ fakes)
SRC_test_events      := $(ROOT)/app/src/events.c $(FAKE_HAL)
SRC_test_params      := $(ROOT)/app/src/params.c $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_param_store := $(ROOT)/app/src/param_store.c $(ROOT)/app/src/params.c \
                        $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_tune_link   := $(ROOT)/app/src/tune_link.c $(ROOT)/app/src/params.c \
                        $(ROOT)/app/src/param_store.c $(ROOT)/app/src/events.c \
                        $(ROOT)/app/src/mavlink_out.c $(ROOT)/interfaces/gps/gps.c \
                        $(ROOT)/devices/m10q/m10q.c $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_mavlink     := $(SRC_test_tune_link)
SRC_test_tune_link_not_safe := $(SRC_test_tune_link)
SRC_test_preflight_uart2 := $(ROOT)/app/src/preflight.c $(RC) \
                        $(ROOT)/devices/esc/esc.c $(SRC_test_tune_link)
SRC_test_pid         := $(ROOT)/control/pid.c $(CONTROL)
SRC_test_attitude    := $(ROOT)/control/attitude.c $(CONTROL)
SRC_test_alt_hold    := $(ROOT)/control/alt_hold.c $(CONTROL)
SRC_test_fs_descent  := $(ROOT)/control/fs_descent.c $(CONTROL)
# the UART2 test also runs the flight loop: the real orchestrator, not the fake
SRC_test_preflight_uart2 := $(filter-out $(FAKE_ORCH),$(SRC_test_preflight_uart2)) \
                        $(ROOT)/app/src/orchestrator.c $(ROOT)/control/angle.c \
                        $(ROOT)/control/attitude.c $(ROOT)/control/gyro_cal.c \
                        $(ROOT)/control/mixer.c $(ROOT)/control/pid.c \
                        $(ROOT)/control/alt_hold.c $(ROOT)/control/fs_descent.c
SRC_test_preflight_radio := $(SRC_test_preflight_uart2) $(ROOT)/app/src/mav_link.c \
                        $(ROOT)/control/mission.c
# RC=ppm: receiver on GPIO3, GPS on UART1, radio on UART2
SRC_test_preflight_ppm := $(filter-out $(ROOT)/devices/ibus/ibus.c,$(SRC_test_preflight_radio)) \
                        $(ROOT)/devices/ppm/ppm.c
SRC_test_rc_input    := $(RC) $(FAKE_HAL)
SRC_test_rc_input_ppm := $(RC_PPM) $(FAKE_HAL)
SRC_test_ppm         := $(ROOT)/devices/ppm/ppm.c $(FAKE_HAL)
# the interrupt code itself, on simulated registers (fakes/thejas32)
SRC_test_edge_capture := $(ROOT)/platform/thejas32/edge_capture.c
SRC_test_ibus        := $(ROOT)/devices/ibus/ibus.c $(FAKE_HAL)
# runs the real flight loop with a fake receiver
SRC_test_rc_loss     := $(ROOT)/app/src/orchestrator.c $(ROOT)/app/src/events.c \
                        $(RC) $(ROOT)/devices/esc/esc.c \
                        $(ROOT)/control/angle.c $(ROOT)/control/attitude.c \
                        $(ROOT)/control/gyro_cal.c $(ROOT)/control/mixer.c \
                        $(ROOT)/control/pid.c \
                        $(ROOT)/control/alt_hold.c $(ROOT)/control/fs_descent.c $(FAKE_HAL) $(CONTROL)
SRC_test_esc         := $(ROOT)/devices/esc/esc.c $(FAKE_HAL)
# the radio link: UART2 belongs to the radio in this one, and the GPS is faked
SRC_test_mav_link    := $(ROOT)/app/src/mav_link.c $(ROOT)/control/mission.c \
                        $(filter-out $(ROOT)/interfaces/gps/gps.c $(ROOT)/devices/m10q/m10q.c,$(SRC_test_tune_link))
SRC_test_mission     := $(ROOT)/control/mission.c
SRC_test_pos_est     := $(ROOT)/control/pos_est.c $(ROOT)/control/attitude.c $(CONTROL)

TESTS := test_events test_params test_param_store test_tune_link test_tune_link_not_safe \
         test_pid test_attitude test_alt_hold test_fs_descent test_ibus test_rc_loss test_esc \
         test_preflight_uart2 test_mavlink test_pos_est \
         test_mission test_mav_link test_preflight_radio \
         test_ppm test_edge_capture test_rc_input test_rc_input_ppm test_preflight_ppm

.PHONY: all run clean
all: run

# A test rebuilds when any of its .c files or headers changes: gcc -MM lists
# them all in <test>.d, read back below.  The Makefile is a prerequisite too,
# so a change of flags or of a source list also rebuilds.
$(OUT)/test_mav_link $(OUT)/test_preflight_radio: CFLAGS += -DLINK_ESP32=0
$(OUT)/test_preflight_ppm: CFLAGS += -DRC_PPM=1 -DGPS_ON_UART1=1 -DLINK_ESP32=0
$(OUT)/test_rc_input_ppm: CFLAGS += -DRC_PPM=1 -DGPS_ON_UART1=1 -DLINK_ESP32=0 \
    -DRC_MAP_THROTTLE=1 -DRC_MAP_ROLL=3 -DRC_REV_ROLL=1 -DRC_REV_ARM=1 -DRC_REV_RTL=1
$(OUT)/test_edge_capture: CFLAGS += -I$(ROOT)/platform/thejas32 -isystem fakes/thejas32

$(OUT)/%: %.c Makefile
	@mkdir -p $(OUT)
	@$(CC) $(CFLAGS) $(INC) -MM -MP -MT $@ $< $(SRC_$*) > $@.d
	$(CC) $(CFLAGS) $(INC) -o $@ $< $(SRC_$*) -lm

-include $(addprefix $(OUT)/,$(addsuffix .d,$(TESTS)))

run: $(addprefix $(OUT)/,$(TESTS))
	@fail=0; for t in $(TESTS); do echo "== $$t"; $(OUT)/$$t || fail=1; done; \
	echo "== test_ports.sh"; sh test_ports.sh || fail=1; \
	if [ $$fail = 0 ]; then echo "ALL HOST TESTS PASSED"; else echo "HOST TESTS FAILED"; exit 1; fi

clean:
	rm -rf $(OUT)
