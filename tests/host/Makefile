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
SRC_test_params      := $(ROOT)/app/src/params.c $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_param_store := $(ROOT)/app/src/param_store.c $(ROOT)/app/src/params.c \
                        $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_tune_link   := $(ROOT)/app/src/tune_link.c $(ROOT)/app/src/esp_link.c $(ROOT)/app/src/params.c \
                        $(ROOT)/app/src/param_store.c $(ROOT)/app/src/events.c \
                        $(FAKE_ORCH) $(FAKE_HAL) $(CONTROL)
SRC_test_tune_link_not_safe := $(SRC_test_tune_link)
SRC_test_esp_link    := $(SRC_test_tune_link)
# These two watch the ESP32 link on a fake UART; test_esp_link does I2C.
DEF_test_tune_link   := -DPORT_ESP_I2C=PORT_NONE -DPORT_ESP_UART=2 -DPORT_GPS_UART=PORT_NONE
DEF_test_tune_link_not_safe := $(DEF_test_tune_link)
SRC_test_pid         := $(ROOT)/control/pid.c $(CONTROL)
SRC_test_alt_hold    := $(ROOT)/control/alt_hold.c $(CONTROL)
SRC_test_ibus        := $(ROOT)/devices/ibus/ibus.c $(FAKE_HAL)
SRC_test_esc         := $(ROOT)/devices/esc/esc.c $(FAKE_HAL)

TESTS := test_events test_params test_param_store test_tune_link test_tune_link_not_safe test_esp_link \
         test_pid test_alt_hold test_ibus test_esc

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
