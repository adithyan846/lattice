# Tests

## Hardware tests (`tests/*.c`) — one hardware part at a time, on the ARIES

Each file is a standalone program with its own `main()`. Build and flash one
instead of the flight firmware, then read the result on the USB console:

```sh
make list-tests                     # what is there
make flash TEST=flash_params        # build + flash tests/flash_params.c
make monitor                        # or: picocom -b 115200 /dev/ttyUSB0
make flash                          # back to the flight firmware afterwards
```

Results print as `[PASS]` / `[FAIL] ... -> what to check`, then a summary.

| Test | Part | Notes |
|---|---|---|
| `flash_params` | boot flash (AT25SF161) on SPI3 | chip ID, write window, erase/program/verify in the last 8 KB; the saved parameters are backed up and written back |
| `esp32_link` | UART2 to the ESP32 (250000 baud) | frames both ways, CRC errors, ESP32 silences > 1.5 s; needs the ESP32 logger running |
| `esc_hang_guard` | 4 ESC outputs | **props off**: 250 Hz writes, each motor alone (corner + direction), hang guard stops the motors; type `y` to start |
| `ibus_rc` | FlySky receiver on UART1 | guided: live link, transmitter off -> failsafe detected, back on |
| `ppm_rx` | PPM receiver on GPIO3 (J2 pin 16), **3.3 V only** | raw pulses, channels, frame rate, cost of the interrupt; guided: transmitter off and on, says what the receiver really does |
| `baro`, `baro_imu`, `imu_gyro_diag`, `mpu6050*`, `motors_*`, `rc_*_diag` | earlier bring-up tests | |

`test_console.h` holds the shared print helpers (UART0 through the HAL).

## Host tests (`tests/host/`) — one firmware module at a time, no board

The new firmware modules compiled for the laptop against fake hardware
(`tests/host/fakes`), with the address/undefined-behaviour sanitizers on:
events, params, param_store (power cuts, corruption, write window),
tune_link (protocol 3, start-up text, refusal codes, USB port), PID, iBUS
parser (failsafe frames), PPM decoder and its interrupt, receiver interface,
port conflicts, ESC driver, self-test (UART2 stays with the ESP32
link) and MAVLink (timing, priority; packets decoded with `pymavlink`, which
must be installed or those tests are skipped).

```sh
make test-host      # host C tests + the Python tests in tools/tuner/tests
make esp32-build    # compile check of the ESP32 logger firmware (arduino-cli)
```

The Python tests (`tools/tuner/tests`, pytest) cover the protocol library,
flight-log reading, the flight-health checks and a start-up smoke test of the
PID Tuner window (offscreen, no board).
