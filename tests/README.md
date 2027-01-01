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
| `esp32_link` | the ESP32 on the port set in `board/ports.h` (I2C1) | frames both ways, CRC errors, ESP32 silences > 1.5 s; needs the ESP32 logger running |
| `esc_hang_guard` | 4 ESC outputs | **props off**: 250 Hz writes, each motor alone (corner + direction), hang guard stops the motors; type `y` to start |
| `esc_idle` | 4 ESC outputs, AM32 settings | **props off**: all four at the armed idle (1050 us) for 5 s, then stop; type `y` to start, any key stops |
| `ibus_rc` | FlySky receiver on UART1 | guided: live link, transmitter off -> failsafe detected, back on |
| `heading_bench` | compass on I2C0 + IMU | **props off**, outdoors: compass axis signs, calibration, live true heading; fill in the local field first (steps in `notes/agents/NOTE_heading.md`) |
| `baro`, `baro_imu`, `imu_gyro_diag`, `mpu6050*`, `motors_*`, `rc_*_diag` | earlier bring-up tests | |

`test_console.h` holds the shared print helpers (UART0 through the HAL).

## Host tests (`tests/host/`) — one firmware module at a time, no board

The new firmware modules compiled for the laptop against fake hardware
(`tests/host/fakes`), with the address/undefined-behaviour sanitizers on:
events, params, param_store (power cuts, corruption, write window),
tune_link (protocol 3, start-up text, refusal codes, USB port), the I2C link to
the ESP32 (both halves, with lost and damaged packets), the armed flight loop
with the ESP32 unplugged, jammed or restarting, port clashes in `ports.h`, PID,
iBUS parser (failsafe frames), ESC driver.

```sh
make test-host      # host C tests + the Python tests in tools/tuner/tests
make esp32-build    # compile check of the ESP32 logger firmware (arduino-cli)
```

The Python tests (`tools/tuner/tests`, pytest) cover the protocol library,
flight-log reading, the flight-health checks and a start-up smoke test of the
PID Tuner window (offscreen, no board).
