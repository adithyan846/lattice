# Developer Notes

---
tags: [index, overview, status, bring-up, hal]
status: active
created: 2026-11-01
updated: 2026-11-18
---

# Developer Notes

> Project overview, current status, development workflow, what works, and what is broken.
> **Last updated: 2026-11-18** — register-level I2C HAL landed.

## Project Overview

The Lattice Flight Controller is a flight-control firmware for the CDAC VEGA
THEJAS32 (ARIES v3) RISC-V board.

- **Toolchain:** `riscv32-vega-elf-gcc` (rv32im_zicsr / ilp32), auto-detected from
  `~/vega-tools/bin` or the Arduino VEGA package.
- **RTOS:** FreeRTOS (git submodule `freertos-thejas32/`), optional —
  bare-metal build is the default.
- **Flash:** xmodem loader; `make flash`, console via picocom at 115200.

---

## Current Status (2026-11-18)

| Area | State | Notes |
|---|---|---|
| Bare-metal build | ✅ works | `make` links, 64 KB RAM used |
| FreeRTOS build | ✅ links | `make WITH_FREERTOS=1`; app does not start the scheduler yet |
| HAL GPIO / UART / Timer | ✅ verified | UART fix documented in [[hal_implementation_notes|HAL Implementation Notes — UART Debug Fix]] |
| HAL SPI | ✅ verified | `spi_baremetal.c` / `spi_freertos.c` |
| **HAL I2C** | 🟡 **build-verified** | New register-level `platform/thejas32/i2c.c`, ported from `main.c`; **hardware verification pending** (v8 test app archived as `tests/mpu6050usinghal.c`) |
| **HAL PWM** | 🟡 **build-verified** | `hal_pwm.h` + `platform/thejas32/pwm.c`, time-based wrapper over PWMC; `app/src/main.c` now drives the ESCs through it |
| BMP280 (baro) | ✅ works | SPI2, per-register reads |
| LSM6DSO (IMU) | ✅ works | SPI1, 12-byte burst at `0x22` |
| MPU6050 (IMU) | ✅ works (pre-HAL) / 🟡 (HAL) | Old direct-register version verified `bad=0`; HAL version not yet flashed |
| ESC / PWMC bench | ✅ works | v2.3.0 app; PWM clock must be `SYSTEM_FREQUENCY` |
| Control math | ✅ code complete | `fix16`, PID, attitude, filters, mixer — **not wired into the app** |
| RC input / flight loop | ❌ not started | No receiver driver, no arm state machine in a flight app |
| CMakeLists.txt | ❌ stale | Agreed to delete; only Makefile is maintained |

Detailed I2C write-up: **[[01-hal-i2c-port|HAL I2C Port]]**.

---

## Development Workflow

This is the project's actual development loop — keep following it:

```
1. Write a bring-up app in app/src/main.c
        ↓ works on hardware?
2. Move the mechanism into hal/include/ + platform/thejas32/
        ↓ works through the HAL?
3. Build devices/ drivers on top of the HAL
        ↓ works through the interface?
4. Move the mechanism to interfaces/ (stable API)
        ↓ everything works?
5. Archive the working app in tests/
```

Consequences:

- `app/src/main.c` is the **current active app** and the Makefile only builds
  that file. Other entry points must be moved into place (or an `APP=` selector
  added) to run them.
- `tests/` is the archive of apps that already worked end-to-end.
- A bring-up app is allowed to be ugly; only the promoted HAL/driver code needs
  to be clean.

---

## Actual Directory Layout

```
lattice/
├── app/src/                 # Active app(s) — Makefile builds main.c only
├── hal/include/             # Portable HAL API (spi, i2c, gpio, uart, pwm, timer, adc, errno)
├── platform/thejas32/       # HAL implementations
│   ├── i2c.c                # NEW: register-level I2C (no BSP)
│   ├── i2c_freertos.c       # OLD: still BSP-based (port pending)
│   ├── spi_baremetal.c
│   ├── spi_freertos.c
│   ├── gpio.c, uart.c, timer.c, pwm.c, div64.c
│   └── board/               # board_init(), pin map
├── devices/                 # bmp280/, lsm6dso/, mpu6050/ (register map)
├── interfaces/              # imu/, barometer/ — stable data APIs
├── control/                 # fix16, pid, attitude, filter, mixer, gyro_cal, angle
├── core/, utils/            # helpers
├── tests/                   # archived working bench apps
├── sim/                     # drone_viz.c — host 3D attitude viewer
├── notes/                   # this vault
├── freertos-thejas32/       # FreeRTOS + VEGA BSP (submodule)
└── Makefile                 # the only maintained build
```

---

## Build / Flash / Verify

```bash
make                    # bare-metal build  -> build/firmware.elf/.bin/.hex
make WITH_FREERTOS=1    # FreeRTOS build (RTOS HAL selection)
make size               # memory usage
make flash              # build + flash over xmodem
make monitor            # flash + picocom @ 115200 (target depends on flash)
```

Toolchain overrides: `make VEGA_TOOLS=/path`, `make TOOLCHAIN_BIN=/path`.

**Note:** the FreeRTOS build links but `main.c` never calls `vTaskStartScheduler()`;
it exists to exercise the RTOS HAL variants, not to run a flight task yet.

---

## What Works, and How It Was Achieved

### 1. Toolchain + minimal board bring-up
`make`/`make flash` were made reliable first. UART was a trap: re-calling the
BSP `init_uart()` corrupted every byte because the bootloader had already
configured UART_0 at 115200 with a different divisor. Fix: never re-init UART_0.
See [[hal_implementation_notes|HAL Implementation Notes — UART Debug Fix]].

### 2. GPIO / timer / LED
`hal_gpio_write()` + `hal_timer_delay_ms()` verified with the LED heartbeat.
Gotcha: the BSP `GPIO_read_pin()` switches the pin to input, so the app tracks
LED state in a variable instead of using `hal_gpio_toggle()`.

### 3. SPI HAL + sensors
Two implementations of the same `hal_spi.h` API:
`spi_baremetal.c` (busy-wait, bounded) and `spi_freertos.c` (mutex + timeout).
BMP280 and LSM6DSO run over SPI. The BMP280 driver deliberately reads **one
register per transaction** — auto-increment bursts were unreliable.
SPI debugging history: [[debugging-report|SPI HAL Debugging Report]].

### 4. ESC / PWM bench
The ESC path is 50 Hz, 20 ms period, pulse widths in PWMC clock ticks
(not duty %). Lessons that cost hardware time:

- Duty-% had 200 µs resolution, so "disarmed" 1000 µs and "idle" 1060 µs looked
  identical. Use ticks.
- The PWMC does not latch an `On_Off` change on a running channel. Every update
  must reload `On_Off → Control → Period` and restart the controller.
- `gen_LeftAlign_PWM_Continuous_Mode()` prints `\rHIGH` and restarts all
  channels per call — not usable inside a control loop.
- The PWM clock is `SYSTEM_FREQUENCY` (100 MHz). One app hardcoded 40 MHz —
  wrong (`main_full.c`).
- Output is written to 1000 µs **before** slow init work wherever possible.

### 5. Control math (committed, not integrated)
`control/` contains integer-only implementations: `fix16`, PID, complementary
attitude filter, PT1 filters, gyro calibration, Quad-X mixer, sin table.
Floating point is forbidden — soft-float on this toolchain returns wrong,
non-repeatable values (see `interfaces/imu/imu.h`).

### 6. Last achievement — register-level I2C HAL (2026-11-18)

The BSP I2C path was unreliable (address-NACK handling, ACK sampling timing,
16-byte FIFO), while the register-level sequence in the MPU6050 bring-up app
worked. It was promoted to the HAL:

1. **Prove it in `app/src/main.c`** — a 1:1 port of C-DAC's Arduino `Wire.cpp`
   with added timeouts, per-step SR0/SR1 error reporting, and RX FIFO draining.
   On hardware: scan found `0x68`, `WHO_AM_I = 0x68`, stream `bad=0`.
2. **Keep the exact sequences** — `begin_tx`, `end_tx`, `request_from` and the
   probe were moved into `platform/thejas32/i2c.c` without reordering a single
   register write.
3. **Add HAL state and errors** — per-bus base/freq/init flags; map
   timeout → `-ETIMEDOUT`, address NACK → `-ENXIO`, data NACK → `-EIO`.
4. **Keep the API stable** — `hal_i2c.h` signatures unchanged; added
   `HAL_I2C_BUS_COUNT` and the rule "zero-length write = address probe".
5. **Enforce the FIFO limit** — reads > 16 bytes return `-ENOTSUP` before
   touching the bus and print a one-time warning. No auto-chunking.
6. **Rewire the app** — the MPU6050 app now called only `hal_i2c_*`; the
   register code is gone from it. That app is archived as
   `tests/mpu6050usinghal.c`.
7. **Verify the build** — both modes link; no warnings from changed files.
   **Hardware flash is the remaining step.**

Full register map, transaction flow and verification checklist:
**[[01-hal-i2c-port|HAL I2C Port]]**.

---

## Broken Things / Gotchas (do not re-learn)

1. **Soft-float is broken** on the VEGA toolchain — same input gives different
   results. Use integers/`fix16_t` everywhere in the data path.
2. **I2C RX FIFO is 16 bytes.** The controller cannot do larger reads.
   `hal_i2c_*` rejects them; split in the driver only for static data or
   auto-incrementing registers from the same sample.
3. **ACK sampling on I2C needs a delay for probes.** `TxC` sets before the ACK
   bit is valid; a scan without ~100 µs wait reports every address as present.
   The data path needs no delay (verified `EXTRA_ACK_DELAY_US = 0`).
4. **UART_0 must not be re-initialised** — the bootloader's config is correct.
5. **GPIO reads change pin direction** — keep output state in software.
6. **PWMC reload rules** — see ESC section above; never use duty %.
7. **BMP280 auto-increment bursts** were unreliable; read one register at a time.
8. **`CFLAGS :=` overwrote `-DWITH_FREERTOS`** in the Makefile. Fixed
   2026-11-18; macro is now appended after `CFLAGS` is defined. Do not move it
   back above.
9. **FreeRTOS hooks after the merge** — the working-tree `main.c` lost
   `vApplicationMallocFailedHook`/idle/tick. Guarded stubs were added under
   `#ifdef WITH_FREERTOS`; the stack-overflow hook lives in `board.c`.
10. **`hal_pwm` is time-based and builds, but is still unused.** `hal_pwm.h` +
    `platform/thejas32/pwm.c` now mirror the verified `esc_write()` sequence
    from `tests/motors_sensors.c` 1:1: microsecond periods/pulses, atomic
    multi-channel `hal_pwm_write()`, disable → reload → enable per update.
    Only `pwm.c` may include the BSP `pwmc.h`/`config.h`. `app/src/main.c`
    already uses it; `tests/motors_sensors.c` still calls BSP `pwmc` directly
    and stays as the reference.
11. **CMake is stale** (only BSP `i2c.c`, no `control/`/`interfaces/`/new HAL).
    Delete rather than maintain two build systems.

---

## Application Inventory

| App | Status | Purpose |
|---|---|---|
| `app/src/main.c` | active | **HAL bring-up**: BMP280 + LSM6DSO + 4x ESC through `hal_*` only; port of `tests/motors_sensors.c` with BSP `pwmc` replaced by `hal_pwm` |
| `tests/motors_sensors.c` | working | reference motor order/direction test (M1→M4), still BSP-direct; the golden PWM/ESC sequence |
| `tests/mpu6050usinghal.c` | build-verified | MPU6050 v8 over `hal_i2c_*` — the app the I2C HAL came from |
| `tests/mpu6050.c` | verified | pre-HAL v5 MPU6050 app (`bad=0` on hardware) |
| `tests/motors_throttleonly.c` | working | ESC v2.3.0 bench (arming, failsafe, slew limit), BSP-direct |
| `tests/baro_imu.c` | working | baro + IMU sensor app |
| `tests/baro.c` | working | baro-only stage (subsumed by `baro_imu.c`) |
| `sim/drone_viz.c` | working | host raylib viewer; parses the MPU UART stream |

Only `app/src/main.c` is compiled. To run another app, swap it in or add an
`APP=` selector to the Makefile (recommended).

---

## Repo State / Cleanup Backlog

Current blockers (as of 2026-11-18):

- `Makefile` and `app/src/main.c` are **unmerged (`UU`)** from an aborted merge.
  The working tree builds, so `git add` resolves them once content is confirmed.
- `platform/thejas32/i2c.c`, `i2c_freertos.c`, `pwm.c`, `devices/mpu6050/`,
  `tests/`, `sim/` are **untracked** and must be added deliberately.
- `git stash@{0}` (`WIP on (no branch): 49c4d77`) still needs review.
- `origin/main` has a BMP280 driver update that `feature/lsm6ds0` does not —
  a `main → feature/lsm6ds0` merge is still owed.
- Root `main.c.bak` is identical to `tests/motors_sensors.c`; `app/src/main.sensors`
  is identical to `tests/baro_imu.c`; `app/src/main.bak` is identical to
  `app/src/onlysensors.c`.
- `CMakeLists.txt` agreed for deletion; `sim/drone_viz` binary must not be committed.
- `app/src/` still holds backup copies (`main.aaaa`, `main.c.firstbaremetal`,
  `main.c.popped`, `main_full.c`, `bringup.bak2`, …) — cleanup pending.

Suggested commit order:

1. `chore:` resolve stale merge state, drop backups, ignore the sim binary
2. `feat(hal):` register-level I2C HAL (`i2c.c`, `hal_i2c.h`, `hal_errno.h`, Makefile)
3. `fix(build):` `-DWITH_FREERTOS` propagation + RTOS hooks
4. `test(app):` MPU6050 bring-up over the HAL
5. `chore:` track `tests/` + `sim/`, refresh docs
6. `merge main` into `feature/lsm6ds0`, re-test both builds

---

## Next Steps

**P0 — first bench-verified flight loop**

1. Flash and verify `main.c` over the HAL (`FOUND 0x68`, `WHO_AM_I 0x68`, `bad=0`).
2. One canonical flight app: IMU → attitude → PID → mixer → per-motor PWM at a
   fixed rate (≥ 500 Hz).
3. RC input (SBUS/CRSF/PPM) + arm/disarm state machine + failsafe.
4. Persist calibration offsets and PID gains (flash) instead of `#define`s.
5. Verify the PWM tick clock with a scope (1000 µs at boot).

**P1**

6. Measured fixed-rate loop or FreeRTOS tasks (sensor / control / telemetry).
7. Telemetry frames + host parser (extend `sim/drone_viz.c`).
8. PID anti-windup/integral limits; verify mixer sign conventions.
9. Port `i2c_freertos.c` to the register-level implementation.

**P2**

10. Host unit tests for `fix16`/PID/mixer/attitude; CI for both build modes.
11. Docs: pinout, bring-up checklist, test log.
12. Version tags and a clean `main` integration branch.

---

## Navigation

- [[01-hal-i2c-port|HAL I2C Port]] — register map, transaction flow, verification checklist
- [[Architecture Details]] — layer specifications
- [[API Reference]] — HAL headers and functions
- [[Flash Workflow]] — flashing and monitoring
- [[Makefile Evolution]] — build system history
- [[Makefile Audit + Proposed HAL-OS Architecture]] — HAL/OS design discussion
- [[01-sensor-architecture|Sensor Architecture]] — driver → interface → app pattern
- [[debugging-report|SPI HAL Debugging Report]] — BMP280/SPI bring-up history
- [[hal_implementation_notes|HAL Implementation Notes — UART Debug Fix]] — UART double-init fix

All notes link back to [[_index.md]].
