# Developer Notes

---
tags: [index, overview, status, bring-up, hal]
status: active
created: 2026-11-01
updated: 2026-12-08
---

# Developer Notes

> Project overview, current status, development workflow, what works, and what is broken.
> **Last updated: 2026-11-18** — `feature/lsm6ds0` merged into `main` (`2d06977`),
> BMP280 resolved as a hybrid (feature implementation + main's register map),
> full project history recorded below. **_Not pushed yet._**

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
| Bare-metal build | ✅ works | `make` links, 64 KB RAM used (`2d06977`) |
| FreeRTOS build | ✅ links | `make WITH_FREERTOS=1`, 86 KB RAM; app does not start the scheduler yet |
| **Branch merge** | ✅ **done locally** | `feature/lsm6ds0` merged into `main` as `2d06977` (`--no-ff`); `main` is local-only, **not pushed** |
| HAL GPIO / UART / Timer | ✅ verified | UART fix documented in [[hal_implementation_notes|HAL Implementation Notes — UART Debug Fix]] |
| HAL SPI | ✅ verified | `spi_baremetal.c` / `spi_freertos.c` |
| **HAL I2C** | 🟡 **build-verified** | New register-level `platform/thejas32/i2c.c`, ported from `main.c`; **hardware verification pending** (v8 test app archived as `tests/mpu6050usinghal.c`) |
| **HAL PWM** | 🟡 **build-verified** | `hal_pwm.h` + `platform/thejas32/pwm.c`, time-based wrapper over PWMC; `app/src/main.c` now drives the ESCs through it |
| BMP280 (baro) | ✅ works | SPI2, per-register reads; **hybrid** header (feature API + main's register map) |
| LSM6DSO (IMU) | ✅ works | SPI1, 12-byte burst at `0x22` |
| MPU6050 (IMU) | ✅ works (pre-HAL) / 🟡 (HAL) | Old direct-register version verified `bad=0`; HAL version not yet flashed |
| ESC / PWMC bench | ✅ works | v2.3.0 app; PWM clock must be `SYSTEM_FREQUENCY` |
| Control math | ✅ code complete | `fix16`, PID, attitude, filters, mixer — **not wired into the app** |
| RC input / flight loop | ❌ not started | No receiver driver, no arm state machine in a flight app |
| CMakeLists.txt | ❌ stale | Agreed to delete; only Makefile is maintained |
| Host viewer | ✅ works | `sim/drone_viz` **binary is tracked** so friends can run it without compiling (x86-64) |

Detailed I2C write-up: **[[01-hal-i2c-port|HAL I2C Port]]**.
Flight-controller tuning (defaults and why, 10" filters, I-term hold, level trim, PID Tuner): **[[PID Tuning Notes]]**.

---

## Project History (complete commit timeline)

Every commit on `main`, oldest first. This is the unedited story — including
the dead ends — so nobody has to reconstruct it from `git log` again.

| Commit | Date | Branch | What it did |
|---|---|---|---|
| `361b1f8` | 2026-10-29 | `main` | First commit: empty project skeleton. |
| `98a039f` | 2026-10-29 | `main` | Added the FreeRTOS THEJAS32 port as a submodule. |
| `a84630e` | 2026-10-29 | `main` | Repaired the submodule (bad first add). |
| `0d6c7eb` | 2026-10-29 | `main` | Submodule bumped to latest. |
| `2e94f04` | 2026-10-31 | `main` | Submodule pinned at `91200cc`. |
| `c472341` | 2026-10-31 | `main` | Directory structure with placeholder files. |
| `6f1dffe` | 2026-11-02 | `main` | Makefile derived from the FreeRTOS one; first LED blink built and flashed. |
| `5cc0df5` | 2026-11-02 | `main` | Include directories wired into the Makefile. |
| `3e60d2c` | 2026-11-02 | `main` | First GPIO main through the HAL; `hal_uart_write` still untested. |
| `f88902d` | 2026-11-03 | `main` | UART monitor fixed — never re-init UART_0 (bootloader already did). |
| `bc428bf` | 2026-11-03 | `main` | SPI HAL (bare-metal + FreeRTOS); Makefile switched from wildcards to explicit source lists. |
| `7ce1e06` | 2026-11-03 | `main` | **BMP280 v1** (740-line driver, 6-line header) + `interfaces/barometer/` + notes. |
| `34cc782` | 2026-11-03 | `main` | Sensor-integration notes. **This is the fork point.** |
| `49c4d77` | 2026-11-08 | `feature/lsm6ds0` | "initial working driver": **BMP280 v2** (`bmp280_init`/`update` API, integer math, per-byte reads), new **LSM6DSO** driver + `interfaces/imu/`, board GPIO/I2C/SPI bring-up, Makefile work, udev rule for the serial adapter, sensor app. |
| `0d926c2` | 2026-11-10 | `main` | **BMP280 v3 rewrite** on `main`: full register map in the header, new `begin`/`measure` API, float compensation. Touched only `.gitignore`, `bmp280.c`, `bmp280.h`, `barometer.c`. **Never compiled** (see below). |
| `62a5ac6` | 2026-11-13 | `feature/lsm6ds0` | Control stack (`fix16`, PID, complementary attitude, PT1 filters, gyro calibration, Quad-X mixer, sin table), real 64-bit µs timer, `div64.c` soft-division fix. |
| `7914b72` | 2026-11-18 | `feature/lsm6ds0` | Register-level I2C HAL, time-based PWM HAL, `tests/` archive, host 3D viewer `sim/drone_viz`, HAL-only bring-up app, I2C/HAL notes. |
| `2d06977` | 2026-11-18 | `main` | **Merge** of `feature/lsm6ds0` into `main` (`--no-ff`), BMP280 resolved as the hybrid described below. |

Branches only ever diverged at `34cc782`:

```
34cc782 (common)
├── main:    0d926c2 (Nov 10, BMP280 rewrite only)
└── feature: 49c4d77 (Nov 8) → 62a5ac6 (Nov 13) → 7914b72 (Nov 18)
                     └────────────── 2d06977 (Nov 18, merge) ──────┘
```

`main` never contained LSM6DSO, the I2C/PWM implementations, control code,
tests or the simulator — all of that lived only on the feature branch.

`origin/reference` (`ca4bac6`) is unrelated: a "reference" sample file tree
(`demo-filetree-lattice/`) pushed by someone else. It is **not** a reference
implementation of these drivers.

### Abandoned / rewritten history (not on any branch)

These exist only in the reflog/unreachable objects and will disappear on `gc`.
They are recorded here for completeness:

- `f741450` (2026-11-05) — an earlier "added bmp280 device and barometer
  interface" commit made off `bc428bf`; superseded by `7ce1e06`/`34cc782` on
  `main`. `bmp280.c` was 738 lines.
- `13f103b` → `3784f4b` → `047a054` — the **reverted first merge attempt**
  (wrong BMP280 resolution: feature driver won outright, main's header thrown
  away). Kept for a while as local branch `merge-attempt`, then deleted.
- `c3d4a48` — the first `git stash` (`WIP on (no branch): 49c4d77`), dropped
  after confirming its Makefile/`main.c`/`hal_pwm.h` changes were already in
  the merged tree.

---

## The BMP280 Saga (why there are three drivers)

The BMP280 was written three times, on two branches, and only one version ever
ran on hardware. This is the single most confusing part of the repo.

| Version | Commit | Driver | Header | API | Runs? |
|---|---|---|---|---|---|
| v1 | `7ce1e06` | 740 lines | 6 lines | internal | no — replaced by v2 |
| v2 (feature) | `49c4d77` | 723 lines | 32 lines | `bmp280_init(bus)`, `bmp280_update()`, `bmp280_last_chip_id()` | ✅ **yes**, on hardware |
| v3 (main) | `0d926c2` | 396 lines | 132 lines | `bmp280_begin()`, `bmp280_measure()` | ❌ **never built** |

### v2 vs v3 — the actual differences

| | `main` v3 (`0d926c2`) | feature v2 (`49c4d77`) |
|---|---|---|
| Compensation | `float` (`/ 100.0f`) | **integer** (`t_fine`, centi-°C, Pa) |
| Calibration read | one 24-byte burst at `0x88` | `read_regs()` loops **one byte per SPI transaction** |
| Data read | 3-byte bursts at `0xF7`/`0xFA` | per-byte loop for the same registers |
| Device instance | `static bmp280_device` inside the `.c` | `static` instance + accessor |
| `barometer.c` | calls `bmp280_measure()`, **throws the result away** (never `publish()`, so `barometer_get_latest()` can never return data) | publishes the sample **and** computes altitude from an integer lookup table |
| Hardware status | never compiled | verified (`baro` readings in the notes) |

Both hard facts that decide this: **soft-float is broken on this toolchain**
(wrong, non-repeatable results), and **auto-increment SPI bursts on the BMP280
were unreliable on this board** — so v3's float + burst design could not work
even after its compile errors were fixed.

### Why `0d926c2` does not compile

Built from a clean extraction of `origin/main`:

```
interfaces/barometer/barometer.c:22: error: 'bmp280_device' undeclared
interfaces/barometer/barometer.c:28: error: 'bmp280_device' undeclared

devices/bmp280/bmp280.h:116: error: unknown type name 'bool'          # no <stdbool.h>
devices/bmp280/bmp280.c:98:  error: static declaration of 'bmp280_read_calibration'
                                    follows non-static declaration   # vs bmp280.h:125
devices/bmp280/bmp280.c:389: error: redefinition of 'bmp280_read_calibration'
devices/bmp280/bmp280.c:12:  warning: 'bmp280_device' defined but not used
```

Also in that commit: `bmp280.h` declares `bmp280_get_device()` but `bmp280.c`
never defines it, and `BMP280_SPI_READ` / `BMP280_SPI_WRITE_MASK` are each
defined twice in the same header. Its `Makefile` has no `.DEFAULT_GOAL`, so
plain `make` on `main` just printed the source list — it had never been built.

**The header was good; the implementation was not.** That is the whole reason
for the hybrid.

### The hybrid resolution used in `2d06977`

The merge conflicted in exactly three files. Resolution:

| File | Resolution |
|---|---|
| `devices/bmp280/bmp280.c` | **feature's implementation** (compiles, integer-only, per-byte reads, hardware-verified). Only change: register/timing `#define`s that moved to the header were deleted to avoid redefinition. |
| `devices/bmp280/bmp280.h` | **hand-built hybrid**: feature's error codes and 3-function API + v3's register map, bit masks, `OSRS_*`/`FILTER_*`/`MODE_*`/`STANDBY_*` encodings and `*_DEFAULT` names. |
| `interfaces/barometer/barometer.c` | **feature's version** (initialises from `BOARD_SPI_BARO_BUS`, calls `bmp280_update()`, publishes, integer altitude table). |
| everything else | feature's — `main` never touched those files, so there was no conflict. |

Two bugs in v3's header were fixed during the import:

1. `BMP280_SPI_READ` / `BMP280_SPI_WRITE_MASK` were defined twice →
   imported once.
2. `BMP280_STANDBY_500` was `0x03` (the 250 ms value) → corrected to `0x04`.

Not imported, deliberately:

- v3's `bmp280_calib_t` / `bmp280_settings_t` / `bmp280_uncomp_t` /
  `bmp280_data_t` structs — they clash with the feature driver's own structs
  and `bmp280_data_t` is `float`.
- v3's `bmp280_begin/measure/set_mode/set_settings/get_device` API — porting
  it is a separate job; it would need wrappers over the working driver.
- v3's `BMP280_SPI_BUS` hardcoded bus macro — the driver takes a bus argument.

Feature's hardware-tuned timing was kept unchanged:
`RESET_DELAY_MS 10`, `MEASURE_DELAY_MS 50`, `POLL_TIMEOUT_MS 100`,
`POLL_PERIOD_MS 1`. A forced conversion at temp ×2 / pressure ×16 takes
~43 ms, so do not shorten these without a scope.

### Merge mechanics (reproducible)

```bash
git checkout main
git merge --no-ff feature/lsm6ds0          # 3 conflicts, all in BMP280/baro
git checkout --theirs -- devices/bmp280/bmp280.c \
                         devices/bmp280/bmp280.h \
                         interfaces/barometer/barometer.c
#   then rewrite bmp280.h as the hybrid and delete the moved #defines from
#   bmp280.c — see above
make && make WITH_FREERTOS=1               # 65 312 B / 87 856 B RAM
git commit                                 # 2d06977
```

Both builds were run **after** the header rewrite, so the hybrid is known to
compile in bare-metal and FreeRTOS modes. Hardware re-test is still owed (that
is what the user does before pushing).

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
Both sensor SPI implementations also got a one-line fix on the feature branch:
`PeriphChipSelect` now uses `cfg->hw_cs` for `CSAAT`, so CS1–CS3 work (it
always used CS0 before).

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

### 6. Register-level I2C HAL (2026-11-18)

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

### 7. Barometer altitude without floating point

`barometer_publish()` fills `altitude_cm` from a 321-entry `int32_t` table
(30 000–110 000 Pa in 250 Pa steps) with linear interpolation. The barometric
formula `h = 44307.69396 · (1 − (P/101325)^0.190284)` cannot be evaluated here:
`powf()` returns 1.0 in this toolchain's nano-libm, and its 64-bit division
helper misbehaves on THEJAS32. Integer interpolation keeps every intermediate
under ~1.3 × 10⁶ and the worst-case error is about 6 cm.

### 8. Host 3D viewer (`sim/drone_viz`)

`sim/drone_viz.c` is a raylib program that parses the MPU6050 UART stream and
draws a rotating quadcopter. **The compiled x86-64 binary is committed on
purpose** — friends on x86 laptops can run it without a compiler. Do not
"clean it up" by untracking it; that decision was made explicitly.

### 9. The branch merge (2026-11-18)

`feature/lsm6ds0` was merged into `main` with `--no-ff` after the BMP280 hybrid
was written. The only `main`-only commit (`0d926c2`) had never built, so the
merge keeps its header knowledge and nothing else. Details, conflict table and
exact commands: **[[#The BMP280 Saga (why there are three drivers)]]** above.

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
9. **FreeRTOS hooks — one definition each, and `board.c` owns the stack-overflow
   hook.** `FreeRTOSConfig.h` enables `configUSE_IDLE_HOOK`,
   `configUSE_MALLOC_FAILED_HOOK` and `configCHECK_FOR_STACK_OVERFLOW 2`, and the
   kernel (`tasks.c` and friends) is **always** in `C_SOURCES` — even for the
   bare-metal build — so every image must resolve all four hooks exactly once.
   - `vApplicationStackOverflowHook` is defined **only** in
     `platform/thejas32/board/board.c`. That file is always compiled and is the
     platform layer (it already includes `FreeRTOS.h`/`task.h`), so it provides a
     single definition no matter which app is currently in `app/src/main.c`; a
     stack overflow is an OS-fatal "spin forever" trap, not app policy.
     **Never define it in `app/src/main.c` or `tests/*.c`** — that yields
     `multiple definition of vApplicationStackOverflowHook` at link time (this
     is what broke `make flash` when `tests/baro_imu.c` was copied into
     `app/src/main.c`).
   - The entry file (whichever app is swapped into `app/src/main.c`) must
     provide the other three: `vApplicationMallocFailedHook`,
     `vApplicationIdleHook`, `vApplicationTickHook`. Omitting one gives
     `undefined reference`. All current `tests/*.c` follow this split;
     `tests/mpu6050.c` had none and got them added 2026-12-08.
   - History: `7914b72` added the stack-overflow hook to `board.c` and deleted
     it from `main.c` in the same diff (merged into `main` via `2d06977`). The
     old `#ifdef WITH_FREERTOS` guard is gone — the stubs are unconditional now.
   When copying a test in, check its trailing hook block matches this split.
10. **`hal_pwm` is time-based.** `hal_pwm.h` +
    `platform/thejas32/pwm.c` mirror the verified `esc_write()` sequence
    from `tests/motors_sensors.c` 1:1: microsecond periods/pulses, atomic
    multi-channel `hal_pwm_write()`, disable → reload → enable per update.
    Only `pwm.c` may include the BSP `pwmc.h`/`config.h`. `app/src/main.c`
    already uses it; `tests/motors_sensors.c` still calls BSP `pwmc` directly
    and stays as the reference. **Hardware verification of the HAL path is
    still pending.**
11. **CMake is stale** (only BSP `i2c.c`, no `control/`/`interfaces/`/new HAL).
    Delete rather than maintain two build systems.
12. **Do not resurrect `0d926c2`'s BMP280.** Its header is worth keeping (it is
    now in `bmp280.h`), but `bmp280.c` from that commit has never compiled —
    `bool` without `<stdbool.h>`, a duplicated `bmp280_read_calibration`, and
    an undeclared `bmp280_device`. The hybrid in `2d06977` is the working one.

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
| `sim/drone_viz` | working | **committed x86-64 binary** of the viewer, so it runs without compiling |

Only `app/src/main.c` is compiled. To run another app, swap it in or add an
`APP=` selector to the Makefile (recommended).

---

## Repo State (2026-11-18, after the merge)

- `main` is at **`2d06977`**, a local merge commit (`--no-ff`) over
  `origin/main` (`0d926c2`). It is **not pushed**.
- `feature/lsm6ds0` still exists at `7914b72` and is fully contained in `main`
  (it can be deleted after the hardware test).
- Working tree clean. `git stash list` is empty. Local branch `merge-attempt`
  has been deleted; the reverted attempt survives only as unreachable objects
  until `gc` (see "Abandoned / rewritten history").
- `sim/drone_viz` + `sim/drone_viz.c` are **tracked on purpose**.
- `.gitignore` keeps `main`'s `drivers/` line (the only surviving non-BMP280
  change from `0d926c2`); it also still lists `build/` twice.
- Both builds verified after the merge: `make` = 65 312 B RAM,
  `make WITH_FREERTOS=1` = 87 856 B RAM.

### What `main`-only work contributed

`0d926c2` changed four files. After the merge:

| From `0d926c2` | Fate |
|---|---|
| `bmp280.h` register map / encodings | **kept**, imported into the hybrid header |
| `bmp280.c` rewrite | dropped (never compiled; float + burst design) |
| `barometer.c` | dropped (never published; referenced an undeclared device) |
| `.gitignore` `drivers/` | kept |

Everything else in the tree comes from `feature/lsm6ds0`.

### Remaining cleanup backlog

1. **Hardware re-test of the merge** — flash `main` and verify BMP280, LSM6DSO
   and the 4 ESCs. This is the gate before pushing.
2. **Delete `CMakeLists.txt`** — stale, only references the BSP `i2c.c`, and
   there is no `control/`, `interfaces/` or new HAL in it.
3. **`.gitignore` has `build/` twice** — harmless, tidy when convenient.
4. **`app/src/` backup files** (`main.aaaa`, `main.c.firstbaremetal`,
   `main.c.popped`, `main_full.c`, `bringup.bak2`, `main.sensors`, `main.bak`,
   …) and root `main.c.bak` — review and delete; their contents are preserved
   in `tests/` and in history.
5. **`APP=` selector** in the Makefile so `tests/` apps can be built without
   copying files over `app/src/main.c`.
6. **Port `i2c_freertos.c`** to the register-level implementation (it is still
   BSP-based).
7. **No CI / no host unit tests** for `fix16`, PID, mixer, attitude yet.

### When you are ready to push

```bash
git log --graph --oneline -8      # review the merge
make && make WITH_FREERTOS=1      # last local check
git push origin main              # publishes 2d06977
```

The remote is a fast-forward: `origin/main` is an ancestor of `main`.

---

## Next Steps

**P0 — first bench-verified flight loop**

1. Flash the merged `main` and verify BMP280 + LSM6DSO + 4x ESC — the gate
   before pushing.
2. Flash and verify the MPU6050 app over the HAL (`FOUND 0x68`, `WHO_AM_I 0x68`,
   `bad=0`).
3. One canonical flight app: IMU → attitude → PID → mixer → per-motor PWM at a
   fixed rate (≥ 500 Hz).
4. RC input (SBUS/CRSF/PPM) + arm/disarm state machine + failsafe.
5. Persist calibration offsets and PID gains (flash) instead of `#define`s.
6. Verify the PWM tick clock with a scope (1000 µs at boot).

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
