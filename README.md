# Lattice

**Bare-metal flight controller firmware for the CDAC VEGA ARIES v3 (THEJAS32, RISC-V), with a Wi-Fi ground station and PID tuning tools.**

Lattice flies an F450 quadcopter from an ARIES v3 board: a fixed-rate 500 Hz control loop in fixed-point arithmetic, a pre-flight self test, parameters stored in the board's own flash, and an ESP32 that streams live telemetry and flight logs to a laptop over Wi-Fi.

> **Status: v1 prototype.** Hover-tested on an F450 (December 2026). Not yet flight-proven beyond short, low hovers. See [Known issues](#known-issues) before flying.

---

## Contents

- [Features](#features)
- [Hardware](#hardware)
- [System overview](#system-overview)
- [Getting started](#getting-started)
- [Ground station and PID tuning](#ground-station-and-pid-tuning)
- [Testing](#testing)
- [Repository layout](#repository-layout)
- [Documentation](#documentation)
- [Known issues](#known-issues)
- [Safety](#safety)
- [License](#license)

## Features

**Flight firmware (ARIES v3)**
- 500 Hz cascaded control: angle loop → rate PID per axis, Quad-X mixer, 250 Hz ESC output
- Fixed-point maths throughout (Q16.16, Q4.28 gains); no floating point in the loop
- I-term hold until takeoff throttle, gyro and D-term low-pass filters, level trim and level calibration
- Barometer altitude hold (AUX2 off → on): alpha-beta altitude / climb-rate estimator feeding an altitude P → climb-rate PI → throttle controller; aborts if barometer samples go stale
- Pre-flight self test on every power-up: ESC outputs, IMU, barometer, receiver, stick check, optional motor test
- Arming only by an off → on switch flip, disarmed, throttle at zero, tilt under 25°, gyro calibrated, and roll/pitch estimate within 3° of an accelerometer reading near 1 g
- ESC hang guard: if the firmware stops writing, the PWM pulses end within ~200 ms and the ESCs stop the motors. The motors then stay off: the drone disarms, and only the arm switch moved off and then on again, with throttle at zero and the other arming checks passing, starts them again ("motor guard" event)
- FlySky iBUS receiver with failsafe-frame detection (lost signal never reads as throttle up or armed)
- Parameters saved in the last 8 KB of the boot flash: two copies, CRC-32, power-cut safe, writes outside that area refused by the driver
- Event log (arming, failsafes, overruns, saturation, self-test results) streamed live and kept for replay

**Ground station**
- ESP32 bridge on I2C1 (or a UART): joins your Wi-Fi (or makes its own), logs every flight to its flash, serves logs over HTTP
- **Lattice PID Tuner** (PyQt6): live graphs, parameter editing, save to board, event console with the start-up checks from power-on, flight-log viewer and an automatic flight-health report
- Works over Wi-Fi (ESP32) or directly over the ARIES USB cable
- **Mission Planner** (view only, MAVLink v2 over UDP 14550): attitude, sensor status and event messages; not yet tested on the board

## Hardware

| Part | Used | Connection |
|---|---|---|
| Flight controller | CDAC VEGA ARIES v3 (THEJAS32, RV32IM, 100 MHz) | — |
| IMU | LSM6DSO (MPU6050 also supported) | LSM6DSO on SPI1 (J7), MPU6050 on I2C0 |
| Barometer | BMP280 | SPI2 (J4) |
| Receiver | FlySky FS-iA6B, iBUS | UART1 RX |
| ESCs | 4 × PWM ESC (BLHeli / AM32) | PWM0–PWM3 |
| GPS | u-blox SAM-M10Q | UART2 |
| Compass | IST8310 / QMC5883L / HMC5883L / LIS3MDL on the GPS module | I2C0 |
| Telemetry bridge | ESP32 DevKit (WROOM) | I2C1 (SDA1/SCL1) ↔ GPIO21/22, 400 kHz, pull-ups to 3.3 V |
| Frame | F450, 3S, 10" props, 3110 900 KV motors | — |

**Other wiring?** Which device is on which UART, I2C or SPI port is set in one file, [`platform/thejas32/board/ports.h`](platform/thejas32/board/ports.h); two devices on one port stop the build with a clear message. Then `make clean && make`.

**Motor order (Betaflight Quad-X):**

| Output | Position | Spin |
|---|---|---|
| M1 / PWM0 | rear-right | CW |
| M2 / PWM1 | front-right | CCW |
| M3 / PWM2 | rear-left | CCW |
| M4 / PWM3 | front-left | CW |

## System overview

```
 FlySky TX ──radio──▶ FS-iA6B ──iBUS──▶ ┌──────────────────────────┐ ──PWM──▶ 4 × ESC ─▶ motors
                                         │   ARIES v3 (THEJAS32)    │
         LSM6DSO IMU / BMP280 ───SPI───▶ │  self test → 500 Hz loop │
                                         │  params in boot flash    │
                                         └───┬──────────────────┬───┘
                                        USB (UART0)         I2C1 400 kHz   
                                             │                  │
                                             │               ESP32 ── logs to flash
                                             │                  │
                                             └──── laptop ◀─Wi-Fi (UDP + HTTP)
                                                   Lattice PID Tuner
```

The firmware is a single superloop (no RTOS in the flight path). Drivers sit behind a small portable HAL (`hal/include`), implemented for THEJAS32 in `platform/thejas32`.

## Getting started

### Requirements

- **VEGA RISC-V toolchain** (`riscv32-vega-elf-gcc`), default `~/vega-tools` — override with `VEGA_TOOLS=/path`
- **VEGA flasher** (`flasher.bat`, `reset`, `xmodemflasher`), default `~/vega-flasher`
- Serial access: `sudo usermod -aG dialout $USER`, then log in again
- `picocom` for `make monitor`
- Optional: `tools/udev/99-aries-cp210x-gpio.rules` lets `make flash` reset the board without `sudo`

### Build and flash

```sh
git clone --recurse-submodules https://github.com/adithyan846/lattice.git
cd lattice
make            # build the flight firmware  -> build/firmware.bin
make flash      # reset the ARIES into its loader and upload
make monitor    # serial console, 115200 (Ctrl-A Ctrl-Q quits)
```

`make flash` keeps the parameters saved on the board. `make help` lists every target; `make info` shows the resolved toolchain, serial port and flasher.

| Variable | Default | Purpose |
|---|---|---|
| `VEGA_TOOLS` | `~/vega-tools` | toolchain location |
| `SERIAL_PORT` | auto-detected ARIES, else `/dev/ttyUSB0` | board serial port |
| `FLASH_TOOL` | `~/vega-flasher/flasher.bat` | flasher script |
| `OPT` | `-Og -g` | optimisation flags |
| `TEST` | — | build a hardware test instead of the firmware (see [Testing](#testing)) |

### First power-up

1. Transmitter **on**, throttle **down**, arm switch **off**.
2. Power the drone and keep it level and still: the self test runs for ~10–40 s.
3. Move the sticks when the stick check asks. The board then reaches **DISARMED** (or **NOT SAFE** with the reason).
4. Arm with the arm switch (AUX1). Raise the throttle briskly through takeoff.
5. In flight, flip **AUX2 off → on** to engage altitude hold. Move the throttle
   away from the engage position to change the target altitude (up to 100 cm/s),
   and return it there to stop climbing or descending. Flip AUX2 off (or disarm)
   to release. A stale barometer aborts the hold and requires cycling AUX2 off
   before it can be engaged again.

## Ground station and PID tuning

```sh
sh tools/tuner/install.sh       # adds "Lattice PID Tuner" to the app menu
```

The ESP32 firmware is in `tools/tuner/lattice_esp32`. Copy `wifi_secrets.example.h` to `wifi_secrets.h` (git-ignored) with your 2.4 GHz network, then build and upload with the Arduino IDE or arduino-cli (board *ESP32 Dev Module*, partition scheme *No OTA (2MB APP/2MB SPIFFS)*). `make esp32-build` runs a compile check.

The ESP32 is reachable as `lattice-drone.local`; if it cannot join your network within 15 s it creates **Lattice-Drone** at `192.168.4.1`.

Full setup, every-session steps and troubleshooting: **[tools/tuner/README.md](tools/tuner/README.md)**.

## Testing

| Command | What it runs | Needs |
|---|---|---|
| `make test-host` | Unit tests of the firmware modules (events, params, param store, tune_link protocol, PID, iBUS, ESC) against fake hardware with ASan/UBSan, plus the Python tests of the ground station | laptop only |
| `make list-tests` | Lists the hardware test programs in `tests/` | — |
| `make flash TEST=<name>` | Builds and flashes one hardware test instead of the firmware; read it with `make monitor` | ARIES |
| `make esp32-build` | Compile check of the ESP32 firmware | arduino-cli + esp32 core 2.0.x |

Hardware tests exercise one part at a time — for example `flash_params` (boot flash and write window), `esp32_link` (ESP32 link quality), `ibus_rc` (receiver and failsafe), `esc_hang_guard` (**props off**). Run `make flash` afterwards to put the flight firmware back. Details: **[tests/README.md](tests/README.md)**.

## Repository layout

```
app/src/            flight application: main, orchestrator (control loop), preflight,
                    params, param_store, events, tune_link (tuner protocol), gcs_link
control/            fixed-point maths, PID, filters, attitude estimate, angle loop, mixer
devices/            drivers: lsm6dso, mpu6050, bmp280, ibus, esc
interfaces/         sensor-agnostic IMU and barometer interfaces
hal/include/        portable HAL headers (gpio, uart, spi, i2c, pwm, timer, flash)
platform/thejas32/  HAL implementation, board pin map, linker script
tests/              hardware test programs (one part each) and tests/host unit tests
tools/tuner/        PID Tuner app, protocol library, flight-health report, ESP32 firmware
tools/gcs_app/      earlier serial GCS app
third_party/        official MAVLink v2 headers (only the messages we send)
sim/                laptop SITL experiments
notes/              design notes and wiki
freertos-thejas32/  VEGA BSP and FreeRTOS port (git submodule)
```

## Documentation

| Topic | Where |
|---|---|
| Ground station, protocol, ESP32 | [notes/wiki/Ground Station.md](notes/wiki/Ground%20Station.md) |
| Tuning history and decisions | [notes/wiki/PID Tuning Notes.md](notes/wiki/PID%20Tuning%20Notes.md) |
| Developer notes and project history | [notes/wiki/Developer Notes.md](notes/wiki/Developer%20Notes.md) |
| Flashing workflow | [notes/wiki/Flash Workflow.md](notes/wiki/Flash%20Workflow.md) |
| HAL and SPI design | [notes/embedded/](notes/embedded/) |

## Known issues

Tracked on GitHub: <https://github.com/adithyan846/lattice/issues>. The main ones for v1:

- Receiver loss in flight now starts a level, controlled descent instead of a fall. This is **tested in the simulator only, not yet flown**; if the barometer fails in flight the landing is hard: about 6 m/s from 5 m ([#5](https://github.com/adithyan846/lattice/issues/5))
- The drone **refuses to arm without a working barometer**. The app and the console say why; the transmitter shows nothing. To allow it anyway: `make clean && make EXTRA_CFLAGS=-DORCH_ARM_NEEDS_BARO=0`
- Flight logs can have 2–3 s gaps; the ESP32's log storage fills up ([#2](https://github.com/adithyan846/lattice/issues/2), [#3](https://github.com/adithyan846/lattice/issues/3))
- No authentication on the Wi-Fi tuning commands ([#6](https://github.com/adithyan846/lattice/issues/6))
- The barometer is read but not used for control (no altitude hold)
- **A hung IMU read stops the flight loop, and the drone falls.** If the SPI hardware fails, one read waits at least 0.65 s (calculated, never seen on the board). The ESC hang guard ends the motor pulses at most 0.2 s after the last motor write, and the motors stay off until the pilot arms again. An unplugged IMU does not cause this. Host test: `tests/host/test_motor_stop.c`; not tested on the board

## Safety

This is experimental flight software.

- Remove the propellers for any bench work, motor test or firmware change.
- Fly in an open area, away from people, with the arm switch under your thumb.
- **The arm switch is the kill switch.** Switching the transmitter off in flight does not stop the motors: the drone descends by itself.
- Keep the throttle near hover if the drone drifts; do not cut it while tilted in the air.
- Altitude hold is barometer-only: it holds relative barometric altitude, can drift with air pressure, temperature or airflow, and aborts if samples go stale. Test it at a safe height with a clear area below.
- Change parameters only while disarmed unless you know the in-flight limits (see the PID Tuner README).

## License

Lattice is released under the [MIT License](LICENSE).

Third-party code keeps its own license: the MAVLink headers (MIT, `third_party/mavlink/COPYING`), FreeRTOS (MIT, `freertos-thejas32/FreeRTOS_Source/LICENSE.md`) and the CDAC VEGA SDK (its own terms, in the submodule).
