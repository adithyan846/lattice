# _index.md

---
tags: [index, architecture, makefile, hal]
status: active
created: 2026-11-01
updated: 2026-12-18
---

# Lattice Flight Controller — Developer Knowledge Base

> Flight Controller on THEJAS32 (ARIES) RISC-V using FreeRTOS
> Platform: CDAC VEGA Mi-V soft processor

## Table of Contents

- [[Developer Notes]] — **current status, full project history, the BMP280 merge story, workflow, what works/broken**
- [[PID Tuning Notes]] — controller defaults and why, filters for 10" props, I-term hold, level trim, tuning procedure, PID Tuner app
- [[Ground Station]] — ESP32 Wi-Fi + flight logger, events, parameters saved in the board's flash (proven flash layout), app tabs, health checks
- [[01-hal-i2c-port|HAL I2C Port]] — register-level I2C driver
- [[Architecture Details]]
- [[Makefile Evolution]]
- [[Flash Workflow]]
- [[API Reference]]
- [[LED Blinking]]
- [[Makefile Audit + Proposed HAL-OS Architecture]]
- [[01-sensor-architecture|Sensor Architecture]]
- [[debugging-report|SPI HAL Debugging Report]]

## Project Structure

```
lattice/
├── freertos-thejas32/          # Git submodule (FreeRTOS + VEGA BSP)
├── app/src/                    # Active app(s) — Makefile builds main.c
├── hal/include/                # Portable HAL API (spi, i2c, gpio, uart, pwm, timer)
├── platform/thejas32/          # HAL implementations + board/
├── devices/                    # bmp280/, lsm6dso/, mpu6050/
├── interfaces/                 # imu/, barometer/ — stable data APIs
├── control/                    # fix16, PID, attitude, filter, mixer
├── core/, utils/               # helpers
├── tests/                      # archived working bench apps
├── sim/                        # host 3D attitude viewer
├── notes/                      # this vault
├── Makefile                    # only maintained build
└── README.md
```

## Quick Start

1. **Initialize submodules**: `git submodule update --init --recursive`
2. **Build**: `make` (bare-metal) or `make WITH_FREERTOS=1`
3. **Flash**: `make flash`
4. **Monitor**: `make monitor` (picocom @ 115200)
5. **Size**: `make size`

## Navigation

Use [[Double Bracket Links]] to navigate between notes. The Obsidian Graph View will show connections between:

- [[Developer Notes]] → [[01-hal-i2c-port|HAL I2C Port]] → [[Architecture Details]] → [[Makefile Evolution]] → [[Flash Workflow]] → [[API Reference]] → [[LED Blinking]] → [[Makefile Audit + Proposed HAL-OS Architecture]] → [[01-sensor-architecture|Sensor Architecture]]

All notes link back to [[_index.md]].
