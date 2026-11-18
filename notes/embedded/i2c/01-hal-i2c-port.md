# HAL I2C Port — Register-Level Driver

**Date:** 2026-11-18
**Project:** Lattice Flight Controller (THEJAS32 / ARIES v3)
**Status:** Build-verified, hardware verification pending
**Related:** [[Developer Notes]] · [[01-sensor-architecture|Sensor Architecture]] · [[debugging-report|SPI HAL Debugging Report]]

---

## 1. Why this exists

The VEGA BSP I2C path was the last unreliable bus in the project:

- Address-NACK handling had to be patched, and the ACK bit is not valid when
  `TxC` sets — a bus scan reports every address as present unless it waits
  ~100 µs before reading `SR1`.
- The RX FIFO is only 16 bytes.
- The high-level BSP wrapper hid these details and could hang.

Meanwhile the MPU6050 bring-up app (originally `app/src/main.c`, v5 → v7, now
archived as `tests/mpu6050usinghal.c`) contained a
register-level sequence ported 1:1 from C-DAC's Arduino `Wire.cpp` that worked
on hardware with **`bad=0`** and correct scan results. That proven sequence was
promoted into the HAL:

- **Old:** `platform/thejas32/i2c_baremetal.c` (BSP wrapper) — deleted.
- **New:** `platform/thejas32/i2c.c` — register-level, no BSP dependency.
- **API:** `hal/include/hal_i2c.h` — signatures unchanged.
- **RTOS variant:** `platform/thejas32/i2c_freertos.c` is still BSP-based; the
  Makefile selects exactly one of the two, so there is no symbol collision.

---

## 2. Hardware background

Base address per controller:

```
I2C_BASE(n) = 0x10000800 + 0x100 * n      // n = 0 or 1
```

| Offset | Register | Purpose |
|---|---|---|
| `0x00` | `CR` | bit0 START, bit1 STOP, bits[6:2] read length |
| `0x01` | `SR0` | `0x80 RxC`, `0x40 RxFFE`, `0x20 RxFFF`, `0x10 TxC`, `0x08 TxFFE`, `0x04 TxFFF`, `0x02 STPS`, `0x01 STAS` |
| `0x02` | `SR1` | `0x01 NACK` |
| `0x04` | `TxFF` | transmit FIFO |
| `0x05` | `RxFF` | receive FIFO |
| `0x06/07` | `CHL/CHH` | clock divider low/high |
| `0x08/09` | `CHHL/CHHH` | clock divider high-count low/high |
| `0x0A` | `TxCLR` | flush transmit FIFO |

Clock setup (100 MHz peripheral clock):

```c
ch  = THEJAS32_I2C_CLK_HZ / (2 * freq_hz);   // CHL/CHH
chh = THEJAS32_I2C_CLK_HZ / (4 * freq_hz);   // CHHL/CHHH
```

`hal_i2c_init()` also flushes `TxCLR` first. Default frequency is 100 kHz,
maximum accepted is 400 kHz.

---

## 3. Transaction flow

The exact sequence from the working app is preserved. Every wait is bounded by
`TIMEOUT_LOOPS = 300000`.

### Write

```text
begin_tx:
  TxCLR = 0xFF
  wait (TXFFE | TXC)
  CR = 0x01 (START)
  wait STAS

end_tx:
  wait TXFFF clear
  TxFF = (addr << 1)          // SLA+W
  wait TXC
  if NACK -> hardware STOP, return -ENXIO
  for each byte:
      TxFF = byte
      wait TXC
      if NACK -> return -EIO
  CR = 0x02 (STOP)
  wait STPS
```

Writes are byte-paced, so any length works (limited to 255 by the API
implementation). `hal_i2c_write(bus, addr, NULL, 0)` is the **probe** path:

```text
begin_tx
TxFF = (addr << 1)
wait TXC
delay_us(100)               // ACK bit sampling — probe only
if NACK -> -ENXIO
STOP
```

### Read / write-then-read

```text
request_from:
  drain stale RX bytes
  CR = (n << 2) | 0x01      // START + read length
  TxFF = (addr << 1) | 1     // SLA+R
  wait TXC (NACK -> -ENXIO)
  wait RXC
  read n bytes, waiting RxFFE before each
  wait auto-STOP (STPS)
  CR = 0x02 (STOP)           // as Wire.cpp does
  wait STPS
```

`hal_i2c_write_read()` performs `begin_tx + end_tx(write_data) +
request_from(read_data)`. **The write phase sends a real STOP**, exactly like
the verified `mpu_read()`; it is not a repeated-start transfer. Do not "fix"
this without hardware evidence.

### Error mapping

| Condition | Return |
|---|---|
| success | `0` |
| bus/status wait timeout | `-ETIMEDOUT` |
| address NACK | `-ENXIO` |
| data byte NACK | `-EIO` |
| read length > 16 | `-ENOTSUP` (before touching the bus) |
| bad bus / not initialised | `-ENODEV` |
| null buffer, invalid length | `-EINVAL` |

---

## 4. Limits and rules

1. **Reads are capped at 16 bytes** — hardware RX FIFO size.
   - Longer requests return `-ENOTSUP` *before any bus activity*.
   - A one-time warning is printed:
     `I2C: read of %u bytes from 0x%02X reg 0x%02X rejected (max 16)`.
   - No auto-chunking in the bus layer by design. Split in the driver only when
     the data is static or auto-incrementing in a way that does not need to come
     from one sample.
2. **Reads that must stay single transactions** (all ≤ 16):
   - MPU6050 accel+temp+gyro: `0x3B`, 14 bytes.
   - LSM6DSO gyro+accel (SPI, for reference): `0x22`, 12 bytes.
   - BMP280 pressure+temp (SPI): `0xF7`, 6 bytes.
3. **Probe delay is probe-only.** `EXTRA_ACK_DELAY_US = 0` for the data path is
   intentional and hardware-verified; only zero-length writes wait 100 µs.
4. **No BSP calls** in `i2c.c` — only `hal_i2c.h`, `hal_errno.h`, and `printf`.
5. **One implementation per build** — never compile `i2c.c` and
   `i2c_freertos.c` together.

---

## 5. How it was achieved (timeline)

| Step | What happened |
|---|---|
| 1 | MPU6050 bring-up directly in `app/src/main.c` (Wire.cpp port, v5) |
| 2 | Added bounded waits, per-step SR0/SR1 diagnostics, RX FIFO drain (v6/v7) |
| 3 | Verified on hardware: scan finds `0x68`, `WHO_AM_I = 0x68`, stream `bad=0` |
| 4 | Moved `begin_tx` / `end_tx` / `request_from` / probe into `platform/thejas32/i2c.c` unchanged |
| 5 | Added per-bus state, clock setup per `freq_hz`, errno mapping |
| 6 | Extended `hal_i2c.h` with `HAL_I2C_BUS_COUNT` and probe semantics |
| 7 | Rewired the MPU6050 app to call only `hal_i2c_*` (register code removed) |
| 8 | Build-verified both modes; no warnings from changed files |
| 9 | **Pending:** flash `tests/mpu6050usinghal.c` and compare output with the v7 baseline |

The old `i2c_baremetal.c` was deleted. `tests/mpu6050.c` (v5) is the rollback
copy of the pre-HAL app until step 9 passes.

---

## 6. Hardware verification checklist

```bash
cd lattice
# app/src/main.c is now the HAL sensor/ESC bring-up. To verify the I2C HAL,
# swap in tests/mpu6050usinghal.c (keep a copy of main.c first), then:
make                 # bare-metal
make flash
make monitor         # picocom @ 115200
```

Expected output:

```text
==== MPU6050 v8 (HAL I2C) I2C0 @ 100000 Hz ====
1. HAL I2C initialised
2. Scan 0x08..0x77:
   FOUND 0x68
   1 device(s)
3. WHO_AM_I = 0x68 (genuine MPU6050)
4. Init:
   PWR_MGMT_1   wrote 0x01 read 0x01  OK
   ...
5. Calibration:
   attempt 1: keep the board flat and still (~4 s)...
   ...
6. Calibrated data (accel mg | gyro 0.1 dps | temp C):
   ...
   ... | ok=N bad=0
```

Failure hints:

| Symptom | Check |
|---|---|
| `0 device(s)` | Wiring/pull-ups; probe delay; try the other bus |
| Every address `FOUND` | Probe ACK delay too short — do not "fix" by removing it |
| `HALTED` after init | Power-cycle the MPU (USB unplug 5 s), rerun |
| `bad` counter rising | Bus fault; inspect the first failed step printed |
| `hal_i2c_init FAILED` | Frequency > 400 kHz or invalid bus |
| Build: undefined `hal_i2c_*` | `i2c.c` not selected in the Makefile, or both I2C files compiled |

---

## 7. Files

| File | Role |
|---|---|
| `hal/include/hal_i2c.h` | API + `HAL_I2C_BUS_COUNT` |
| `hal/include/hal_errno.h` | added `ENXIO` |
| `platform/thejas32/i2c.c` | register-level implementation (bare-metal) |
| `platform/thejas32/i2c_freertos.c` | RTOS variant — still BSP-based, port pending |
| `tests/mpu6050usinghal.c` | MPU6050 bring-up using the HAL (flash this to verify step 9) |
| `platform/thejas32/board/board.c` | calls `hal_i2c_init()` for the IMU bus |
| `Makefile` | selects `i2c.c` (bare-metal) or `i2c_freertos.c` (FreeRTOS) |

---

## 8. Follow-ups

- Flash and mark this note **Verified** once the expected output is seen.
- Port `i2c_freertos.c` to the same register-level logic (mutex + bounded waits).
- Build a real `devices/mpu6050/` driver on top of `hal_i2c_*` using
  `devices/mpu6050/mpu6050.h`; fold the calibration helpers into it.
- Revisit the 255-byte write cap only if a device needs longer transfers.
- Keep the 16-byte read rule unless the controller's FIFO handling is re-proven.
