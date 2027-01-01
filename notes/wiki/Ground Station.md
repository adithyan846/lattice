---
tags: [ground-station, telemetry, esp32, logging, flash, protocol]
status: active
created: 2026-12-18
---

# Ground Station

> Live link, saved parameters, events and flight logs for the ARIES v3 drone.
> Back to [[_index]] · tuning itself in [[PID Tuning Notes]] · history in [[Developer Notes]].
> User guide: `tools/tuner/README.md`.

## Architecture

```mermaid
flowchart LR
  subgraph Drone
    ARIES[ARIES v3<br/>tune_link] -- I2C1 400 kHz --> ESP[ESP32<br/>Wi-Fi AP + logger]
    ARIES -- SPI3 --> FL[(AT25SF161<br/>params A/B)]
    ESP --> FS[(LittleFS<br/>.ltl logs)]
  end
  ESP -- "UDP 14561 live" --> APP[Lattice PID Tuner]
  ESP -- "HTTP /api logs" --> APP
  ARIES -- "USB UART0 115200" --> APP
```

- **tune_link** (`app/src/tune_link.c`, protocol v2 in `tune_link.h`) serves
  two ports at once: the ESP32 always gets heartbeats + events, UART0
  (USB) only while the app talks there. Replies go to the asking port; each
  port has its own sample rate (USB ≤ 100 Hz).
- **esp_link** (`app/src/esp_link.c`, packets in `esp_link.h`) carries those
  bytes to the ESP32 over the port set in `board/ports.h`. On I2C the ARIES is
  the master and the transfer runs in the loop's idle time
  (`platform/thejas32/i2c_async.c`). Packets have a CRC and are repeated until
  acknowledged, because the ESP32 hears nothing while it writes its flash.
- **ESP32** (`tools/tuner/lattice_esp32`, v1.3): at power-on joins the user's
  2.4 GHz Wi-Fi/phone hotspot from the uncommitted `wifi_secrets.h` (station
  mode, mDNS name `lattice-drone.local`), so the laptop keeps internet. If that
  network is absent for 15 s it falls back to its own AP `Lattice-Drone`
  (192.168.4.1). The app's `find_esp()` tries the name, then 192.168.4.1.
  Forwards frames to the app over UDP, keeps the ARIES port at 100 Hz and logs.
  Single-threaded: downloads are 32 KB chunks so logging never stalls. Partition
  "No OTA 2MB APP/2MB SPIFFS"; builds with the official arduino-cli + core 2.0.17.
- **Pitfall found on hardware (v1.0):** `loop()` cached `now = millis()` and
  compared it with timestamps set later in the same pass (`now - last_ms`
  wraps to ~4e9), so the app was dropped as "silent" on every packet. Elapsed
  times must use a fresh `millis()` when the timestamp can be newer than `now`.
  The host mock hid it because its clock did not move within one pass.
- **App** (`tools/tuner/lattice_tuner.py` + `gs_panels.py`): tabs Live & Tune,
  Events, Flight logs (download, viewer, health report from `flight_health.py`).

## Events

`app/src/events.h`: 32-entry ring, 14 bytes each (time, seq, severity, code,
aux, value); text lives in the app (`tune_proto.EVENT_TEXT`). Posted for boot,
self-test failure, state changes, arm refusals with reason, receiver lost /
back (critical if armed), IMU errors/failsafe/recovery, barometer failure,
ESC write failure, loop overrun (> 1500 µs tick or > 1000 µs late, ≤ 1/s),
takeoff/landed (I-term hold), motor saturation ≥ 200 ms, parameter
change/save/load/erase/reset, level calibration, link drops. `EVENTS_GET`
replays the ring to a port that connects late (the ESP32 does this at every
new session, so each log starts with the board's history).

## Parameters in flash

Proven layout of the boot flash (read back over the link, 2026-12-18):

| Address | Content |
|---|---|
| 0x000000–0x001FFF | bootloader |
| 0x040000 | xmodem upload header (size rounded to 128) |
| 0x040080– | firmware image, byte-for-byte = `build/firmware.bin` |
| **0x1FE000, 0x1FF000** | **parameter slots A/B** (the only writable sectors) |

The chip is on **SPI3** (the old `board.h` said SPI0). `hal_flash` refuses any
erase/program outside the window and has no chip erase. `param_store`: magic
`LTP1`, version, count, sequence, CRC-32, entries by **name** (new/renamed
parameters keep defaults, values clamped); writes the older slot, header last,
so a power cut keeps the previous save. Loaded at boot; save/load/erase only
disarmed (~0.5 s pause).

Open check: does `make flash` erase the parameter sectors? (Save, re-flash,
read back.)

## Receiver calibration

Lattice GCS → **Calibrate receiver...** (props off, transmitter on, arm switch
off). It asks for each stick in turn and so finds its channel (1–4), direction,
ends and centre, then saves them in the flash as `RC_*` parameters.

- `app/src/rc_cal.c` turns raw channels into 1000/1500/2000 = left/centre/right
  (back/forward, down/up). The flight loop, the self-test and the bars in the
  app all use those values. Uncalibrated = raw values, as before.
- `devices/ibus` stays raw, so the failsafe-frame detection is unchanged. The
  arm switch stays on channel 5.
- While measuring, the board ignores the sticks and refuses arming and the
  motor test; this ends 3 s after the app goes silent. Commands: `gcs_link.h`.
- It also works in NOT_SAFE: off-centre sticks fail the self-test, so they must
  be measurable then. Press RESET afterwards to run the self-test again.
- Saving writes **all** parameters, also PID values not saved yet.
- "Reset to defaults" and PID Tuner profiles leave the calibration alone.
  Erasing the saved values does not: after the next power-on it is gone.
- Values that do not fit together block arming (`EV_ARM_RC_CAL`).

No signal? The app says which: **nothing arrives** (power, wire, not bound),
**no transmitter** (receiver in failsafe) or **not i-BUS data** (output mode).
Calibration cannot fix those.

## Flight logs

One `.ltl` file per ARIES power-on: 32-byte header `LTLOG001` + protocol
frames + logger markers (type 0x40: session, flight start/end, oldest
deleted, storage full). Heartbeats/events/params always; samples at 50 Hz
from 10 s before arming to 3 s after disarming (~11 min of flight in ~2 MB).
Oldest logs are deleted when space runs low. A future SD card on the ARIES
can write the same format.

## Health checks (`flight_health.py`)

Run on each opened log, worst first, each with a cause and a fix: single
motor working harder (weak motor/prop/ESC) vs. a roll/pitch/yaw pattern
(CG offset, tilted motors), saturation, oscillation (peak in gyro − setpoint,
3–25 Hz), vibration (robust spread), stick tracking, I-term at its limit, and
the safety events. Tested on synthetic logs with known faults and on a clean
flight (no false alarms).

## Verification done

- Host: param store vs simulated NOR (power cut, corruption, window), two-port
  link harness, ESP32 sketch compiled with `-Wall -Wextra` against a mock and
  run through a 75 s flight scenario (log content, sessions, downloads,
  storage full), full app against a fake drone (UDP + HTTP).
- Hardware: flash ID/layout read-only, protocol v2 + events + NOT_SAFE on the
  board. Pending: a real parameter save/load (needs the receiver on) and the
  ESP32 on the drone.
