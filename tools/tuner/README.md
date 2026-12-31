# Lattice PID Tuner — ground station for the ARIES v3 drone

Live plots, parameter tuning, saved settings, events/errors and flight logs
with an automatic health check — over the drone's own Wi-Fi or a USB cable.

```
            ┌──────────── drone ────────────┐
 laptop ─Wi-Fi─  ESP32  ──I2C1───  ARIES v3 (flight controller)
 (app)  your hotspot │  lattice-drone.local
        (or the drone's own network "Lattice-Drone")
                logs every flight   └─ saves parameters in its own flash
 laptop ─USB cable──────────────── ARIES v3   (no ESP32 needed, max 100 Hz)
```

Protocol: `app/src/tune_link.h`. Controller tuning background:
`notes/wiki/PID Tuning Notes.md`.

---

## 1. One-time setup

### Laptop app
```
sh tools/tuner/install.sh
```
Adds **Lattice PID Tuner** to the app menu (and `lattice-tuner` in a
terminal). Needs Python 3 with PyQt6, pyqtgraph, numpy, pyserial — the
installer checks and installs them.

### Flight controller (ARIES)
```
make flash
```
The board resets itself into the loader; no button press needed.

### ESP32 (on the drone) — from any laptop with the Arduino IDE
1. **Your Wi-Fi:** copy `tools/tuner/lattice_esp32/wifi_secrets.example.h` to
   `wifi_secrets.h` in the same folder and put in the name and password of the
   Wi-Fi the laptop uses (e.g. your phone hotspot). It must be **2.4 GHz**.
   `wifi_secrets.h` is never committed, so the password stays on your laptop.
   (Skip this step and the ESP32 always makes its own network instead.)
2. Open `tools/tuner/lattice_esp32/lattice_esp32.ino`.
3. **Tools → Board → ESP32 Dev Module** (ESP32 core 2.0.x or 3.x).
4. **Tools → Partition Scheme → "No OTA (2MB APP/2MB SPIFFS)"** — gives the
   logs ~2 MB. (With another scheme the logger still runs but has less space.)
5. Upload. No extra libraries are needed.

Command line instead of the IDE (official 64-bit `arduino-cli`; the snap
version cannot install the ESP32 tools):
```
arduino-cli core install esp32:esp32@2.0.17 --additional-urls https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
arduino-cli compile -b esp32:esp32:esp32:PartitionScheme=no_ota tools/tuner/lattice_esp32
arduino-cli upload  -b esp32:esp32:esp32:PartitionScheme=no_ota -p /dev/ttyUSB0 tools/tuner/lattice_esp32
```
(Check which ttyUSB is the ESP32: it is the "CP2102" one, the ARIES is "CP2102N".)

Wiring (3.3 V logic, common ground):

| ARIES | ESP32 |
|---|---|
| SDA1 (I2C1) | GPIO21 |
| SCL1 (I2C1) | GPIO22 |
| GND | GND |
| — | 5 V from the drone's BEC into **VIN/5V** |

SDA and SCL each need **one pull-up resistor (2.2k–4.7k) to 3.3 V**, never to
5 V; the ESP32's internal ones are too weak for 400 kHz. Keep the wires short.
Flash **both** boards: older ESP32 firmware (before 1.3) only speaks UART.

*UART instead of I2C* (the GPS must then leave UART2): in
`platform/thejas32/board/ports.h` set `PORT_ESP_I2C PORT_NONE`,
`PORT_ESP_UART 2`, `PORT_GPS_UART PORT_NONE`; in `lattice_esp32.ino` set
`LINK_USE_I2C 0`; wire ARIES TX → GPIO16 and ARIES RX ← GPIO17.

Mount the ESP32's antenna away from the RC receiver's antennas.

---

## 2. Every session

1. **Transmitter ON first**, then power the drone (the board's self-test needs
   the receiver; without it the app shows **NOT SAFE: Receiver**).
2. **Hotspot ON, laptop on it, then power the drone.** At power-on the ESP32
   joins the Wi-Fi from `wifi_secrets.h` (your laptop keeps its internet).
   If that Wi-Fi is not there within 15 s it makes its own network
   **Lattice-Drone** (password **lattice123**) — then join that one instead
   (no internet while joined). To switch back, power-cycle the drone with the
   hotspot on.
3. Open **Lattice PID Tuner** → Link **"Wi-Fi: drone's ESP32"** → **Connect**.
   The app finds the ESP32 by itself (`lattice-drone.local`, else 192.168.4.1).
   *Without the ESP32:* plug the ARIES's USB cable and pick its `/dev/ttyUSB…`.

The badge shows **DISARMED** (green) / **ARMED** (red) / **ARMED ALT**
(purple, altitude hold engaged) / **NOT SAFE** (red, with the reason).
Tip: <http://lattice-drone.local> (or <http://192.168.4.1>
on the drone's own network) shows the drone's status in any browser. Phones
often cannot open `.local` names: the ESP32's address is also listed under the
hotspot's "connected devices".

---

## 3. The tabs

### Live & Tune
- **Plots**: setpoint vs gyro, P/I/D terms, motors for Roll/Pitch/Yaw. Pause to
  zoom. *Record CSV* saves the live data to `~/lattice_tuning/logs/`.
- **Parameters**: type a value (box turns amber) → **Enter** sends that one,
  **Ctrl+Enter** sends all. *On board* is what the drone really uses.
  While armed only P/I/D/IMAX/ANGLE_P can change, lowered freely, raised at
  most 2× per step. The altitude hold parameters (`ALT_POS_P`, `ALT_VEL_P`,
  `ALT_VEL_I`, `ALT_MAX_VS`, `ALT_MIN_THR`, `ALT_MAX_THR`) are disarmed-only.
- **Altitude hold** — flip AUX2 off → on in flight to engage. The throttle
  position at engage is the hold throttle; moving the throttle away from it
  commands a climb or descent (up to `ALT_MAX_VS`), and returning it holds the
  new target. AUX2 off or disarming releases the hold. A stale barometer
  aborts the hold and latches until AUX2 is cycled off.
- **Board memory**
  - **Save to board** — stores the values in the ARIES's own flash; they are
    loaded at every power-on. Disarmed only (the board pauses ~0.5 s).
  - **Load from board** — back to the saved values.
  - **Erase saved…** — firmware defaults from the next power-on.
  The line above the buttons tells you whether anything is saved.
- **Laptop profiles** — keep sets of values as files; *Export as C* gives
  `#define`s for `app/src/orchestrator.c`.
- **Level calibration…** — drone disarmed and still on a level surface.
  Same as the sticks: **throttle down + yaw full left + pitch full back, 2 s**.
  Then *Save to board* to keep the trim.

### Events
Everything the flight controller reports: arming, refused arming (and why),
receiver lost, IMU faults, barometer faults, altitude hold engage / disengage /
abort, loop overruns, motor saturation, parameter saves…
The board keeps its last 32 events, so the list fills in when you connect.
Errors also appear in the status bar; the tab shows **(!)** when something
serious happened.

### Flight logs
The ESP32 records **every power-on** of the drone as one log: heartbeats,
events and parameters always, and fast data (50 Hz) from **10 s before arming
until 3 s after disarming**. ~2 MB holds about 11 minutes of flight; when it
fills up the **oldest** log is deleted.

- **On the drone** — the logs on the ESP32. With *Download automatically* the
  app copies new and growing logs every 10 s while you are on the drone's
  Wi-Fi. *Delete from drone…* frees space (only logs already on the laptop).
- **On this laptop** — `~/lattice_tuning/flights/`. Double-click to open.
- **Viewer** — timeline of rate, PID terms, motors, attitude/throttle, with the
  events as markers. *Show* jumps to a single flight. Below:
  - **Health check** — automatic findings, worst first, each with what to do:
    a motor that works harder than the others (weak motor/prop/ESC), the
    centre of gravity being off, motors at their limit, oscillation (with its
    frequency), vibration noise, poor stick tracking, I-term at its limit,
    receiver losses, IMU faults, loop overruns.
  - **Events** — double-click one to jump to it.
  - **Parameters** — the values in use during that log.

---

## Mission Planner (view only)

Needs ESP32 firmware 1.3. Laptop on the same Wi-Fi, choose **UDP**, port
**14550**, Connect. If nothing is found (some hotspots block broadcast), use
**UDPCl** with the ESP32's address and port 14550. The Tuner app can run at the
same time.

- "Getting Params" does not finish, because the drone has no MAVLink
  parameters: press **Cancel**.
- Nothing you press there reaches the flight controller.
- Yaw comes from an uncalibrated compass: do not rely on it.

Not yet tested on the drone. Details: `notes/agents/NOTE_mavlink.md`.

---

## 4. ESP32 LED

| LED | Meaning |
|---|---|
| slow blink | no data from the ARIES — check wiring and power |
| solid | ARIES connected, logging |
| fast blink | recording a flight |
| double blink | log storage full |

---

## 5. Troubleshooting

| Problem | Fix |
|---|---|
| **NOT SAFE: Receiver** | Transmitter on and bound, then press RESET on the ARIES (or re-power). |
| "ESP32 was not found" | Drone powered? Laptop on the same Wi-Fi as the ESP32? Hotspot set to 2.4 GHz? Was the hotspot on **before** the drone powered up (else the ESP32 made "Lattice-Drone" — join that)? |
| "No answer yet" over Wi-Fi | The ESP32 answers but the ARIES does not: check ARIES power and the SDA1/SCL1 wires and pull-ups (`make flash TEST=esp32_link` tests them). |
| "No answer yet" over USB | Close Lattice GCS / picocom (one program per port); right `/dev/ttyUSB…`? |
| "Board firmware speaks protocol N" | Board and app are from different versions: `make flash` and update the app. |
| *Save to board* disabled | Only when connected, disarmed and not NOT SAFE. |
| Logs not downloading | *Download automatically* ticked? Drone reachable (green text in the Flight logs tab)? |
| Health check says "No flight" | That log has no armed period — open another one. |

---

## Files

| File | What |
|---|---|
| `lattice_tuner.py` | The app |
| `gs_panels.py` | Events and Flight logs tabs |
| `flight_health.py` | Automatic health checks on a log |
| `tune_proto.py` | Protocol, serial/UDP links, ESP32 web client, log reader |
| `tune_cli.py` | Command line: `list`, `get`, `set`, `reset`, `level`, `watch`, `export` |
| `lattice_esp32/` | ESP32 firmware: Wi-Fi network, live link, flight logger, web page |
| `esp32_passthrough/` | ESP32 bench sketch: USB ↔ UART2, no Wi-Fi |
| `install.sh` | Adds the app to the menu |

Log files (`.ltl`): a 32-byte header `LTLOG001` followed by the protocol's
frames, plus logger markers (type 0x40). The same format can be written by a
future SD-card logger on the ARIES itself.
