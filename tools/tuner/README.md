# Lattice PID Tuner

Live rate-loop plots and PID parameter editing for the ARIES v3 flight
controller.  Two ways to connect, same app:

```
ARIES USB (UART0, 115200)  ───────────────────────────────── laptop   (no extra hardware, ≤100 Hz)
ARIES UART2 (250000 8N1) ── ESP32 Serial2 (GPIO16/17) ── Wi-Fi ── laptop   (wireless, ≤250 Hz)
```

The USB link shares UART0 with the console and the text GCS link: the board
stays silent there until the app connects, then pauses its GCS text lines.
Only one program can open the port at a time, so close Lattice GCS first.

Firmware side: `app/src/tune_link.h` (protocol) and `app/src/params.c` (parameters).
Controller defaults, the reasons for them and the tuning procedure:
`notes/wiki/PID Tuning Notes.md`.

## Files

| File | What |
|---|---|
| `lattice_tuner.py` | The app (PyQt6 + pyqtgraph) |
| `tune_proto.py` | Protocol encode/decode, serial and UDP transports |
| `tune_cli.py` | Command-line bench test: `list`, `get`, `set`, `reset`, `watch`, `export` |
| `esp32_wifi_bridge/` | ESP32 sketch: UART2 ↔ Wi-Fi (UDP) bridge |
| `esp32_passthrough/` | ESP32 sketch: USB ↔ UART2 pass-through, for bench tests without Wi-Fi |
| `install.sh` | Adds "Lattice PID Tuner" to the app menu |

## Run

```
pip3 install --user PyQt6 pyqtgraph numpy pyserial     # once
python3 tools/tuner/lattice_tuner.py
```

Pick the link and press Connect:
- the ARIES's USB port (usually `/dev/ttyUSB0`) - nothing else needed, or
- *Wi-Fi (ESP32 bridge)*, or the ESP32's USB port in pass-through mode.

The serial speed (115200 for the ARIES, 250000 for the ESP32) is detected.

## Using it

- **Plots**: setpoint vs gyro, P/I/D terms and output, motors, for the
  selected axis. Pause to zoom; Record CSV saves to `~/lattice_tuning/logs/`.
- **Parameters**: type a value (the box turns amber), then Enter sends that
  one, Ctrl+Enter or *Send changes* sends all. The *On board* column is what
  the board actually uses. The mouse wheel never changes a value.
- **While armed**: only P, I, D, IMAX and ANGLE_P can change (others are
  greyed). Values may be lowered freely, raised by at most 2x per change.
- **Board RAM only**: values are lost at power-off. *Save profile* keeps them
  on the laptop; with *Send profile on connect* they are sent back every time
  the board connects or restarts. *Export as C* gives `#define` lines for
  `app/src/orchestrator.c` to build them into the firmware.

## Reading the plots (rate loop)

| You see | Try |
|---|---|
| Gyro lags well behind the setpoint | raise P |
| Gyro overshoots and rings after a step | lower P or raise D |
| Fast buzz / hot motors, D trace noisy | lower D or D filter (DLPF) |
| Slow drift, gyro never quite reaches setpoint | raise I |
| Slow wobble after a move (bounce-back) | lower I |

Status bar: *tick max* must stay well under 2000 µs; *lost* / *board drops*
rising means the link is too slow for the chosen stream rate - pick a lower one.
