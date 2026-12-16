# ESP32 ↔ VEGA THEJAS32 (AERIS V3) UART Test

Standalone communication test, separate from the flight controller
application. Nothing in `app/`, `control/`, `platform/`, `hal/` or the
existing Makefile is changed.

Two small firmwares are provided:

- **VEGA (`uart_test/vega/`)**: initializes UART2, receives newline-terminated
  commands, replies `AERIS_V3_READY` to `PING`, and keeps running for repeated
  tests.
- **ESP32 (`uart_test/esp32/uart_bridge/uart_bridge.ino`)**: starts a Wi-Fi AP,
  runs a TCP server on port 5000, periodically sends `PING` to the VEGA, and
  forwards sent commands plus received VEGA lines to a TCP client.

```
Linux terminal  --Wi-Fi TCP :5000-->  ESP32  --UART2 3.3V TTL-->  VEGA THEJAS32
   (nc client)                         bridge  <------------------  UART2 test
```

## Files

```
uart_test/
├── README.md
├── vega/
│   ├── Makefile
│   ├── vega_uart2_test.c/.h     # UART2 init, receive loop, PING reply
│   ├── uart_line.c/.h           # line framing / command matching
│   ├── trap_stubs.c             # standalone startup trap stubs
│   └── tests/test_uart_line.c   # host-side framing tests
└── esp32/
    ├── tests/test_line_framer.c
    └── uart_bridge/
        ├── uart_bridge.ino      # Arduino sketch (Wi-Fi AP + TCP + UART)
        └── line_framer.h        # fragmented/CRLF/overflow line handling
```

## Wiring

Use **3.3 V TTL** signals. Both boards use 3.3 V IO. Do **not** connect 5 V to
any VEGA pin and do not connect the UART lines to RS-232 levels.

| ESP32 pin (classic default) | Connect to | VEGA AERIS V3 pin |
|---|---|---|
| `TXD` = GPIO17 | → | `UART2_RX` = J5 pin 1 |
| `RXD` = GPIO16 | ← | `UART2_TX` = J5 pin 2 |
| `GND` | ↔ | `GND` (any board ground / verify silkscreen) |

TX and RX are **crossed**: ESP32 TX goes to VEGA RX2, ESP32 RX comes from VEGA
TX2. Both boards must be powered and must share a common ground. Verify pin
labels on your board silkscreen; the J5 pin numbers above are the ARIES V3
UART2 header pins. If your wiring already uses different ESP32 GPIOs, change
the constants in the sketch instead of rewiring.

> Never connect a 5 V USB-UART adapter or 5 V logic to the VEGA UART2 pins.
> Use only 3.3 V-compatible UART signals and a shared ground.

## Configuration

### ESP32

Edit the configuration block at the top of
`uart_test/esp32/uart_bridge/uart_bridge.ino`:

```cpp
static const unsigned long VEGA_UART_BAUD = 115200UL;
static const int VEGA_UART_RX_PIN = 16;  // ESP32 RX <- VEGA TX2 (J5 pin 2)
static const int VEGA_UART_TX_PIN = 17;  // ESP32 TX -> VEGA RX2 (J5 pin 1)
static const char *WIFI_AP_SSID = "AERIS_PID";
static const char *WIFI_AP_PASSWORD = "12345678";
static const uint16_t TCP_PORT = 5000;
static const unsigned long PING_INTERVAL_MS = 2000UL;
```

**Board pin caveat:** GPIO16/17 are the defaults for a classic ESP32 (ESP32
DevKit / WROOM/WROVER). Other variants (ESP32-S3, ESP32-C3, etc.) have
different usable GPIOs and may not route the same UART controller to pins
16/17. Check your board's pinout and set `VEGA_UART_RX_PIN` /
`VEGA_UART_TX_PIN` to the GPIOs actually wired to the VEGA. Use 3.3 V logic
pins only.

### VEGA

The VEGA UART2 pins are fixed by the board: `RX2 = J5 pin 1`,
`TX2 = J5 pin 2`. Baud and the UART peripheral clock are build-configurable:

```bash
cd uart_test/vega
make VEGA_UART2_BAUD=115200 VEGA_UART2_CLOCK_HZ=100000000
```

Defaults in `vega_uart2_test.h` are:

- `VEGA_UART2_BAUD = 115200`
- `VEGA_UART2_CLOCK_HZ = 100000000` (100 MHz)

The 100 MHz UART clock value comes from THEJAS32 documentation / the Zephyr
ARIES V3 port and is also the BSP `SYSTEM_FREQUENCY`. It is **not yet
bench-validated for UART2**. If communication is garbled, verify the actual
UART2 input clock for your board/bootloader and rebuild VEGA with the matching
`VEGA_UART2_CLOCK_HZ` (or change the baud). The ESP32 baud must always match
the VEGA baud.

UART2 is initialized with the existing BSP call
`uart_set_baud_rate(UART_2, baud, clock_hz)`. UART0 is **not reinitialized**;
the bootloader's existing 115200 UART0 console remains available. The test
firmware writes a one-time startup banner on UART0.

## Protocol

- Commands are ASCII lines terminated by `\n`; an optional `\r` before `\n` is
  accepted.
- Exact command `PING` (case-sensitive) → VEGA replies `AERIS_V3_READY\n`.
- Other commands are ignored. Overlong lines are discarded until the next
  newline.
- Incomplete UART bytes are buffered on both sides until newline; multiple
  lines arriving together are handled one at a time.
- Only one TCP client is active at a time. Connecting a new `nc` client cleanly
  replaces the previous one.

## Build and flash VEGA

Requirements: the existing VEGA RISC-V toolchain (`riscv32-vega-elf-gcc`,
resolved from `~/vega-tools/bin`, the Arduino VEGA package, or a path you
provide) and the ARIES xmodem flasher for flashing.

```bash
cd uart_test/vega

# Host-side parser unit tests (no hardware needed)
make test

# Build standalone test firmware
make

# If the toolchain is elsewhere:
# make TOOLCHAIN_BIN=/path/to/riscv32-vega-elf/bin

# Flash the test firmware (replaces whatever firmware is currently on VEGA)
make flash SERIAL_PORT=/dev/ttyUSB0
# If the flasher is elsewhere:
# make flash SERIAL_PORT=/dev/ttyUSB0 FLASH_TOOL=/path/to/flasher.bat
```

Artifacts:

- `uart_test/vega/build/vega_uart2_test.elf`
- `uart_test/vega/build/vega_uart2_test.bin`
- `uart_test/vega/build/vega_uart2_test.hex`

If flashing fails with permission denied, add your user to `dialout`
(`sudo usermod -aG dialout "$USER"`, then log out/in) or adjust permissions on
the serial device. If GCC reports a missing `libisl.so.22`, point
`TOOLCHAIN_LIB` at a directory containing it:

```bash
make TOOLCHAIN_LIB=/opt/isl-0.22/install/lib
```

Optional UART0 startup check after flashing (115200 8N1, no flow control):

```bash
picocom --baud 115200 --flow n /dev/ttyUSB0
# Expect: VEGA UART2 test ready
# Quit: Ctrl-A Ctrl-Q
```

`make flash` writes the standalone test firmware to the board. To restore the
flight-controller firmware later, flash the repository's normal application
build again (`make` / `make flash` from the repository root).

## Build and flash ESP32

The ESP32 sketch has not been compiled in this repository environment because
no ESP32 Arduino core was installed here. Build it with Arduino IDE or
`arduino-cli`.

### Arduino IDE

1. Install the ESP32 board package (Boards Manager → search **esp32** by
   Espressif Systems).
2. Open `uart_test/esp32/uart_bridge/uart_bridge.ino`.
3. Select your ESP32 board (for a classic ESP32 DevKit, **ESP32 Dev Module**).
4. Set the UART pins at the top if your board wiring differs.
5. Select the ESP32 serial port and click **Upload**.

### Arduino CLI

```bash
arduino-cli core update-index
arduino-cli core install esp32:esp32

# FQBN for classic ESP32 Dev Module; replace with your board's FQBN.
arduino-cli compile \
  --fqbn esp32:esp32:esp32 \
  uart_test/esp32/uart_bridge

arduino-cli upload \
  -p /dev/ttyUSB1 \
  --fqbn esp32:esp32:esp32 \
  uart_test/esp32/uart_bridge
```

Replace `/dev/ttyUSB1` and the FQBN with the port/board you are using.

Host-side line framing tests (run on any Linux machine with a C compiler):

```bash
cc -Wall -Wextra -Iuart_test/esp32/uart_bridge \
  uart_test/esp32/tests/test_line_framer.c \
  -o /tmp/test_line_framer
/tmp/test_line_framer
```

## Wi-Fi and TCP logs

After boot, the ESP32 starts a Wi-Fi access point:

| Setting | Value |
|---|---|
| SSID | `AERIS_PID` |
| Password | `12345678` |
| Default AP IP | `192.168.4.1` |
| TCP server port | `5000` |

Connect the Linux machine to the ESP32 access point:

```bash
nmcli device wifi connect AERIS_PID password 12345678
```

(Or use your desktop's network menu.) The AP has no internet access by
design.

### Install netcat

`nc` is the netcat client used to view logs:

```bash
# Debian / Ubuntu / Linux Mint
sudo apt install netcat-openbsd

# Fedora / RHEL family
sudo dnf install nmap-ncat

# Arch Linux
sudo pacman -S openbsd-netcat

# Alpine
sudo apk add netcat-openbsd
```

### View logs

```bash
nc 192.168.4.1 5000
```

The ESP32 sends `PING` every 2 seconds (configurable with
`PING_INTERVAL_MS`). Expected output:

```text
Sent: PING
VEGA response: AERIS_V3_READY
Sent: PING
VEGA response: AERIS_V3_READY
```

Press `Ctrl-C` to close netcat. Reconnecting with a new `nc` command replaces
the old TCP client cleanly. When finished, disconnect from `AERIS_PID` to
return to your normal network.

### USB serial alternative

The sketch also mirrors the same `Sent: PING` and `VEGA response: ...` lines
to the ESP32 USB serial port at 115200 baud. Open the Arduino Serial Monitor at
115200 baud (or use `picocom`/`minicom`) if Wi-Fi is not convenient.

## Troubleshooting

| Symptom | Things to check |
|---|---|
| No `AERIS_PID` Wi-Fi network | ESP32 is powered and sketch uploaded; open ESP32 USB serial at 115200 baud and look for `WiFi AP start failed` or boot messages; try another USB cable/port. |
| `nc` cannot connect / connection refused | Confirm the Linux machine is associated with `AERIS_PID` and has an IP like `192.168.4.x`; verify the server printed `TCP server listening on port 5000`; confirm ESP32 IP with `WiFi.softAPIP()` in the serial log; retry `nc 192.168.4.1 5000`. |
| Connected to `nc` but see nothing | Wait up to `PING_INTERVAL_MS` for the next ping; check whether another TCP client is connected (the newest one replaces the old one); verify the sketch is running by watching ESP32 USB serial output. |
| `Sent: PING` appears but no `VEGA response` | Verify VEGA test firmware is flashed and running (`VEGA UART2 test ready` on VEGA UART0 at 115200); verify crossed wiring (ESP TX→VEGA J5 pin 1, ESP RX←VEGA J5 pin 2) and common GND; verify both ends use 115200 baud; verify VEGA UART2 pins are actually J5 pins 1/2 on your board. |
| Garbled response / random bytes | Baud mismatch or wrong VEGA UART clock divisor. Rebuild VEGA with the correct `VEGA_UART2_CLOCK_HZ` for your board/bootloader (default 100 MHz is docs-derived and must be bench-confirmed); check common ground and short, secure jumper wires; confirm ESP32 IO is 3.3 V logic. |
| Only one direction works | Re-check TX/RX crossing and GND; make sure the ESP32 GPIO constants match the pins actually wired; confirm the VEGA UART2 header pins are not swapped. |
| Response appears split or missing newline | The bridge expects newline-terminated VEGA replies. This VEGA firmware sends `AERIS_V3_READY\n`; if another firmware sends no `\n`, the ESP32 buffers until overflow and discards at the next newline. |
| ESP32 build fails on pin numbers | You selected a non-classic ESP32 variant; change `VEGA_UART_RX_PIN` / `VEGA_UART_TX_PIN` to valid 3.3 V GPIOs for your board. |
| VEGA build fails finding compiler | Pass `TOOLCHAIN_BIN=/path/to/riscv32-vega-elf/bin`; if `libisl.so.22` is missing, pass `TOOLCHAIN_LIB=/path/to/isl-0.22/lib`. |
| `make flash` says permission denied | Add your user to `dialout` and re-login, or check permissions on `SERIAL_PORT`; confirm the board is in the loader / flasher path is correct. |

## Safety and scope

This is a communication-only test. It does not run motors, PID, sensors, or
flight-control code. Keep propellers removed whenever the flight-controller
board is powered. Only 3.3 V UART signals and a shared ground should connect
the ESP32 and VEGA.
