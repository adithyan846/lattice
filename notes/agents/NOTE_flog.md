# Note: flight log in the board's own flash

**Branch / last code commit:** `agent/flog`, `640d2eb`
**Status:** waiting for a board test, and **not connected**: until section 9 is
applied the flight firmware logs nothing. Nothing here ran on the board.

## 1. The problem, in two sentences
The ESP32 that kept our logs is not allowed in the competition. The boot flash has
1.5 MB nobody uses, but it also holds the firmware and the saved parameters.

## 2. The idea behind the fix

| Flash address | Content |
|---|---|
| 0x000000-0x001FFF | bootloader |
| 0x040000 / 0x040080 | upload header / firmware; it runs from 248 KB RAM, so it ends by 0x07E07F |
| **0x080000-0x1FDFFF** | **flight log: 382 sectors of 4 KB** |
| 0x1FE000-0x1FFFFF | saved parameters, two copies |

- **Flash size:** AT25SF161, 2 MB (ID 1F 86 01). The layout comes from the read-back of
  2026-12-18 (`notes/wiki/Ground Station.md`) and the linker file. I did not read the
  chip again; `flog_tool.py check` does that, read-only.
- **Bus not shared:** flash SPI3; LSM6DSO SPI1; BMP280 SPI2; compass and MPU6050 I2C0.
- **Two write windows:** log functions take an offset *into the log area* and refuse
  anything outside; the parameter functions still reach only the last 8 KB.
- **State machine:** one flash command per loop pass, never waiting for it. A ring
  buffer of 32 records covers slow writes. Every write is read back.
- **Power cuts:** records are only added, each with a CRC, and each log starts in a
  fresh sector. A cut can spoil only the record being written.
- **50 Hz:** 40-byte records, six per 256-byte page, give **12.2 minutes**; 100 Hz gives 6.1,
  under the 10 asked for. It shows motion up to 25 Hz, **not motor or prop vibration**.
- Records from arming to 3 s after disarming. Full or failed: logging stops, flight
  does not. Erasing is a separate command, refused while armed.

**Two fields are not what you may expect.** *Battery is always empty*: the firmware has no
battery measurement (`hal_adc.h` has no code behind it); `flog_set_battery_mv()` is
ready for one. *Yaw angle*: `attitude.c` estimates none, so the compass heading is logged.
Gyro is calibrated and filtered, as the PID sees it. Accelerometer is unfiltered, in mg,
body axes.

## 3. What changed
- `board.h`, `hal_flash.h`, `flash.c`: log window and its functions. A comment that
  put the firmware at the start of the flash was wrong; corrected.
- `app/src/flog.c/.h` (new): the logger; the record format is in the header.
- `tools/flog_tool.py` (new): `check`, `list`, `download` (CSV), `decode`, `erase`.
- `tests/flash_log.c` (new): board test. `tests/README.md`: its row.
- `tests/host/`: `test_flog.c`, `test_flash_driver.c`, `test_flog_tool.py`, fake flash.
- `Makefile`, `tests/host/Makefile`: the new files.

RAM: 168,544 bytes before; 168,544 now (unused code is left out by the linker);
**175,888 of 253,952 once connected** (+7,344).

## 4. The three most important lines of code
```c
if (!hal_flash_log_writable(offset, len)) return -EINVAL;
```
The driver, not the logger, protects firmware and parameters. (Shortened.)
```c
g.offset = (g.offset + HAL_FLASH_SECTOR_SIZE - 1U) & ~(HAL_FLASH_SECTOR_SIZE - 1U);
```
The next log starts in a fresh sector, so it never touches an earlier log.
```c
if (orchestrator_is_armed() || g.bench || ...) return false;
```
No erase while armed. Arming during an erase stops it after the current sector.

## 5. What I tried that did not work
- `hal_spi_*` for logging: its timeout can block for tens of ms on a dead bus, so the log
  has its own byte routine that gives up after 200 polls.
- The tool first waited 0.3 s for each lost reply and its test ran over 200 s. It now
  sees the gap in the answers and asks again at once.

## 6. Tested (laptop only)
- `make clean`, `make`, `make test-host`: all pass; 35 warnings before and after,
  none in my files. `make TEST=flash_log` builds.
- `test_flog`: 400 power cuts while writing (at 130 different writes), and cuts during an erase; earlier logs
  unchanged. Stuck chip, bad bit, wrong chip, full flash. Full after 734 s.
- `test_flash_driver`: the real `flash.c` against a chip model; 300,000 rounds of random
  and edge addresses changed nothing outside the log area.
- `test_flog_tool.py`: CSV values from a log written by the real `flog.c`, with lost and
  damaged replies.
- **Broken on purpose in `flog.c`, all 7 noticed:** sector start, erase while armed (2),
  read-back, blank check, last sector, full check.
- Section 9 in a separate copy: builds, host tests pass, `gcs_sim` compiles.

## 7. NOT tested, or uncertain
- **Time per flash command on the board.** The limits are poll counts, not
  microseconds. Bench step 3 measures it. Do not connect the logger before that.
- **Whether `make flash` keeps the logs.** It keeps the parameters; step 5 checks.
- Page and erase times are from the AT25SF161**B** datasheet (DS-AT25SF161B-188, table
  13.4: 0.4 ms typical, 1.8 max; 50 ms typical, 220 max). Our older chip may be slower.
- Boot takes longer by the log scan (382 short reads); step 2 prints it.
- A power cut during an *erase* can lose logs, but then you asked to erase them all.

**Bench test. Props OFF, flight battery unplugged, USB only (steps 1-5). You flash.**
1. With today's flight firmware: `python3 tools/flog_tool.py check --bin build/firmware.bin`
   (the exact file on the board). **Go on only if it says "as expected".**
2. `make flash TEST=flash_log`, then picocom. All start-up lines must be `[PASS]`.
3. Press `L` (34 s). It must pass: tick time, no drops, IMU and barometer as good
   as without logging. Write down "longest flog_service". Close picocom; `flog_tool.py list`,
   then `download`; accelerometer z must be about -1000 mg with the board flat.
4. **Power cut:** press `L`, pull the USB cable after about 20 s, plug in, download to a new
   folder. The step 3 `.flog` must be identical (`cmp`), the new log readable up to
   the cut. Then `check` again: firmware and log area must still be as expected.
5. `make flash` (flight firmware), `list`: are the logs still there, and the parameters?
6. Only then apply section 9. Props still OFF: arm, move the sticks, disarm, wait 3 s,
   download. Watch "tick" in the tuner app, compared with before.
7. `flog_tool.py erase`: refused while armed, about 40 s when disarmed.

## 8. Three questions for you
1. Why does a new log start in a fresh sector, when half a sector may be wasted?
2. The chip needs up to 1.8 ms for a write and a tick is 2 ms. Why is the loop not late?
3. Why would a 50 Hz log not show you a 120 Hz prop vibration as 120 Hz?

## 9. Connection steps (for whoever owns these files)
`orchestrator.c` needs **no change**. All of it, with a test:
`git apply notes/agents/flog_connect.patch`
1. `main.c`: `#include "flog.h"`; `flog_init();` after `param_store_boot_load();`.
2. `main.c`, main loop, after `tune_link_service();`:
   `if (tune_link_take_log_erase()) (void)flog_erase_all();` then `flog_service();`
3. `tune_link.c`: refuse `FLASH_INFO` and `FLASH_READ` while armed. **Needed:** they wait
   for a busy chip, and the logger keeps it busy in flight.
4. `tune_link.c/.h`: command `0x92` sets a flag, read by `tune_link_take_log_erase()`;
   it answers 0, or 2 when armed.
