# Note: true-north nose heading

**Branch / last commit:** `agent/heading`, module at `c28c8b8`, then only the
bench program and this note
**Status:** module done and host-tested. Not connected. **Blocked by a board
test:** the compass axis signs in `compass.c` are wrong today (section 7, step 1).
There was no task file; the task came from the user's message.

## 1. The problem, in two sentences
`pos_est` must know where the nose points from true north, or it pushes the
drone the wrong way. The compass value we had is magnetic, right only when
level, uncalibrated, and disturbed by the motor current.

## 2. The idea behind it
- **Complementary filter:** heading = `yaw` (gyro only) + `offset` (from the
  compass). Each good sample moves the offset by 1/16 of its error (0.8 s).
- **Tilt compensation:** turn the field back to level with roll and pitch. The
  yaw rate gets the same care: `(gy sin(roll) + gz cos(roll)) / cos(pitch)`.
- **Delayed measurement:** the driver reads the conversion started 50 ms before.
  So a sample is compared with the attitude of 47 ms ago (ring buffer).
- **Calibration:** hard iron = shift per axis, soft iron = scale per axis.
- **Gating:** strength (within 25 %), dip (within 25 deg), agreement with the
  gyro (within 15 deg), tilt under 45 deg.
- **State rule:** a start from the compass alone is allowed only while disarmed.
  In flight a disagreeing compass is ignored; after 5 s `valid` goes false.

## 3. What changed
- `control/heading.h/.c`: the module and the calibration routine.
- `tests/heading_bench.c`: board program for section 7.
- `tests/host/test_heading.c`: 31 tests. `tests/host/Makefile`, `tests/README.md`:
  one entry each.

### How to connect it (`orchestrator.c`, not edited)
I compiled exactly this in a scratch copy: it builds.
1. `#include "heading.h"`, and `heading_t heading;` in `g_orch`.
2. In `control_init()`: `heading_init(&g_orch.heading, &heading_cfg);` with the
   calibration printed by the bench program, `dip_deg`, `declination_deg`, and
   `mag_delay_ms = HEADING_IST8310_DELAY_MS`.
3. First line of `control_update()`: `uint32_t real_dt_us = dt_us;` (before the
   clamp). After `attitude_update()`:
```c
heading_input_t hin = {
    .gyro_dps  = { gx, gy, gz },
    .roll_deg  = g_orch.attitude.roll,      /* not level_roll() */
    .pitch_deg = g_orch.attitude.pitch,
    .att_valid = g_orch.attitude.initialised != 0,
    .on_ground = g_orch.state != ORCH_STATE_ARMED };
heading_update(&g_orch.heading, &hin, real_dt_us, (uint32_t)hal_time_ms());
```
4. In `compass_service()`, where `compass_valid = true` is set:
```c
(void)heading_mag(&g_orch.heading, g_orch.compass.mag_mg,
                  g_orch.compass.timestamp_ms, (uint32_t)hal_time_ms());
```
5. For `pos_est`: `heading_get()`, then `heading_deg`, `heading_valid = valid`,
   `heading_ms` = now.
6. Add `control/heading.c` to `SRC_test_preflight_uart2` in `tests/host/Makefile`
   and to the `sim/sitl` build scripts.

If `ORCH_COMPASS_PERIOD_US` changes, change the delay (period minus 3 ms).
MAVLink still sends the old magnetic value.

### To do for the connecting agent
- [ ] **One failed compass read while armed must not stop the compass until
  disarm.** Today `compass_service()` clears `compass_ok` at the first error and
  retries only when disarmed, so the heading ends after 5 s. Keep reading at the
  next period, and call the compass lost only after several failures in a row.
  Do not call `compass_init()` while armed: it waits 20 ms or more (2 ms loop).
  Test it: one failed read, then a run of them, both while armed.
- [ ] Bench steps 1 and 2 below must have passed; use their values.
- [ ] Steps 1 to 6 above.

## 4. The three most important lines of code
```c
fix16_t magnetic = fix16_atan2(fix16_sub(0, right), fwd);
```
Nose east means north is on the *left*, so the sign of `right` is turned.
```c
if (!hist_at(h, sample_ms - h->cfg.mag_delay_ms, &past))
```
Without the delay, a 90 deg/s turn gives a 4 deg error.
```c
if (!fits && !h->on_ground)
```
Without it, motor interference would become the new heading in the air.

## 5. What I tried that did not work
- One test expected 1 compass sample after a roll; 0 is right. The test was wrong.
- The module first trusted `dt` alone. After a gyro calibration the loop restarts
  with a normal `dt`, hiding the pause. It now checks the clock too (test added).
- The IST8310 datasheets I found (v1.5, v1.8) do not show the axis directions.

## 6. Tested (laptop only)
- `make clean && make && make test-host`: all pass, 914 checks in the new test,
  33 Python tests. No warnings in the new files. No test limit was loosened.
- 26 deliberate bugs (signs, missing gates, no delay, ...): all caught.
- The bench program's axis verdict and calibration, run on the laptop with three
  invented mountings: right each time.
- Size: RAM 168,544 B before **and** after, since nothing calls the module.
  Connected (scratch copy): 173,120 B of 248 KB, so +4.6 KB.

| Simulated case (perfect calibration, 2 mG noise) | worst error |
|---|---|
| 90 deg/s turn, level | 0.16 deg |
| 60 deg/s turn, tilted 25/10 deg | 0.17 deg |
| Wobble, 100/80/60 deg/s | 0.18 deg |
| After the calibration routine | 0.59 deg |
| **Steady 40 mG sideways from the motors** | **about 10 deg, not detected** |

These numbers show that the maths is right, not how good the real compass is.

## 7. NOT tested, or uncertain
**NOT tested on the board.**

- **Compass axes.** The PX4 driver says the chip is "+x forward, +y right, +z
  up"; ArduPilot also flips z. That is left-handed, so the all `(+1)` mapping in
  `compass.c` cannot be right for any mounting. I expect at least
  `COMPASS_FRD_Z_SIGN (-1)`. I did not change it: not my file, and the mounting
  must be measured.
- **The module cannot catch a wrong Z sign here when level.** In Kottayam the dip
  is 6.7 deg; with Z reversed it reads -6.7, inside the 15 deg gate. Calculated:
  level the heading is still right, at 20 deg of tilt up to 5 deg wrong, at 30 deg
  up to 8 deg, and most tilted samples are rejected. Only bench step 1 proves Z.
- **Small steady interference** cannot be seen from the inside (table above).
- While accelerating, roll and pitch from `attitude.c` drift, and the heading
  error is about that error x tan(dip).
- Off-diagonal soft iron is not corrected. Gates and gains are starting values.
- Time per tick on the board: the bench program prints it (`max .. us`).

### Bench procedure (props OFF, outdoors, away from cars, steel and rebar)
**Kottayam (WMM2025), already in `tests/heading_bench.c`:** declination -1.57 deg,
dip 6.7 deg down, horizontal 407 mG, vertical 47 mG down, total 410 mG. Elsewhere,
change `PLACE_*` first. The field is almost flat here, so every step points an
axis to **magnetic north**; pointing it down shows almost nothing.
`make flash TEST=heading_bench`, `make monitor`. Battery and wires as in flight.

1. **Axis signs.** Find magnetic north with a hand compass, then put it away.
   Hold each pose still and type its number:

   | Key | Pose | Body axis | Expected (offset removed) |
   |---|---|---|---|
   | 1 / 2 | level, nose north / south | X | +407 / -407 |
   | 4 / 3 | level, nose west / east | Y | +407 / -407 |
   | 5 / 6 | from level facing north: nose straight up / down | Z | +407 / -407 |

   Nose up, the belly (+Z) looks north; nose down, it looks south. One reading
   alone proves nothing, because a fixed offset can be as large as the field. The
   **difference** (about 814 mG) cancels it. Type `a`: it prints half of each
   difference. X shows about -47 in the Z line; that is the vertical field.
   On FAIL, put the printed lines in `compass.c`, flash and repeat until it says
   PASS. Do not go on before that.
2. **Calibrate.** Type `c`. In 60 s point nose, tail, left side, right side, belly
   and top slowly to magnetic north, and swing about 30 deg around it each time.
   Type `c`, do the same again, type `c`. Only two PASS count. Copy the printed
   lines into `heading_cfg_t`.
3. **Check** (`l` = live). Wait 15 s level. Nose to true north, east, south,
   west: 0, 90, 180, 270 within 5 deg. (True north is 1.57 deg right of
   magnetic north.) Tilt 20 deg each way, on all four headings: it moves less than
   5 deg, `field` stays near 410 and `dip` near 6.7. A dip that swings with the
   tilt means a wrong Z sign: back to step 1.
4. **Bad readings.** Bring a screwdriver near: STRENGTH, DIP or DISAGREES appears,
   the heading stays. Unplug nothing while powered.
5. **Motors,** after connecting and logging `heading`, `valid`, `field_mg`, `dip`:
   you run them, props off, drone fixed, throttle up in steps. Without props the
   current is small, so this shows only the **lower limit**. Then compare field
   and throttle in the log of a manual flight. More than about 5 deg: move the
   GPS module up, away from the battery wires.

Calibrate again after moving the GPS module, battery or wires.

## 8. Three questions for you
1. Why do two opposite poses give the axis sign even without calibration?
2. The field gets 40 mG stronger to the right. Why do strength and dip hardly
   change, while the heading moves 10 deg?
3. Why may the heading start again from the compass on the ground, but not in
   the air?
