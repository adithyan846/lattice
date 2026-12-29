# Note: GPS + accelerometer position estimator

**Branch / last commit:** `agent/gpsest`, code at `8dd819a`, later commits only tests,
Makefile and this note
**Status:** module done and host-tested. Not connected to anything. Blocked for
flight by the attitude and heading inputs (section 7).

## 1. The problem, in two sentences
Position hold needs position and velocity that are smooth and up to date, but
GPS gives them only 5 times a second and late. The accelerometer is fast, but
its integrated error grows without limit.

## 2. The idea behind it
- **Predict and correct** (fixed-gain observer, a simple Kalman filter): the
  accelerometer moves the estimate at 500 Hz, each GPS fix pulls it back a bit.
- **Specific force:** an accelerometer does not feel gravity, it feels what
  holds the drone up. Level and still it reads (0, 0, -1 g). So rotate the
  reading to north/east/down, then **add** g to down.
- **Delayed measurement:** a fix says where we *were*. It is compared with a
  stored past state (ring buffer, 500 ms), not with the present one.
- **Bias estimation**, in the body frame (`pos_est.c`, `correct()` and
  `pos_est_predict()`), so it stays right when the drone turns. Limit: 0.5 m/s^2
  (about 51 mg) per axis.
- **Gating:** a fix must be good, new, and fit the estimate.

### Heading source needed
The direction of the **nose from true north**, tilt-compensated, smoothed with
the gyro, with a valid flag and a timestamp. Aim for an error under 10 deg.
Neither existing value will do:
- `compass_data_t.heading_cdeg` is magnetic (no declination), correct only when
  level, has no hard-iron calibration, and its mounting signs in `compass.c`
  still have to be checked on the bench.
- `gps_data_t.heading_e5` is the direction of *travel*: meaningless in hover.

Without a valid heading the module ignores horizontal acceleration, follows GPS
alone and sets `gps_only`.

## 3. What changed
- `control/pos_est.h`: interface. `pos_est_predict()` every tick,
  `pos_est_gps()` with the GPS data, `pos_est_get()` for result and flags.
- `control/pos_est.c`: the estimator. Integers only.
- `tests/host/test_pos_est.c`: 22 tests with a simulated drone.
- `tests/host/Makefile`: registers the test. Every host test now rebuilds when
  any of its sources or headers changes (gcc lists them). Before, an old binary
  could pass after a module had changed.

| Fault | What happens |
|---|---|
| No 3D fix, `fix_ok` false, < 6 satellites, `h_acc` > 5 m, impossible values | fix rejected |
| Same solution again (same GPS time) | ignored, does not count as fresh |
| Fix received > 0.5 s ago | rejected |
| Jump > 5 m + 2 x accuracy, or > 3 m/s | rejected; if new fixes agree for 1 s, restart there and count `horiz_resets` |
| No good fix 0.5 s / 2 s | `degraded` / invalid |
| Loop stalled > 0.1 s | invalid, start again |
| `v_acc` > 8 m | only down is lost, north/east go on |

Change from the approved plan: home is set after **1 s of fixes that agree**,
not at the first good fix, so one wild fix cannot become home. The plan also
did not name the frame of the bias; body frame was chosen while writing it.

## 4. The three most important lines of code
```c
acc[2] += GRAVITY;              /* specific force -> acceleration */
```
Without it a drone at rest "falls upwards" at 9.8 m/s^2.
```c
uint32_t fix_ms = ts_ms - e->gps_delay_ms;      /* when it was true */
```
At 5 m/s, a 120 ms delay ignored is a 0.6 m error.
```c
e->hist[h].pos[i] += q32_to_fix16(dp);
```
The past is corrected too. Otherwise a fix measured before the last correction
shows the same error again, and it is corrected twice.

## 5. What I tried that did not work
- Velocity gain 0.6 in GPS-only mode lagged (0.50 m/s RMS). 0.8 gives 0.41.
- My first random-garbage test never got the estimator running, so it proved
  nothing. It now mixes in clean flight and checks that it runs.
- My tests first missed a deliberate bug (past states not corrected), because
  the delay was shorter than the time between fixes. Added a 300 ms test.
- `fix16_sin()` uses a 64-bit division (~10 us according to `div64.c`), six
  times per tick. The module has its own sine without division.

## 6. Tested (laptop only)
- `make`: builds, no warnings in the new files. RAM 145,808 B of 248 KB before
  **and** after: nothing calls the module, so the linker drops it. Once used it
  adds about 7.9 KB of code (`-Og`) and 992 B of state.
- The object file needs only `memset`: no float, no 64-bit division helpers.
- `make test-host`: all pass (22 tests here, 19 Python tests).
- 12 deliberate bugs (wrong gravity or yaw sign, missing checks, ...): the
  tests catch all 12.

- Bias test: true bias +0.300 / -0.100 m/s^2, learned +0.304 / -0.098. Then a
  90 deg yaw and 1 s without GPS: velocity error 0.000 m/s. The same test with
  the bias kept in the earth frame (deliberate bug) fails with 0.452 m/s.
- Makefile: checked with `make -n -W <file>` for every source and header of all
  9 tests: 187 of 187 trigger a rebuild.

Errors over 5 noise seeds, 90 s each (worst value for max):

| Case | pos RMS / max (m) | vel RMS / max (m/s) |
|---|---|---|
| Hover | 0.96 / 2.05 | 0.07 / 0.20 |
| Line, 1.5 m/s^2 back and forth | 0.97 / 2.05 | 0.07 / 0.20 |
| Circle while yawing | 0.97 / 2.07 | 0.07 / 0.21 |
| Line, heading 10 deg wrong | 0.97 / 2.23 | 0.17 / 0.38 |
| Line, heading 30 deg wrong | 1.05 / 2.66 | 0.47 / 0.80 |
| Line, GPS only (no heading/attitude) | 1.04 / 2.47 | 0.41 / 0.82 |
| **Line, with today's `attitude.c`** | 1.25 / 2.90 | **0.89 / 1.36** |
| **Circle, with today's `attitude.c`** | 1.42 / 3.14 | **0.73 / 1.03** |
| *Raw GPS held, line* | *1.13* | *0.36* |

The noise is **assumed**, not measured on this drone: GPS 0.3 m white + 0.8 m
slow wander, 0.1 m/s, 120 ms late; accelerometer 0.5 m/s^2 + 0.1 m/s^2 bias.
The slow wander sets the position error; no filter without another sensor
removes it. The gain is in velocity.

## 7. NOT tested, or uncertain
**NOT tested on the board.** Nothing here has seen real GPS or real vibration.

1. **Do not use it with today's `attitude.c`.** Alpha 0.98 at 500 Hz trusts the
   accelerometer after about 0.1 s. While accelerating, the drone then looks
   level and the acceleration disappears. The result is worse than GPS alone.
   Roll and pitch must hold through several seconds of acceleration.
2. **UART2 is used twice:** GPS (`board.h`) and ESP32 link (`tune_link.c`,
   250000 baud). As written both cannot work together. Decide before a flight.
3. The GPS delay (120 ms in the tests) is a guess. Measure it.
4. Gains, gates and time limits are starting values.
5. Time per tick on the board is not measured.
6. A GPS position that drifts away slowly cannot be detected.
7. Down is GPS height: not for altitude hold.
8. Pass the attitude **without** the pilot's level trim; the trim is not part of
   the accelerometer axes.

Safe board steps, **props off**, after 1 and 2 are solved:
1. Call the module but only log it. Check loop time and overruns.
2. Still, open sky, 5 min: velocity near 0, no resets.
3. Walk 20 m north, then east, nose pointing elsewhere: signs must be right.
4. Cover the antenna: `degraded`, then invalid, then a restart.
5. Only then log in a manual flight. Position hold is a separate task.

## 8. Three questions for you
1. The drone hangs still, tilted 10 deg on a rope. What does the accelerometer
   read, and why must the earth-frame acceleration still be zero?
2. Why does a filter that trusts the accelerometer for tilt hide exactly the
   acceleration this module needs?
3. Position hold is active and `horiz_resets` goes up by one. What would the
   drone do if the controller ignored that?
