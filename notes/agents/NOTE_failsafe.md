# Note: controlled descent when the radio link is lost

**Branch / last code commit:** `agent/rc-failsafe`, `9614750`
**Status:** partly tested on the bench (6h): start-up, arming, altitude hold switching on. The
link-loss steps are still open. Never flown. Do not merge yet.
**Blind descent no longer climbs (6e), but lands harder: 6 m/s from 5 m.** The drone now
refuses to arm without a working barometer. `agent/nav` needs four small changes (6g).

> **Switching the transmitter off no longer stops the motors in flight.** The arm
> switch is the kill switch, and it only works while the radio link is up. With
> the link gone nothing you do on the transmitter reaches the drone.

## 1. The problem, in two sentences
A lost link set the throttle to zero, so a flying drone fell: 9.4 m/s from 5 m in
the simulator. Now it holds level, sinks at about 50 cm/s and disarms on the ground.

## 2. The idea behind the fix
- **State machine:** barometer descent -> blind descent if the barometer goes stale.
- **Fail towards the ground:** blind, it starts at 70% of hover. Even if hover was learned
  30% too high that is 91% of the weight, so it sinks.
- **Feedback control (PI)** on climb rate, and **rate limiting** so throttle never steps.
- **Test instead of guess:** if it does not sink when asked, lower the throttle. A
  flying drone starts to fall and the accelerometer drops below 1 g; one on the
  ground still reads 1 g. Blind: move the throttle and see if the accelerometer follows.
- **Bumpless transfer:** the pilot gets the throttle when the stick meets it.
- **Measure hover, do not assume it:** in the air the accelerometer reads thrust /
  weight, so `hover = throttle / reading` for any drone. There is no fixed minimum.
  On the ground it reads 1 g whatever the throttle, so nothing is learned there.
- **Sensor fusion:** the climb rate uses the accelerometer (quick) and barometer (true
  in the long run). The accelerometer's own error is measured on the ground at 1 g.

## 3. What changed
- `control/fs_descent.c/.h` (new): decides throttle and when to disarm.
- `app/src/orchestrator.c`: `fs_service()`, `fs_start()` connect it; `rc_service()`
  starts it in flight and still disarms at once on the ground.
- `app/src/orchestrator.c`, own commit `90fecd7`: `ORCH_ATT_ALPHA` 0.98 -> 0.9995.
  **This changes normal flight.** It applies to `main` without the rest.
- `app/src/events.h`, `tools/tuner/tune_proto.py`: event 27; event 5 has aux 2.
- `flight_health.py`, `README.md`: text only.
- `sim/sitl/`: accelerometer fixed (gravity was counted twice), 500 Hz instead of
  1000, real iBUS frames, self-checking scenarios.

RAM (code + data + stack): 151,088 before the task, 155,264 with the first version,
157,344 before the blind descent work, 160,016 bytes of 248 KB now (+8,928 in all).

## 4. The three most important lines of code
```c
bool ground = near_1g && fd->out_q32 <= of_hover(fd, GROUND_THROTTLE);
```
Low throttle **and** 1 g. In the air, 60% of hover throttle gives about 0.6 g. The
gyros and climb rate must agree too, for 1 s, before it disarms.
```c
if (!near_1g || fd->vs_lpf < SINK_VS_CM_S) fd->testing = false;
```
The drone started to fall, so it was still flying: the throttle comes back.
```c
set_state(ORCH_STATE_DISARMED);
```
Direct, not through `arm_request`: with the link back and the switch ON,
`rc_service()` would set that request again on the next tick.

## 5. What I tried that did not work
- First version sank at up to 1.45 m/s. I blamed the climb threshold and was wrong;
  the trace showed a doubly delayed climb rate. Other causes: the ground test
  started too early, and the full speed was asked for at once.
- **The first version was dangerous just after takeoff.** It averaged the stick to
  guess hover. Too low: the drone fell. Too high: it climbed to about 145 m and the motors
  stopped there after 60 s. 94 of 144 takeoff cases failed. A light drone taking off
  gently below 25% throttle still had its motors cut in the air.
- A check for a stuck barometer: not needed once the real cause was fixed, removed.
- `make test-host` did not rebuild tests when firmware files changed, so some of my
  earlier unit-test runs were stale. Fixed; a fresh build of that version passed too.

## 6. Tested (laptop only)
- `make`: builds, 35 warnings before and after, none in changed files.
- `make clean && make && make test-host`: all pass, 22 Python tests pass.
- `run_checks.sh`: 16 of 16 pass. `default`, `althold`, `barofault` run.
- `run_blind.sh 6` (new, never climb): 0 of 2160 runs fail. On the old code all
  288 fail: with hover learned 15% or more too high it climbs 26 to 255 m, the rest break
  the new 15 s check.
- `run_seeds.sh 300`: `linklost_tilt30` fails 34 of 300, see below. The other 12: 0 of 3600.
- `run_takeoff.sh 10`: 0 of 7680 runs fail. Hover at 0.20, 0.33, 0.50 and 0.57; link lost 0.5, 1,
  2 and 5 s after takeoff; fast and gentle takeoff; 10 s sitting at up to 30% first (18%
  for the 0.20 drone, which flies at 30%); lost while still sitting; no barometer;
  curved thrust; accelerometer 3% wrong.
- Other drones and times (0.15, 0.27, 0.42, 0.65): 0 of 3072 runs fail (46 of 6144 before).
- All link-loss scenarios at hover 0.52 / 0.57 / 0.62, with and without a barometer: 18 of
  360 fail, all on tilt, all without a barometer, see below.
- **Still failing, limits unchanged:**
  - **Tilt limit 5 deg after leaning, by a little.** 30 deg of roll, barometer works: up to
    5.06 deg in 34 of 300 runs. **New with the blind descent, passed before:** no
    barometer, after 30 deg up to 5.70 (15 of 15 runs), after 20 deg up to 5.04 (hover
    0.62 only, 17 of 30). Reason: while leaning, the attitude estimate is 3 to 5 deg wrong.
    At 70% thrust the accelerometer reads below 0.9 g, `control/attitude.c` then ignores
    it, and the error stays. Not changed: that file is outside this task. `agent/attfix`
    has no such failure with a barometer (6f).
  - Accelerometer 3% off only while the motors turn, barometer works: sinks at up to
    1.3 m/s if it reads high (62 of 64 runs fail), climbs too long if low (38 of 64).
  - Barometer works, learned hover wrong at the loss: 30% too low 8 of 80 runs fail, 30%
    too high 21 of 80, right 0 of 80. Not changed by this work, see 6c.
- **Broken on purpose, noticed:** blind start at 0.97, one probe instead of two, no 15 s
  limit, no gyro check, no drag cancelling; earlier hover measurement, takeoff detection,
  accelerometer check, learning on the ground, and earlier the kill switch, throttle
  handover, on-ground rule, accelerometer condition, end of the ground test.
- **Not noticed:** touchdown event removed. No scenario checks that event.

**Test limits and scenarios I changed**

| What | Old | New | Reason |
|---|---|---|---|
| Climb scenario throttle (easier) | 80% | 50% | It reached 31 m, where the 60 s limit ends the descent |
| Throttle-step check, `linklost_althold` only (looser) | from loss | from 0.49 s after | Altitude hold makes its own steps until the loss is detected |
| `rollhold` error limit (stricter) | 10 deg | 5 deg | Measured 4.2 |
| Integral limit in the unit test (follows the code) | 0.25 | 0.10 | Code limit lowered |
| Takeoff check "still goes up" (my own; loosened, now **put back**) | no speed above 0.1 m/s after the time limit | the same, and also: highest point within that time, < 0.3 m won back | It failed on 2-10 cm wobbles of an earlier version. It passes now |
| `linklost_tilt30`, `run_blind.sh`, `arm_nobaro` | - | new | 6e, 6f |
| `nobaro` scenarios | dead from start-up | dies right after arming | Arming without one is refused |

**Unit tests rewritten because they described the old blind descent** (approved):

| Test | Old | New |
|---|---|---|
| `test_no_false_climb_without_baro` | estimate within 1 m/s after 60 s | removed with the 8 s forgetting |
| `test_blind_ramp_rate` | 0.285-0.291 after 10 s (0.97 x hover, 0.01/s) | 0.70 x hover, 0.03/s, floor 0.50 |
| `test_stale_baro_goes_blind_for_good` | goes on at 0.90-0.97 x hover | goes on at 0.70 x hover |
| `test_touchdown_needs_every_condition` | blind: 1 g, throttle and 1 s gap | these parts now test the barometer descent |

New: never climbs with hover 30% wrong, blind touchdown, fast fall at 1 g, 15 s limit,
quiet gyros, no level command in the air, a lean is not a climb.

| Range unit test, "not climbing" input | 0 cm/s | 40 cm/s | Same throttle limits; 0 would start the ground test |

No limit from the task was changed. `linklost_tilted` gets 1.5 s to level before
the 5 deg limit counts; 0.5 s of that is the link timeout. It passes narrowly: 4.7.

## 6b. Real hover throttle, from the flight of 2026-12-19 (19:51)
`~/lattice_tuning/flights/flight_test_20261219_195112/samples.csv`. Times are seconds
from the start of the file; board time = + 76.5 s. `thr` is the same 0..1 number as
`throttle` in `fs_descent`.
- **In the air from about 89.5 to 109.5 s**, then the flip. Before that the drone was
  on its legs, up to 0.49-0.52 throttle: it did not turn when told to.
- **Hover = 0.57, likely range 0.56-0.58.** Height is not logged. But a flight that
  starts on the ground and stays below 12 m is only possible with a hover of
  0.560-0.575 (below 25 m: 0.547-0.577).

| Steady part | Throttle | Spread (sd) | Mean tilt |
|---|---|---|---|
| 92.6-94.3 s | 0.575 | 0.0005 | 3.4 deg |
| 102.2-104.0 s | 0.549 | 0.0013 | 5.6 deg |
| 105.4-107.8 s | 0.599 | 0.0009 | 2.3 deg |

  Mean 0.574, sd between the parts 0.025. In each part it may have climbed or sunk
  slowly, so no single part is the hover value.
- **Battery drop: cannot be told.** No voltage in the log, and 20 s is too short:
  anything from -0.004 to +0.005 per second fits.
- Limits: the logged tilt is probably too small (old filter, see `NOTE_yaw.md` on
  `agent/yaw`); no accelerometer in the log, so the -1000 mg check is still open.
- **The barometer did not work on that flight** (start-up check: driver code -3).
  Every link loss would have been a blind descent.

## 6c. Two problems at the real hover value, fixed in the simulator
**History for blind descent:** the 8 s forgetting and the numbers without a barometer below
no longer apply, see 6e. Point 1 still does.

1. **Sank at up to 1.28 m/s with a working barometer** (`3daa95d`). `vel_p` and `vel_i` are
   fixed throttle amounts and push about 40% less at 0.57 than at 0.33. Now scaled by hover / 0.33,
   limited to 0.5 .. 2.0 (hover 0.165 .. 0.66).
2. **Never a barometer: landed at 5.0 instead of 2.4 m/s** (`5c68510`) if the accelerometer is
   1% off while the motors turn. The error added up over the flight to a false climb. Now
   the climb estimate forgets over 8 s, only before the loss and only without a barometer.

**The price of the 8 s: a real climb is partly forgotten.** Never a barometer, hover 0.57,
steady climb for 20 s, then the link is lost. Worst of 5 noise patterns, before -> after:

| Real climb | Accelerometer | Estimate, m/s | Goes higher by, m | Landing, m/s |
|---|---|---|---|---|
| 1 m/s | exact | 1.0 -> 0.1 | 0.8 -> 1.0 | 5.2 -> 5.7 |
| 1 m/s | 1% high | 3.0 -> 0.8 | 0.8 -> 0.8 | 4.4 -> 5.3 |
| 1 m/s | 1% low | -1.1 -> -0.7 | 2.0 -> 2.0 * | 6.1 -> 6.1 |
| 2 m/s | exact | 2.0 -> 0.2 | 2.0 -> 3.7 * | 7.9 -> 8.9 |
| 2 m/s | 1% high | 4.0 -> 0.9 | 2.0 -> 2.2 | 6.8 -> 8.5 |
| 2 m/s | 1% low | -0.1 -> -0.6 | 5.6 -> 6.0 * | 9.2 -> 9.3 |

`*` fails a check after the fix (goes up too long). The loss is at about 19 and 39 m.

**Learned hover 30% wrong at the loss** (hover 0.20 to 0.65, lost 0.5 to 5 s after takeoff),
failed runs of 160, before -> after:

| Barometer | 30% too low | Right | 30% too high |
|---|---|---|---|
| works | 19 -> 21 (sinks at up to 1.13 m/s, was 1.30) | 7 -> 0 | 66 -> 42 (up too long, by up to 1.4 s) |
| fails at the loss | 0 -> 0, lands at 5.6 m/s | 0 -> 0 | **160 -> 160, see 6d** |
| never worked | 0 -> 0, lands at 5.6 m/s | 0 -> 0 | **160 -> 160, see 6d** |

## 6d. The problem: a blind descent climbed if the learned hover was too high
It started at 0.97 x learned hover and went down by only 0.01 per second. Learned 10% too
high it climbed 7 m, 30% too high over 200 m from a steady hover. Then, falling fast, air drag
made the accelerometer read 1 g, and it cut the motors as "touchdown" at up to 140 m.
**It could happen for real:** an accelerometer that reads low while the props turn gives a
hover that is too high. The barometer was dead in our only analysed flight.

## 6e. The fix (approved): `3ec10fd`, `182a09d`
1. **Blind descent** starts at 0.70 x learned hover and goes down by 0.03 per second. The
   brake step and the 8 s forgetting had no use left and are gone.
2. **Blind touchdown:** at low throttle with quiet gyros, move the throttle by 0.2 x hover for
   0.5 s, then back. In the air the accelerometer follows by 0.14 g or more, on the ground
   it does not (limit 0.07 g). "During" is compared with the average of "before" and
   "after", so growing drag cancels. Two "ground" answers in a row are needed.
3. **15 s limit** for blind descent only, as a backstop.
4. **No arming without fresh barometer data.** One setting, `ORCH_ARM_NEEDS_BARO` in
   `orchestrator.h`, on by default. Off: `make clean && make EXTRA_CFLAGS=-DORCH_ARM_NEEDS_BARO=0`.
   - The pilot sees: motors stay off; app "Arming refused: barometer not working: fix it,
     then arm switch OFF and ON"; the console says the same; the start-up check prints
     "ARMING WILL BE REFUSED". **The transmitter shows nothing.**
   - Checked only when arming. It never stops a flying drone.
   - It checks that data arrives, not that the values make sense. The start-up check can
     say FAIL for values out of range, and the drone still arms.

**Never climbs** (`run_blind.sh 6`): hover 0.52 / 0.57 / 0.62, from 2 / 5 / 10 / 30 m, straight and
curved thrust, learned hover 0.70 / 0.85 / 1 / 1.15 / 1.30 x the true one, or an accelerometer
wrong by the same amount, or 4 g of vibration. Highest climb in 2160 runs: 0.01 m.

| Landing at hover 0.57, straight thrust, m/s, from | 2 m | 5 m | 10 m | 30 m |
|---|---|---|---|---|
| hover learned 30% too low | 4.4 | 7.3 | 10.0 | 16.6 |
| right | 3.8 | 6.0 | 7.9 | 13.1 |
| 30% too high | 2.9 | 3.8 | 5.9 | 9.7 |

With curved thrust up to 19.6 m/s from 30 m. Compared options: see `41f98aa`.
**Lost while climbing** it still coasts up: 0.8 m from 1 m/s, 2.0 m from 2 m/s.
**Beyond 30%:** 50% too high rises 0.1 m, 60% 0.4 m, 80% about 20 m.

**Can vibration fool the touchdown check?** Hover 0.57, 5 / 10 / 30 m, learned hover 30% low,
right and 30% high. All levels are at hover and grow with thrust.

| Added to the sensor | Motors cut in the air | On the ground, stopped only by the 15 s limit |
|---|---|---|
| Propeller vibration (85 Hz and up) to 8 g and 80 deg/s | never | never |
| Gyro vibration 160 deg/s | never | always |
| Slow swing up to 0.15 g, 0.4 to 1.5 Hz | never | from 0.1 g near 1 Hz |
| **Slow swing 0.2 g at 1.1 Hz** | **14 of 216, up to 22 m high** | 94 of 216 |
| Slow swing 0.25 g at 0.7 and 1 Hz | 8 and 2 of 216 | 147 and 191 of 216 |
| Slow swing 0.4 g at 0.5 Hz | 15 of 216 | 115 of 216 |
| Error that grows with throttle, 0.3 g | never | 18 of 54 |
| The same, reading 0.5 g low, lost while still climbing | 3 of 27, 0.3 m high | 18 of 27 |

- **So the danger is a slow swing of 0.2 g or more, at 0.5 to 1.1 Hz**: the probe itself takes
  1 s. Fast vibration can look slow, because 500 samples per second fold it down (aliasing).
- **Check in the first hover log:** accelerometer z, filtered to below 2 Hz, must stay within
  0.1 g. The vibration here is a guess, not measured on our drone.
- Repeat one: `sitl takeoff:0.57:40:steady:alt=30:nobaro:beat=0.2:beatf=1.1`, `SITL_SEED=1..24`,
  also with `:learn=0.7` and `:learn=1.3`.

## 6f. Link lost at 30 deg of roll with a barometer: cause found, fixed (`26b0413`)
**Cause:** the climb estimate took the thrust along the drone's own z axis as "up". Leaning
30 deg takes 13% more thrust just to stay level, and that looked like a climb. At the loss
it believed +1.06 m/s; the truth was -0.5. So the descent cut the throttle.
**Fix:** use only the vertical part of the accelerometer, from the roll and pitch angles.

| | Before | After |
|---|---|---|
| `linklost_tilt30`, fastest descent (limit 1) | 1.46 m/s | 0.62 to 0.86 |
| `linklost_turn30_right` / `_left` of `agent/attfix`, in a scratch copy | 1.32 / 1.32 | pass, tilt too |

Still open: the tilt check, see "Still failing" in 6. `agent/attfix`'s two `yawhold` failures are
its own and did not change.

## 6g. What this changes for `agent/nav`
No function was added, removed or changed, and `nav.c` compiles as it is. Tried in a
scratch copy of `agent/nav` (`9696182`) with the new `fs_descent.c/.h`: **all 216 nav
scenarios pass, 1 unit test fails** (point 2).

| Changed | Effect on nav |
|---|---|
| Input: new `accel_is_body` | Leave it out (false): nav already passes the vertical part. True would correct the lean twice |
| State: `braking`, `brake_ms` gone; `blind_ms`, `probe*` new | nav does not use them |
| State: `testing` | Blind: set after the first "ground" answer. Nav's levelling still works |
| State: `ground_timing` | Now always false in blind descent |
| Blind descent | Starts at 0.70 x hover: a harder landing. 15 s limit, so from very high the motors stop in the air |
| `up_cm_s` without a barometer | No longer forgets over 8 s. nav's own copy never did |

**To do when the branches are joined:**
1. `nav.c` multiplies `vel_p` and `vel_i` by hover, and since `3daa95d` `fs_descent` does too.
   Pass `fix16_mul(CLIMB_P, F16(0.33))` and `fix16_mul(CLIMB_I, F16(0.33))` instead, or at hover 0.57
   the correction is 1.7 x too strong. Tried: all nav scenarios pass.
2. `test_nav.c`, `test_old_data_is_never_used`: it feeds 1 g whatever the throttle does, which now
   rightly means "on the ground". Feed `-(throttle / HOVER)` there. Tried: passes.
3. `mavlink_out.c` (`agent/nav`, `mavlink`, `modes`, `comms`): add the text for arm reason 7 to
   `refused[]`.
4. `nav`'s and `attfix`'s `orchestrator.c` must keep the line `.accel_is_body = true`.

## 6h. On the board, 2026-12-29 (props off, no flight battery, firmware `9db184c`)
**Tested:**
- Self test: ESC, IMU, barometer and receiver pass. 24 saved settings load. The stick test
  gave WARN (nobody moved the sticks). The barometer failed in the 19 December log and now works.
- Loop: about 0.4 ms per tick. While disarmed it stops for 1.28 s every 15 s (search for the
  missing GPS) and 4 ms every 3 s (missing compass). Neither happened while armed (60 s,
  75 s). The first tick after arming takes 2 to 4 ms.
- That GPS search also breaks the ESP32 link on this branch: both use UART2.
  `flight/hover-1` and `comp/base` have the fix.
- Altitude hold switches on with AUX2 and stayed on for 275 s.

**A real link dropout, cause unknown.** After 49 s armed at 61% throttle the board reported
the link lost and had it back 10 ms later. The descent started and gave the throttle back
at once; altitude hold stayed off, as designed. The loop did not stall. `flight/hover-1` stops
the motors in the same case. `c55420b` makes the next one explain itself: event 5 value
+500 = silence, negative = the receiver sent a "no signal" frame. One such frame was enough then; see 6i.
Not seen again in the next 289 s armed.

**Altitude hold reacts correctly** (third test, firmware `c55420b`, 70% throttle, first 50 s
of hold, before any motor reached its limit). Motor average compared with the formula in
`alt_hold.c`, fed with the logged height and the saved gains, change in us:

| Height against target | -10 cm | -26 | -24 | +16 | +52 | +42 | +34 | +36 | +49 |
|---|---|---|---|---|---|---|---|---|---|
| Measured | +11 | +18 | +24 | +6 | -24 | -25 | -29 | -42 | -57 |
| Formula | +7 | +19 | +22 | +3 | -26 | -26 | -29 | -42 | -60 |

Typical difference 2 us. This shows direction and size, NOT that the drone holds its height:
nothing moved when the throttle changed, and there was no prop wash on the barometer.
On the bench a motor reaches its limit after 50 to 70 s armed, because the drone cannot level
itself and the roll/pitch I-terms grow. The two earlier tests could not show this.

**Transmitter:** AUX2 only reached 1500, and "on" needs more than 1500. The end point of
channel 6 was changed by the user: now 1120 / 2000.

`c55420b` itself: host tests and 16 of 16 scenarios pass, RAM 160,032 bytes. It runs on the board; no armed dropout seen with it yet.

## 6i. One "no signal" message no longer counts as a lost link
- "No signal" messages must keep coming for **100 ms** (`IBUS_NO_SIGNAL_MS`). Until then the
  last good stick values are held. Real silence keeps its 500 ms, counted from the last good
  frame, also if one bad message came in between.
- **Arm switch:** an OFF in a good frame stops the motors at once, also in the middle of bad
  ones. An OFF inside a "no signal" message is ignored: the receiver writes its own preset
  there (1000 = OFF on ours), so obeying it would stop the motors on one bad message again.
- **Events:** 5 (lost) and 6 (back) carry the time since the last good frame, + for silence,
  - for "no signal". Event 6 `aux` is now the number of losses since power-up; in `c55420b`
  it was the number of "no signal" messages. Bursts under 100 ms make no event.
- Same change on `flight/hover-1`, where a loss still stops the motors.
- **Tested on the laptop only:** one bad message, 50 ms, 200 ms, silence, and the switch, in
  `test_ibus.c` and `test_rc_loss.c` (real flight loop). They fail with the old rule.
  16 of 16 scenarios pass. RAM 160,288 bytes (+256). NOT tested on the board.
- This does not prove that the bench dropout was one bad message: its cause is still unknown.

## 7. NOT tested, or uncertain
**Only what 6h lists was tested on the board.** The simulator has no vibration, prop
wash or wind.
- **Vibration** may keep the accelerometer or gyro check from passing. Then the props turn
  on the ground until the time limit: 60 s, blind 15 s. In the air see the table in 6e.
- **It still coasts up** after a hard takeoff: up to 5.3 m higher than at the moment of
  loss (0.5 s of it before the loss is noticed). It cannot stop at once.
- **Blind descent is a hard landing:** 6 m/s from 5 m, like a free fall from 1.8 m; 12 m/s
  after a climb to 19 m. Air drag is a guess, and there is no wind or bounce.
  A stuck barometer: 1.6 m/s.
- **After landing the props turn** for about 3 to 5 s.
- **Blind from very high** the 15 s limit stops the motors in the air. 30 m take 7 s at most.
- **The method trusts the accelerometer.** Prop vibration could shift its average, and
  the simulator has none. Check this in a real log before relying on it: in a steady
  hover, body z must average about -1000 mg.
- With a barometer, below a hover throttle of about 0.13 the lowest allowed
  throttle (0.08) is above the touchdown line, so only the 60 s limit stops the motors.
- **Above about 30 m** the 60 s limit can stop the motors in the air.
- **Throttle below 5% in the air** counts as "not flying": link loss disarms at once.
- **Attitude filter ignores yaw** (found by the user, not fixed): `attitude_update()`
  uses only roll and pitch rate. If the drone is pitched 10 deg and yaws 90 deg,
  that tilt becomes roll, but the estimate still says pitch. With 4 s of memory
  the accelerometer corrects this more slowly than before.
- Even now, holding 10 deg for 3 s gives a 4 deg estimate error.
- Loop time with the added 64-bit maths was not measured: watch "tick" in the app.
- Existing, not changed: barometer and altitude-hold messages still print while
  armed, and each blocks the loop for a few ms.

**Board steps, props OFF:**
0. Unplug the barometer, arm: must be refused, and the app must say why. Plug it in again.
1. Flash, let the self test pass, check that the level reading is right.
2. Arm, throttle at 0, transmitter off: must disarm in about 0.5 s.
3. Arm, throttle above 25%, transmitter off: motors keep turning, then should stop
   by touchdown after roughly 4 s. The app shows "Signal-loss descent".
4. Repeat, transmitter back on with the switch OFF: must stop at once.
5. Repeat, switch ON: raise the stick slowly; it takes over without a jump.

**Then:** test the new filter value alone in a low hover, before any link-loss
test in the air.

## 8. Three questions for you
1. Why does an accelerometer read "level" in a drone that is hovering tilted?
2. The barometer sticks at one value at 20 m. What stops the motors being cut?
3. Why does the pilot get roll and pitch back at once, but not the throttle?
