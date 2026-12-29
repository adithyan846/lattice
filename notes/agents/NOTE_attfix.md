# Note: attitude estimate while yawing (attfix)

> **Do not merge or fly `ORCH_ATT_ALPHA` 0.9995 (commit `90fecd7`) without this
> fix (commit `342ca0b`).** Alone, 10 deg of roll with 60 deg/s of yaw builds up
> 38 deg of false pitch in 10 s. With the old 0.98 it was 1 deg.

**Branch / last code commit:** `agent/attfix`, `7f0ab0c`, on top of `agent/rc-failsafe` (`baa012d`)
**Status:** estimate fixed, waiting for a board test. `yawhold_right` and `yawhold_left`
are known failures: see section 7

## 1. The problem, in two sentences
The filter added up the roll and pitch gyros as if they were the roll and pitch
angles. That is only true while level: when the drone is tilted and yaws, the tilt
moves from roll to pitch, and the estimate missed it.

## 2. The idea behind the fix
**Euler angle kinematics.** The gyro measures turns about the drone's own axes; roll
and pitch are measured from the horizon. Example: roll right 10 deg, then turn the
nose 90 deg right about the drone's own z axis. The nose now points at the low side:
the roll has become 10 deg of nose-down pitch. Two equations convert body rates to angle rates.

**Small-angle or full?** Largest error in 3 s, gyro only, roll held while the nose
goes round. Left and right give the same numbers.

| Roll | Yaw deg/s | Before | Small-angle | Full (used) |
|---|---|---|---|---|
| 10 | 60 / 90 | 31 / 47 | 0.2 / 0.2 | 0.00 / 0.00 |
| 30 | 60 / 90 | 90 / 135 | 5.9 / 6.2 | 0.00 / 0.00 |
| 45 | 60 / 90 | 127 / 191 | 19.8 / 24.6 | 0.00 / 0.00 |

Spinning about the drone's own z axis instead: small-angle up to 4.1, full up to
0.33. We have flown past 40 deg of roll, so the full equations are used.

## 3. What changed
- `control/attitude.c`: new `euler_rates()`, used for the gyro prediction.
- `control/attitude.h`, `app/src/orchestrator.c`: `attitude_update()` also gets `gz`.
- `sim/sitl/run/sitl_main.c`, `run_checks.sh`: scenarios `yawhold_right`, `yawhold_left`.
- `tests/host/test_attitude.c`, `Makefile`: new test against exact rotation.

Not changed: `ORCH_ATT_ALPHA`, failsafe code, simulator physics, any old test limit.

## 4. The three most important lines of code
```c
fix16_t turn = fix16_add(fix16_mul(gy, sr), fix16_mul(gz, cr));
*roll_rate  = fix16_add(gx, fix16_mul(fix16_div(sp, cp), turn));
*pitch_rate = fix16_sub(fix16_mul(gy, cr), fix16_mul(gz, sr));
```
`sr, cr, sp, cp` are sine and cosine of roll and pitch. `turn` is how fast the nose
goes round the horizon (times cos(pitch)). Line 2: with the nose up, that turn also
changes roll. Line 3: with a roll, part of the yaw rate is really pitch.

**Near 90 deg pitch** `tan(pitch)` is infinite: roll and yaw become the same turn, so
roll has no meaning. From 85 to 95 deg the tangent is held at 11.4. Nothing
overflows, but **the roll estimate can be completely wrong there** (175 deg in a test
that reached 88 deg) and needs seconds of accelerometer to recover. Reaching 83 deg
gave 1 deg of error. Only a quaternion filter removes this limit.

## 5. What I tried that did not work
- Holding the tangent from 80 deg: 25.6 deg error after a swing to 84 deg. With 85: 1.2.
- My first combined-motion test went to 84 deg by mistake. It now peaks at 61 deg; the
  steeper runs are printed but not checked.

## 6. Tested (laptop only)
**Simulator**, 10 deg roll for 3 s at 60 deg/s; right and left agree within 0.02 deg:

| Largest, deg | Before | After | Limit |
|---|---|---|---|
| Roll estimate error | 15.9 | 1.4 | 5 |
| Pitch estimate error | 10.3 | 3.2 | 5 |
| True pitch (should be 0) | 10.4 | **6.0 FAIL** | 5 |

- `make`: builds, 35 warnings before and after, none in the changed files.
- `make size`: RAM 157088 -> 159152 bytes (+2064), 62.7% of 248 KB.
- `make test-host`: all pass. With the sign of `gz` flipped, or `gz` left out of
  `pitch_rate`, 28 checks of the new test fail.
- `run_checks.sh`: `rollhold` and all 13 radio-link scenarios pass with the same
  summary lines as before. `yawhold_*` fail the one check above (known, section 7), so **it exits with 1**.
- `run_seeds.sh 50`: 600 of 600 pass. `run_takeoff.sh 5`: 1920 of 1920 pass.
- `default`, `althold`, `barofault`: same errors as before. Self test: `ok` and `armon`
  end fit to fly; `norc`, `noimu`, `zup` end not fit. `gcs_sim` was only built.
- **Speed:** 1884 -> 3006 instructions per update (instruction simulator), so about
  11 us more at one per clock cycle. The 19 Dec log shows a typical worst tick of
  380 us of 2000.

**Replay of the 19 Dec flight** (gyro part only, old and new code):
- 82-110 s, almost no yaw: they differ by at most 0.04 deg.
- 161-185 s, yawing up to the crash: they differ by up to 9.7 deg.

This shows the yaw term matters in our flying, **not** that the new angles are right:
the log keeps 1 sample in 5, has no accelerometer data, loses 3 s at 158 s, and its
roll and pitch come from the old filter, so there is no truth to compare with. The
replay program was a throwaway and is not in the repo.

## 7. Known failures, and the control change for later
| Scenario | Failing check | Value | Limit |
|---|---|---|---|
| `yawhold_right` | largest true pitch | 6.02 deg | 5 |
| `yawhold_left` | largest true pitch | 6.01 deg | 5 |

**Reason:** not the new maths. In a scratch copy without the accelerometer the estimate
error was 0.08 deg. About 3 deg is the accelerometer reading "level" in flight. The other
3 is the angle loop: it only acts on an error, but holding a tilt in a turn needs a steady
rate. The user decided to keep the limit at 5 and leave these failing until the control
change is made. Until then `run_checks.sh` exits with 1; any *other* FAIL is new.

**How to do it later** (the user writes this code): add the rate that cancels the yaw
coupling to the rate setpoints, after `angle_update()` and before `pid_update()`.
With r = yaw rate about the drone's own z axis:

| Axis | Add to its rate setpoint | Needed when | Size at 60 deg/s |
|---|---|---|---|
| Pitch | `+ r * tan(roll)` | rolled | +10.6 deg/s at 10 deg of roll |
| Roll | `- r * tan(pitch) / cos(roll)` | pitched | -10.6 deg/s at 10 deg of pitch |

**Both axes need it.** With gain 3, 10.6 deg/s missing is a 3.5 deg error on either axis.
`yawhold_*` only roll, so they cannot show the roll half: add a scenario that holds
pitch while yawing, both ways. The table is exact for holding an angle. While the angles
also change, solve the two equations in section 4 for `gx` and `gy`.
An earlier trial used `yaw_rate * sin(roll)`; that is right only for a yaw rate about
the vertical, and at 45 deg it is 30% too small.

**Use the measured yaw rate** (`gz` after the 40 Hz filter), not the commanded one. The
tilt moves because the drone really turns, whatever the stick says. In the 19 Dec log,
161-185 s, the command never passed 25 deg/s but the drone reached 45, up to 34 deg/s
apart. In the crash: 3 commanded, 474 measured. The command would be smoother and
about 4 ms earlier, but wrong when yaw lags, saturates or is pushed by wind.
The price is that gyro noise reaches pitch and roll, scaled by tan(angle): 0.18 at
10 deg, 1.0 at 45. If motors get rough, compare again.

Watch out for:
- Use the estimate **without** level trim (`g_orch.attitude`): the gyro has the IMU's axes.
- Hold tan() near vertical, and limit the summed setpoint to the 90 deg/s of the angle loop.
  In a spin like the crash the term alone is 84 deg/s at 10 deg of roll.
- It also acts during a link-loss descent, so rerun every failsafe scenario.
- Only `sin(roll)` with the *commanded* rate was tried: true pitch 6.0 -> 3.1 deg.
  The version described here has **not** been simulated.

## 8. NOT tested, or uncertain
- **The failsafe scenarios never yaw.** They show nothing got worse, not how a link loss
  in a turn behaves.
- **NOT tested on the board**, including the speed there. Vibration is not simulated.
- Not touched: after a tumble the roll estimate can pass 180 deg, and the accelerometer
  then pulls it back the long way round. The 19 Dec log shows this after the crash.

**Board steps, props OFF:**
1. Flash, self test, disarmed. Flat: roll and pitch near 0.
2. Tilt 20 deg right by hand, hold it and check the sign: roll +20.
3. Still holding it, turn the drone 90 deg nose-right **about its own z axis** in 2 s.
   Expect roll near 0 and pitch near -20 (nose down). Repeat nose-left: pitch near +20.
4. Watch "tick" in the app: well below 2000 us.

## 9. Three questions for you
1. The drone is pitched 20 deg nose up and yaws 90 deg to the right about its own z
   axis. What are roll and pitch now, and with which sign?
2. Why did changing alpha from 0.98 to 0.9995 make an old error much bigger?
3. Why does the new test compute gravity in doubles instead of using the same equations?
