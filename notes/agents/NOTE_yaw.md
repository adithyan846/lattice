# Note: yaw spin and drift after takeoff (investigation only)

**Branch / last commit:** `agent/yaw`, on top of `bae69c1`. No code changed.
**Status:** waiting for a board test

## 1. The problem, in two sentences
The quad spun hard in yaw and drifted after takeoff. The yaw signs in the code
are correct. The user confirmed it **touched the ground, flipped and crashed**, so
the hard spin was part of the crash. The slow turn and the drift came before it.

**Which flight:** 2026-12-19, confirmed by the user, who saw it turning from
takeoff. I use the last flight of that day, the only one with a hard spin while
flying: `~/lattice_tuning/flights/flight_test_20261219_195112/samples.csv`.

## 2. The idea: follow one sign through a negative-feedback loop
FRD frame, z down: gyro z is **positive when turning clockwise (CW) from above**.
A prop pushes the frame the opposite way to its own spin.

| Step | Where | What happens to yaw |
|---|---|---|
| Gyro register | `devices/lsm6dso/lsm6dso.c:44`, `:324`, `:330` | burst from 0x22; axis 2 = bytes 4-5 (0x26/0x27) |
| Units | `lsm6dso.c:333` | raw x 70 = mdps, sign kept |
| Axis map | `interfaces/imu/imu.c:170-171`, `:179`, `:207` | down = +chip Z. Chip is upside down, so its Z already points down |
| Bias, filter | `app/src/orchestrator.c:901-902`, `:914` | minus bias, 40 Hz low-pass |
| Rate PID | `orchestrator.c:942-943`, `control/pid.c:62`, `:65` | error = setpoint - gyro; P 0.0016, I 0.00016 (`orchestrator.c:133-134`) |
| Mixer | `control/mixer.c:9-12`, `:32-34`, `:58` | yaw weight: M1 -1, M2 +1, M3 +1, M4 -1 |
| Pulse | `mixer.c:65`, `orchestrator.c:1001` | 1000 + 1000 x output, in us |
| Motor order | `orchestrator.c:1299`, `devices/esc/esc.c:113-119`, `platform/thejas32/pwm.c:111-116` | index 0..3 = PWM0..3 = M1..M4, no reordering |

**Worked example: turning CW at 90 deg/s, stick centred, throttle 0.55**
1. *Physics:* we need a counter-clockwise push. CW props give it, so
   **M1 and M4 must speed up**, M2 and M3 slow down.
2. *Code:* raw = 90000 / 70 = 1286, so gz = +90.02 deg/s; error = 0 - 90.02.
3. P = 0.0016 x -90.02 = -0.1440; I after one tick is about -0.00003. yaw = -0.144.
4. M1, M4 = 0.55 + 0.144 = **1694 us**. M2, M3 = 0.55 - 0.144 = **1406 us**.

The code speeds up **M1 and M4: correct**. The repo's own `pid.c` and `mixer.c`,
compiled on the laptop, print the same four numbers.

## 3. What changed
Only this note.

## 4. The three most important lines of code
- `imu.c:171` `#define IMU_FRD_Z_SIGN (+1)`: a wrong sign here makes yaw run away.
- `pid.c:62` `error = fix16_sub(setpoint, measurement)`: this makes it negative feedback.
- `mixer.c:9` `{ F16(-1.0), F16(-1.0), F16(-1.0) }  /* M1 rear right, CW */`: true
  only if the real M1 spins CW. The code cannot check that.

## 5. Causes, most to least likely
**Proven from the log (last flight, 186 s)**
- It turned right from takeoff, slowly: +77 deg from 161.6 to 168.2 s (the
  stick asked for +64), then **+108 deg by 186.07 s with the stick centred**,
  about 6 deg/s. The hard spin came only after the tilt at 186.08 s.
- From 184 to 185.4 s the sticks asked for up to 30 deg right and 17 deg nose
  down, then centred. At 186 s the log still says about 8 deg right (see 5b: probably more).
- At 186.08 s it rolled right, from 67 to 1116 deg/s in 70 ms, and pitched
  nose down: towards **front-right (M2)**, while M2 was commanded to 2000 us.
- The spin came **after** that: nose left, up to -484 deg/s, with the
  controller correctly asking for full nose right (+0.5).
- The optional motor test was skipped at every start-up recorded that day.

**Causes (all guesses until tested). Props off for every test.**

| # | Cause | For / against | Props-off test |
|---|---|---|---|
| 1 | **It touched the ground**; the flip and spin followed. Seen by the user (2026-12-29), not provable from the log, which has no height | For: the roll kick is about 3x what two motors could give, using the simulator's guessed inertia. Why it got that low: see 5c | Inspect front-right arm, prop, motor shaft and IMU mount for crash damage |
| 2 | **M2 lost thrust** (prop, motor, phase wire, ESC) | For: fell towards M2; losing a CCW prop spins the frame nose left, as seen; M2 is already listed as overheating in `PID Tuning Notes.md`. Against: kick looks too strong; M2 did not need extra throttle earlier | Battery off: turn each motor by hand, tug the 3 phase wires. Then start-up motor test (AUX2), short runs: does M2 start late, stutter or heat? |
| 3 | **Wrong motor direction, prop or ESC plug**, especially after a repair | Fits a hard spin at takeoff. Unlikely on Dec 19: the quad only turned slowly until the tilt | Start-up motor test: each motor must match the printed corner and direction. Then check each prop type against its motor by eye |
| 4 | **Weak yaw correction**: tilted motor plus low I gain. Best fit for the *slow* turn from takeoff, not for the crash | A steady twist worth 0.1 gives 0.1 / 0.0016 = 62 deg/s at first; I then needs many seconds. Log shows only 0.02 | Sight along each arm: are all motor shafts vertical? |
| 5 | **Loop stalls from the compass**, added after these flights | `orchestrator.c:1249-1271` reads I2C at 20 Hz *while armed*: about 1 ms by my estimate, longer on a fault, plus a blocking print (`:1260`). Breaks hard rule 2, but does not favour yaw | Battery unplugged, USB power, armed: watch for "Control loop overrun", then unplug the compass |
| 6 | **Yaw stick off centre or reversed** | Stick was at 0 in the upset | Receiver page: yaw reads 1500 released; right gives a positive setpoint |
| 7 | **Gyro sign or axis map wrong** | Nearly ruled out: a wrong sign runs away within seconds, but flights of 25 s stayed controlled | Test A |

**Test A, the whole chain with no motor power.** Props off, flight battery
unplugged, board on USB (the receiver must also be powered). Arm, throttle about
20 %, turn the frame CW by hand. Expect gyro z positive, M1 and M4 commands up,
M2 and M3 down, by about 1.6 us per deg/s. Turn the other way: all reversed.

## 5b. The 0.5 s before and after the tilt (added 2026-12-29)
Mean motor commands in us, tilt starts at 186.075 s:

| Time (s) | M1 | M2 | M3 | M4 |
|---|---|---|---|---|
| 185.575-185.975 | 1616 | 1516 | 1638 | 1615 |
| 185.975-186.075 | 1629 | **1472** | 1695 | 1587 |
| 186.075-186.125 | 1746 | **1906** | 1196 | 1332 |
| 186.125-186.575 | 1335 | **2000** | 1173 | 1325 |

- **Before: M2 was the lowest.** The controller was braking a roll to the left
  (-55 deg/s at 186.072), so the quad was rolling *away* from M2.
- **After: M2 was the highest**, 1984 at 186.082 and 2000 from 186.102. Roll
  still went from 209 (186.102) to 1116 deg/s (186.152).
- **Controller as the cause: unlikely.** Its push was mild, and it reversed
  within 10 ms, when the logged roll was still under 8 deg.
- **Lost M2 thrust: possible, not proven.** Even with M2 dead, M3 and M4
  together were commanded less (196 + 332 us above stop) than M1 alone (746),
  so the motors should not keep speeding up a right roll (motor lag ignored). An outside push (contact) fits better; it
  may also have broken the M2 prop.

**Attitude filter: probably wrong before the tilt.** Gyro integrated from 183.0 s:

| Time (s) | Roll: gyro / logged | Pitch: gyro / logged |
|---|---|---|
| 184.002 | +3.9 / +2.1 | -2.1 / -1.8 |
| 185.002 | +28.8 / +20.6 | -17.4 / -9.9 |
| 185.502 | **+46.5 / +23.1** | -21.5 / -15.3 |
| 186.072 | **+19.4 / +7.6** | -7.7 / -3.9 |

- Starting at 183.5 or 184.0 s gives the same roll within 2 deg. The normal
  difference is 1.0 deg per second in quiet running (95 %: 2.9).
- Why: 0.98 at 500 Hz is a time constant of 0.002 x 0.98 / 0.02 = **0.1 s**
  (`orchestrator.c:100`, `control/attitude.c:65-68`), so the accelerometer
  dominates. In flight it cannot see a lean properly, because the quad
  accelerates sideways, so the estimate is pulled towards level.
- Effect: the quad may think it is nearly level while leaning about 19 deg.
  That can explain **the drift**, and a contact. It did not make the snap itself.
- Limits: the log has 100 of 500 samples per second and no accelerometer data,
  so the gyro angle has its own error. After the tilt both agree within 6 deg
  for 0.2 s, but that proves little: at such speed the filter follows the gyro.
- Props-off test: slide the level frame sideways quickly without tilting it. If
  logged roll jumps several degrees, the filter trusts the accelerometer too much.

## 5c. Why it reached the ground (added 2026-12-29, a guess)
- Throttle stayed at 0.597 from 184 to 186 s while the quad leaned. There is no
  height in the log, and the barometer failed its start-up check.
- Lift that holds the quad up is cos(roll) x cos(pitch). At 185.502 s the gyro
  angles leave **64 %** (cos 46.5 x cos 21.5); the logged angles say 89 %.
- So it probably sank while sliding right and forward, then a front-right part
  caught the ground and it tipped over that corner. The filter reading too
  level (5b) would make this worse: the lean was more than the pilot asked for.
- Which part touched first is not known.

**Drift:** the quad holds tilt angle, not position. Any leftover tilt or speed
carries on until the pilot corrects it, so some drift is normal.

## 6. Tested
- `make`: builds, 145808 B of 248 KB RAM (57.42 %), no source change.
- `make test-host`: "ALL HOST TESTS PASSED", then 19 Python tests passed.
- Worked example run through the real PID and mixer code: numbers above.
- Yaw path unchanged since flight-day commit `9c8d649` (`git diff`). I cannot
  tell which binary was on the board.

**What did not work:** I tried to identify each motor's spin from the logs by
fitting yaw acceleration to motor commands. The first fit matched perfectly but
was biased, because gyro noise feeds both sides. The corrected fit still gives
the expected yaw signs (- + + -), but it is supporting evidence, not proof.

## 7. NOT tested, or uncertain
- **NOT tested on the board:** everything in section 5.
- The gyro's positive direction relative to chip Z is assumed right-handed; I
  did not open the LSM6DSO datasheet. The stable flights support it.
- The simulator cannot settle this: `sim/sitl/sim_plant.c:328` assumes the same
  motor directions as the mixer.
- Side finding: `imu.c:163` says simulators build with `-DIMU_INPUT_IS_FRD`, but
  `sim/sitl/run/build.sh` does not pass it. Harmless while all signs are +1.
- **Do not fly until tests 1-3 and Test A pass.** Fix or replace M2 first.

## 8. Three questions for you
1. If all four motors were reversed, with matching props, which axes would still
   work and which would run away?
2. Why does losing M2 spin the frame nose left?
3. Why is a passing simulator no proof that M1 really spins clockwise?
