# Note: yaw spin and drift after takeoff (investigation only)

**Branch / last commit:** `agent/yaw`, on top of `bae69c1`. No code changed.
**Status:** waiting for a board test

## 1. The problem, in two sentences
The quad spun hard in yaw and drifted after takeoff. The yaw signs in the code
are correct, so the cause is most likely physical: contact with something, or a
motor, prop or ESC on one corner.

**Not certain:** no log is labelled as the incident. The only hard spin in the
logs on the laptop is the last flight of 2026-12-19 (`flight_test_20261219_195112`,
board time 186 s), so I analysed that one. If yours was another flight, the
trace and tests below still apply, but the ranking may change.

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
- Before the upset (161 to 186 s) yaw was controlled: within 20 deg/s for 89 %
  of samples, peak 45, never running away.
- From 184 to 185.4 s the sticks asked for up to 30 deg right and 17 deg nose
  down, then centred. The quad was still leaning about 9 deg right at 186 s.
- At 186.08 s it rolled right, from 67 to 1116 deg/s in 70 ms, and pitched
  nose down: towards **front-right (M2)**, while M2 was commanded to 2000 us.
- The spin came **after** that: nose left, up to -484 deg/s, with the
  controller correctly asking for full nose right (+0.5).
- The optional motor test was skipped at every start-up recorded that day.

**Causes (all guesses until tested). Props off for every test.**

| # | Cause | For / against | Props-off test |
|---|---|---|---|
| 1 | **It hit something** (ground, obstacle); the spin followed | For: the roll kick is about 3x what two motors could give, using the simulator's guessed inertia. No video to confirm | Inspect front-right arm, prop, motor shaft and IMU mount for damage. Compare with any video |
| 2 | **M2 lost thrust** (prop, motor, phase wire, ESC) | For: fell towards M2; losing a CCW prop spins the frame nose left, as seen; M2 is already listed as overheating in `PID Tuning Notes.md`. Against: kick looks too strong; M2 did not need extra throttle earlier | Battery off: turn each motor by hand, tug the 3 phase wires. Then start-up motor test (AUX2), short runs: does M2 start late, stutter or heat? |
| 3 | **Wrong motor direction, prop or ESC plug**, especially after a repair | Fits a hard spin at takeoff. Not the case in the Dec 19 flights, where yaw was stable | Start-up motor test: each motor must match the printed corner and direction. Then check each prop type against its motor by eye |
| 4 | **Weak yaw correction**: tilted motor plus low I gain | A steady twist worth 0.1 gives 0.1 / 0.0016 = 62 deg/s at first; I then needs many seconds. Log shows only 0.02 | Sight along each arm: are all motor shafts vertical? |
| 5 | **Loop stalls from the compass**, added after these flights | `orchestrator.c:1249-1271` reads I2C at 20 Hz *while armed*: about 1 ms by my estimate, longer on a fault, plus a blocking print (`:1260`). Breaks hard rule 2, but does not favour yaw | Battery unplugged, USB power, armed: watch for "Control loop overrun", then unplug the compass |
| 6 | **Yaw stick off centre or reversed** | Stick was at 0 in the upset | Receiver page: yaw reads 1500 released; right gives a positive setpoint |
| 7 | **Gyro sign or axis map wrong** | Nearly ruled out: a wrong sign runs away within seconds, but flights of 25 s stayed controlled | Test A |

**Test A, the whole chain with no motor power.** Props off, flight battery
unplugged, board on USB (the receiver must also be powered). Arm, throttle about
20 %, turn the frame CW by hand. Expect gyro z positive, M1 and M4 commands up,
M2 and M3 down, by about 1.6 us per deg/s. Turn the other way: all reversed.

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
