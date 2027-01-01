---
tags: [control, pid, tuning, filters, flight-test]
status: active
created: 2026-12-17
updated: 2026-12-18
---

# PID Tuning Notes

> Controller defaults, why they are what they are, and how to tune the
> F450 (2210 920 KV, 3S, ~10" props). Back to [[_index]] · history in [[Developer Notes]].
> Live link, saving to the board, events and flight logs: [[Ground Station]].

## Control chain

```mermaid
flowchart LR
  IMU[LSM6DSO gyro/accel] --> GLPF[Gyro LPF<br/>GYRO_LPF_HZ]
  GLPF --> ATT[Complementary<br/>attitude]
  ATT --> TRIM[- level trim<br/>ACC_TRIM_*]
  TRIM --> ANG[Angle P<br/>ANGLE_P]
  ANG --> RATE[Rate PID<br/>RATE_*_P/I/D]
  GLPF --> RATE
  RATE --> MIX[Quad-X mixer] --> ESC[ESCs, servo PWM 250 Hz]
```

All values live in `app/src/orchestrator.c` (`ORCH_*` defines) as the
firmware defaults. The PID Tuner (`tools/tuner/`, protocol in
`app/src/tune_link.h`) changes them at run time; **Save to board** stores them
in the board's flash (loaded at every power-on, see [[Ground Station]]), and
*Export as C* turns a tuned set back into these defines.

## Current defaults

| Parameter (tuner name) | Value | Source / reason |
|---|---|---|
| `RATE_ROLL/PITCH_P` | 0.0012 | ArduPilot default 0.135 (rad/s) × π/180 × 0.5 (mixer scale) |
| `RATE_ROLL/PITCH_I` | 0.0012 | **I = P**, as ArduPilot's manual tuning page prescribes |
| `RATE_ROLL/PITCH_D` | 0.00003 | ArduPilot 0.0036 converted |
| `RATE_YAW_P / _I / _D` | 0.0016 / 0.00016 / 0 | ArduPilot yaw 0.18 / 0.018 / 0 converted |
| `RATE_*_IMAX` / `_OMAX` | 0.25 / 0.50 | |
| `ANGLE_P` / `ANGLE_MAXRATE` | 3.0 / 90 °/s | |
| **`GYRO_LPF_HZ`** | **40 Hz** (was 80) | ArduPilot `INS_GYRO_FILTER` start value for **10"** props (80 Hz is its 5" value) |
| **`RATE_ROLL/PITCH_DLPF`** | **20 Hz** (was 40) | ArduPilot `ATC_RAT_*_FLTD` = gyro filter ÷ 2 |
| `RATE_YAW_DLPF` | 40 Hz | yaw D is 0, so no effect yet |
| `ITERM_TAKEOFF` | 0.50 (was 0.25) | I-term hold release; must stay below hover throttle. A value saved on the board overrides this default |
| `ACC_TRIM_ROLL / _PITCH` | 1.55° / −0.40° | measured on this airframe, level calibration 2026-12-17 |

PID gains are **Q4.28** (`PID_GAIN()`), not Q16.16: in Q16.16 Kd 0.00003 was a
single count and ran at half its value.

### Why the filters were lowered (2026-12-17)
Bigger props spin slower, so their vibration sits at lower frequencies; the
80 Hz gyro filter was a small-quad value. 40 Hz / 20 Hz follow ArduPilot's
prop-size table. Cost: a first-order 40 Hz filter adds ~4 ms of delay. Revisit
after a real hover: a gyro FFT (PID Tuner → Record CSV) shows where the noise
is; a notch filter could then allow raising the gyro filter again.

## Behaviour added for flight safety

- **I-term hold** — integrators stay at 0 after arming until the throttle first
  reaches `ITERM_TAKEOFF`, and again below 5 % throttle. Bench test before the
  change: pitch I wound to 0.20 at 19 % throttle while sitting still → tip-over
  at lift-off. After: I stayed ≤ 0.0002 at 15 % throttle with ±30° tilts and
  released at 29 % throttle.
- **Level calibration** — averages 1 s of attitude, disarmed, refuses if moved
  (> 3 °/s) or tilted > 10°. Start from the PID Tuner button, `tune_cli.py
  PORT level`, or sticks: **throttle down + yaw full left + pitch full back, 2 s**
  (LED solid ≈1 s). Result is RAM-only until exported.

## Bench (props-off) tests: what they can and cannot show

- ✅ **Directions**: tilt right → right motors up, nose down → front motors up,
  yaw command → correct motor pair. All passed (session 2026-12-17).
- ❌ **Gain quality**: a hand-held or restrained frame cannot rotate, so the gyro
  stays ~0 and the rate error never closes. P gives one small step, then the
  I-term ramps (measured: +80 µs instantly, then +70 µs/s for 5 s). That ramp
  feels like "lag on every motor" but is not representative of flight.
  Forum consensus agrees bench/held tests mislead tuning.
- Keep unloaded motor runs short — motors can be damaged running without load.

## Open hardware issue: front-right motor heats

Only the front-right motor (M2) heats with props off; the board commands it the
same as the others (verified in the session log). One hot motor points to
hardware: a loose/bad **phase wire** (motor runs on 2 phases, weak and hot),
ESC **desync**, a worn bearing, or mismatched **ESC end-points** (servo-PWM ESCs
need throttle-range calibration). Check wiring, turn by hand, calibrate all 4
ESCs together, then swap motor ↔ ESC to see which one the fault follows.
**Do not fly until fixed** — a weak corner flips the quad towards it.

## Tuning procedure (in flight)

1. **First hover** (ArduPilot initial tuning flight): arm, disarm, re-arm; raise
   throttle slowly; at lift-off set it straight back down and check. If fine,
   hover ~1 m with ~5° inputs; land at any oscillation and halve P, I, D.
2. **Roll/pitch** (ArduPilot manual tuning): **D first** — +50 % steps until it
   oscillates, back off 10 % steps until it stops, then −25 %. **P** the same
   way. Each time P changes, **set I = P**.
3. Change gains on the ground, disarmed. While armed the tuner allows at most
   2× per change (enough for +50 % steps) and never raises a gain from 0.
4. Reading the plots (PX4 guide):

| Symptom | Likely cause |
|---|---|
| fast, high-pitched oscillation | P too high |
| gyro lags the setpoint, drifts | P too low |
| overshoot / bounce-back after a step | D too low |
| twitchy, D trace noisy, all motors hot | D too high |
| slow wobble (~1 Hz) | I too high |

## Future work

- **Thrust linearisation** — thrust ∝ RPM², so a linear mixer is weak at low
  throttle and strong at high throttle; ArduPilot uses `MOT_THST_EXPO` 0.65 for
  10" props.
- **DShot** instead of 250 Hz servo PWM (AM32 supports it): lower latency, no
  end-point calibration.
- **Gyro re-calibration** whenever disarmed and still (temperature drift).
- Barometer self-test fails (chip ID 0x00) — separate issue.

## Data

- Bench session log 2026-12-17 22:56–23:12: `~/lattice_tuning/logs/session_20261217_225610.log`
  (GCS text stream, 10 Hz: RC channels, attitude, gyro/accel, motors, events).

## Sources

- ArduPilot — [Setting up for tuning](https://ardupilot.org/copter/docs/setting-up-for-tuning.html) (filters, thrust expo by prop size)
- ArduPilot — [Manual roll/pitch tuning](https://ardupilot.org/copter/docs/ac_rollpitchtuning.html) (D → P → I = P)
- ArduPilot — [Initial tuning flight](https://ardupilot.org/copter/docs/initial-tuning-flight.html)
- PX4 — [Multicopter PID tuning guide](https://docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter.html) (symptoms, 20–30 % steps)
- PX4 — [ESC protocols](https://docs.px4.io/main/en/esc/esc_protocols) (PWM needs calibration; DShot)
- [Desync explained](https://www.unmannedtechshop.co.uk/blogs/knowledge-base/fpv-drone-motor-desync-why-motor-stops-mid-flight-fix), [lost phase thread](https://discuss.ardupilot.org/t/long-motor-wire-caused-desync/117985), [I-term windup on the bench](https://emaxusa2.freshdesk.com/support/solutions/articles/19000108701-motors-spinning-faster-on-their-own-i-term-windup-)
