# Note: flight logs of 30 December 2026 (analysis only)

**Branch:** `agent/yaw`. No code or settings changed; no motor or ESC command sent.
**Status:** analysis done, waiting for props-off tests

## 1. Short answer
There was **no steady hover today**, only hops of 1 to 13 s. **Six of them ended
with the drone on its side or upside down.** The logs show the **old attitude
filter (0.98)** was running, and it missed large leans in the air. The gains were
the same in every log. No motor or ESC fault is proven.

**Data:** `~/lattice_tuning/flights/session_000NN.ltl` (50 Hz), decoded with
`tools/tuner/tune_proto.py`, plus the app's live recording
`~/lattice_tuning/logs/tune_20261230_163730.csv` (100 Hz) for sessions 66-73.
Checksums of the `.ltl` files are the same before and after. Times are board seconds.

## 2. Every session
The logs hold no clock. For 64-74 the file time (last download) fits the session.
40-63 were all downloaded together at 16:06-16:07, so they may be **older than today**.

| Session | Length s | Armed s | Flew? |
|---|---|---|---|
| 40, 46-57, 62 | 2-68 | 0 | no; start-up checks only |
| 41 | 145 | 14 | no, throttle max 0.14 |
| 42-45, 58-60 | 10-3511 | 0 | no; 42-45 and 58-60 stopped at the receiver check |
| 61 | 434 | 25 + 39 | no; throttle 0.48, stayed on the ground |
| 63 | 146 | 36 + 26 | no, throttle max 0.23 |
| 64 | 744 | 0 | no |
| 65, 68, 71, 74 | 98-184 | 0 | no; receiver check failed |
| **66** | 284 | 11 + 20 + 11 | **yes, two hops**: 76.8-79.7, about 115-116.7 |
| **67** | 385 | 35 + 49 + 39 + 3 + 1 | **yes, the longest**: 128.8-141.4 (12.6 s) |
| **69** | 131 | 1 + 5 + 13 + 41 | **yes**: two short hops, about 101-108, 127-131.5 |
| 70 | 135 | end of 69's arming + 24 | lift-off only: tipped over at 231 |
| **72** | 92 | 2 + 15 + 13 | tipped over at 61; **flew** about 85.5-94 |
| 73 | 20 | end of 72's arming | no; upside down after the crash |

"Flew" is judged from the gyro: on the ground the frame does not follow the
controller and yaw stays at 0. No height is logged. The "Takeoff" event only
means throttle passed 40 %; it is not proof of flight.

**Firmware.** Three signs of the old version:
- After the crash in 73 the drone lay still, and the logged roll settled with a
  time constant of **0.108 s, so alpha = 0.982**. The new 0.9995 would give 4 s.
  This is one clean measurement, but the two values are 40x apart.
- 30 parameters (including `ALT_*`): this rules out `flight/hover-1`, which has 24.
- Boot text and the 30 parameters fit `feature/port-config-esp32-i2c` or its
  uncommitted working copy. The logs carry no version number, so I cannot say which.

## 3. The real flights
**1. Throttle and gaps.** Lift-off began at 0.50-0.57. In the air the median was
0.51-0.63 (67: 0.63, 69: 0.60, 72: 0.62). True hover throttle is **not
measurable**: no height and no battery voltage in the log. My estimate is 0.53-0.62.
No sample is missing inside a log while armed (largest step 0.048 s). Two gaps
are at the end of a flight, because the **ESP32 restarted** while the board kept
running: 69 to 70 (130.9-133.3 s) and 72 to 73 (91.9-95.5 s). The live recording
fills part of both.

**2. Shaking and wobble** (100 Hz data, so nothing above 50 Hz is visible, and
faster vibration can show up at a false frequency). RMS in deg/s:

| Flight | Axis | 0.5-2 Hz | 2-6 Hz | 6-15 Hz | 15-30 Hz | 30-50 Hz |
|---|---|---|---|---|---|---|
| 67, 128.8-138.3 | roll / pitch / yaw | 7 / 5 / 2 | 4 / 3 / 1 | 4 / 2 / 1 | 6 / 3 / 3 | 6 / 4 / 1 |
| 69, 101.0-107.4 | roll / pitch / yaw | 15 / 5 / 2 | 15 / 3 / 1 | 5 / 2 / 1 | 5 / 2 / 3 | 5 / 3 / 1 |
| 72, 86.5-91.3 | roll / pitch / yaw | 13 / 6 / 1 | 5 / 3 / 1 | 3 / 2 / 1 | 5 / 2 / 3 | 5 / 3 / 1 |

- **Fast shaking:** weak, with no clear single peak. Roll is worst. The yaw bump
  at 18-24 Hz is only about 1-2 deg/s. Roll noise is already 4-5 deg/s per band on the ground.
- **Slow wobble:** roll, mostly below 1 Hz, with lean swings of about 10-25 deg.
  The windows are 5-10 s long, so this is wandering plus stick input, not a proven
  oscillation. The 2 Hz roll in 69 is mostly two kicks (101.9 and 104-105.4 s).

**3. Gyro angle against logged angle** (degrees; gyro integrated from just before lift-off)

| Session, time | Roll: gyro / logged | Pitch: gyro / logged |
|---|---|---|
| 67, 137.0 | +7 / +2 | **-9 / -2** |
| 67, 140.0 | -14 / -14 | **+18 / +5** |
| 69, 104.5 | **-16 / -5** | +1 / +1 |
| 69, 129.5 | +1 / 0 | **-12 / -3** |
| 72, 88.0 | **+8 / -2** | -3 / 0 |
| 72, 89.5 | **-17 / -4** | 0 / +2 |
| 72, 92.0 | **-17 / -10** | -4 / +1 |

Of each 1 s lean change, the filter reported 15-78 % in roll and mostly
13-34 % in pitch (one 2 s hop: 78 %; another: none).
*Limits:* the same method on the ground, where the true angle barely changes, is
wrong by 1.9 deg (1 sigma), at most 3.9, after 3 s. The error grows with time and
after a hit. Only 1 in 5 gyro samples is logged, and no accelerometer. Trust
differences above about 6 deg, not the small ones.

**4. Motors in the air**, us above or below the mean of the four:

| Flight | M1 rear-right | M2 front-right | M3 rear-left | M4 front-left | Yaw rate, stick centred |
|---|---|---|---|---|---|
| 66, 77.8-79.0 | +34 | **-60** | 0 | +26 | +19 deg/s |
| 67, 128.8-138.3 | +22 | **-50** | +18 | +11 | +7 |
| 69, 101.0-107.4 | +27 | **-29** | +10 | -8 | +5 |
| 69, 128.2-129.7 | +15 | -16 | +17 | -16 | 0 |
| 72, 86.5-91.3 | +22 | **-36** | +15 | -1 | +6 |

- The **rear pair works 32-40 us harder** than the front pair: most likely the
  weight sits slightly to the rear. Part may be left over from the wait on the ground (below).
- **M2 needs the least command.** A weak M2 would need *more*, so this speaks
  against a steadily weak M2. It does not rule out short cut-outs or heating.
- The drone **turns slowly right** by itself, as on 19 December. A slightly tilted
  motor fits best. The controller answers with more M1 and M4, but weakly.

**5. Link losses, crashes, hard landings**
- **No link loss while armed**, and no IMU or barometer fault. The only loss, in
  66 at 282.2 s, was disarmed (41 also has one, disarmed).

| Session, time | What happened |
|---|---|
| 66, 79.7 | hard landing: throttle 0.57 to 0 in 0.6 s |
| 66, 116.6 | **tipped over** right and nose down |
| 67, 141.4 | hard landing (342 deg/s), bounced, **ended on its side** at 142.5 |
| 69, 74.3 and 78.1 | hops: leaned right, pilot cut the throttle |
| 69, 107.5 | sudden knock (308 deg/s), recovered, then landed |
| 69, 129.86 | sudden nose-down knock (313 deg/s), recovered |
| 69, 131.5 | landed nose up; upside down by 133.3, inside the gap |
| 70, 231 | **tipped over** right and nose down |
| 72, 61 | **tipped over** right |
| 72, 92.5 | knock (338 deg/s), recovered; crashed inside the gap, **ended upside down** |

- The knocks at 107.5 and 129.86 s built up in 10-40 ms, at about 8000-10000 deg/s2,
  with almost no command before. By my rough estimate, losing one motor gives
  1000-1500. So something **touched the drone**.
- A slower roll kick in 69 at 101.9 s (about 1400 deg/s2, against the controller) is
  the right size for a short motor cut-out, but yaw did not react as expected. **Unexplained.**
- The three lift-off tip-overs follow a pattern. The drone waited on the ground
  above 40 % throttle, where the I-term already runs (`ITERM_TAKEOFF` 0.40) but
  lift-off needs 0.50+. The I-term wound up: worst in 70, after 18 s, with roll +0.08
  and pitch -0.09, which put M3 about 330 us above M2. That pushes right and nose
  down, the way it tipped. In 66 and 72 the wind-up was smaller (about 0.03), so a
  leg catching the ground may matter more there.

**6. Gains**, identical in all logs that list them (41, 61, 63, 64, 66, 67, 69, 70,
72, 73) and the same as on 19 December:
roll and pitch P 0.0012, I 0.0012, D 0.000021, D filter 15 Hz; yaw P 0.0016,
I 0.00016, D 0; I limit 0.25; output limit 0.5; ANGLE_P 3.0; max rate 90 deg/s;
gyro filter 40 Hz; ITERM_TAKEOFF 0.40; trim roll +1.55, pitch -0.40.

## 4. Likely causes

| Problem | Cause | How sure |
|---|---|---|
| Old filter was running | **Filter** | about 95 %: measured |
| Leans in the air that it does not correct, sideways drift | **Filter** | about 85 % |
| Tipping over at lift-off | **I-term winding up on the ground**, plus a leg catching | about 70 % for 70, 50 % for 66 and 72 |
| Sudden knocks | **Contact** with ground or an object | about 80 %; nobody has confirmed it |
| Slow turn to the right | **Mechanics**: tilted motor | about 65 % |
| Rear motors work harder | **Mechanics**: weight to the rear | about 60 % |
| ESC or motor cut-out | not shown; one unexplained kick | about 10-15 %. The log has no motor speed, current or temperature |
| Gains too high or too low | not shown: no steady oscillation | cannot be judged with this filter |

**No PID change is recommended.** The filter, wind-up and mechanics come first.

## 5. What did not work
- Finding the drone's response to motor commands from these flights: the fit was
  poor (correlation 0.1-0.65), so accelerations above are rough.
- Reading a hover throttle: the throttle was never steady at a known height.

## 6. Tested
- `make clean && make && make test-host`: "ALL HOST TESTS PASSED", 19 Python tests
  passed. This only shows the repo is healthy; it does not test these findings.

## 7. NOT tested, or uncertain
Nothing here was tested on the board. Props off:
1. After flashing the new filter, check it: tilt the drone and hold it, or slide it
   sideways fast. Logged roll must not jump.
2. Sight along each arm for tilted motor shafts. Find the balance point with the battery in.
3. Check props, arms, legs and IMU mount for damage after six tip-overs.
4. Check the ESP32's power plug: it restarted in two crashes.
5. Check the transmitter: four starts failed because a stick was off centre, throttle
   was up, or there was no signal.

## 8. Three questions for you
1. Why can an accelerometer not see a steady lean while the drone speeds up sideways?
2. Why does the I-term grow while the legs stop the drone from turning?
3. Why does "M2 gets the lowest command" speak against a weak M2?
