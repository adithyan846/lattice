# Note: position hold, mission, return to launch, landing

**Branch / last commit:** `agent/nav`, last commits: radio-loss RTL and its tests, then this note
**Status:** module done, tested on the PC and in the simulator. Not connected to the
flight build. NOT tested on the board. The 3 m target is **not met in every run** (section 6).

## 1. The problem, in two sentences
The drone could hold its angle and height, but wind carried it away. It needs to stay at a
place, fly to places and come home, and must stop doing so when a sensor is lost.

## 2. The idea behind it
- **Cascade control:** position error -> speed target -> speed error -> acceleration ->
  lean angle, 15 deg at most. The integral of the speed error learns the wind.
- **Braking curve:** far away, the speed target is what can still be stopped at 0.5 m/s^2
  (`v = sqrt(2 a d)`); close by, it is proportional to the distance.
- **Feed-forward:** a planned speed change is asked for directly, so the integral does not
  wind up while braking.
- **State machine:** mode (hold, mission, RTL, land, release) and step (climb, fly, wait,
  down, touchdown, landed).
- **Old data is no data:** nav checks the age of every input itself: GPS 1 s, heading
  0.2 s, height 0.5 s.

| Lost | What nav does (and reports in `fault`) |
|---|---|
| GPS or heading | level, keep height 5 s, then land. **It drifts with the wind.** If both return: stop and hold there, but still land |
| Height | stop here, land with `fs_descent` without barometer, lean 5 deg at most |
| Radio, in hold, mission or altitude hold | level for 1 s, then RTL. If position, heading, height or home is missing: failsafe descent |
| Radio, in RTL or landing | goes on |
| Radio, pilot just took over and nav still has the throttle | level 5 s, then land |
| Waypoint not reached in time | RTL |

**Radio back:** RTL goes on, even if the radio returns within the first second. It ends when
the pilot turns the mode switch or moves a stick. Turning the switch while the radio was
away, or a stick that is not centred, counts at the moment the radio returns.

**RTL limits.** At either one the drone stops, holds 5 s and lands where it is:

| Limit | Value | Fault |
|---|---|---|
| Time, climb and flight together | 60 s + 1 s per metre + 2 s per metre of climb, at most 300 s | `SLOW` |
| Distance from home | 500 m, plus 20 m for GPS error and wind | `FAR` |

An RTL command from farther away is refused (`NAV_ERR_FAR`), and so are waypoints beyond
500 m (it was 2000 m), because RTL could not bring the drone back. Hold and mission are
refused without a radio. The numbers are my choice: set them for your battery.

**Failsafe descent** here means: level (or over one place if the position is good), 1 m/s
down, and `fs_descent` for the last 10 m. `fs_descent` alone stops the motors after 60 s,
from above 30 m still in the air (`NOTE_failsafe.md`).

**Pilot:** roll or pitch stick over 3 deg, throttle moved by 10%, or the mode switch turned
takes over at once. The throttle follows when the stick meets it, so it does not jump. Yaw is
always the pilot's. Nav never comes back by itself.

## 3. What changed
- `control/nav.c/.h`: the module, integers only. `nav_update()` every tick, works every 10 ms.
- `sim/sitl/sim_plant.c/.h`: wind and gusts. `sim_gps_compass.c/.h`: GPS (5 Hz, 120 ms late,
  about 1 m of slow wander) and compass (47 ms late).
- `sim/sitl/run/sitl_nav.c`, `run_nav.sh`: the simulator-only hook and 218 scenarios.
  `sitl_main.c`, `sitl.h`, `build.sh`: call and build them.
- `tests/host/test_nav.c` and `Makefile`: unit tests.
- `orchestrator.c`: **not touched**.

## 4. The three most important lines of code
1. `n->out.gps_ok = n->p.horiz_valid && n->p.gps_age_ms <= GPS_MAX_AGE_MS;`
   `pos_est` calls itself valid for 2 s without GPS. Nav stops trusting it after 1 s.
2. `if (!(full && pushes))` before the integral: at the lean limit, more integral cannot
   help. It would only make the drone fly past the target later.
3. `fix16_t right = fix16_sub(fix16_mul(acc[1], c), fix16_mul(acc[0], s));`
   turns north/east into the drone's right. One wrong sign here and it flies away in circles.

## 5. What I tried that did not work
- Constant gain on the distance, 4 m/s: 2 to 3 m past each waypoint. Hence the braking
  curve, feed-forward and 3 m/s.
- Starting the hold time at the edge of the radius: the drone was still arriving. It now
  starts at a quarter of the radius (at least 0.5 m).
- Handing over the throttle when a fast stick "crosses" it: a jump of up to 0.165.
- Without a barometer, going on to the target while landing: up to 15 deg of lean on the
  ground. Found by a check I added only after the first all-pass result.

## 6. Tested
- `make clean && make && make test-host`: all pass, 35 warnings before and after, none in
  nav. RAM 168,544 B before and after, because the linker drops nav. Connected, it adds
  11.6 KB of code and 680 B of data, plus `pos_est` (992 B of data and its code).
- `test_nav`: 606,772 checks, 0 failed. 50 deliberate bugs in `nav.c`: all noticed.
- `run_nav.sh 1`: 216 of 218 pass, the other 2 are the known failure. `run_nav.sh 20`: of 4360
  runs, 40 are the known failure and **39 more fail**, all on the 3 m limit:

| | Runs over 3 m | Worst |
|---|---|---|
| Hold, each wind / heading case | 1 of 20 | 3.40 m |
| RTL touchdown, each wind / heading case | 1 of 20 | 3.30 m |
| Radio lost in hold, mission, altitude hold: touchdown at home | 0 of 20 | |
| Radio lost during RTL: touchdown | up to 1 of 20 | 3.30 m |
| Mission, each wind / heading case | 0 of 20 | |
| Mission, GPS away for 0.6 s, 6 m/s and gusts | 1 of 20 | 3.46 m |

  In hold and RTL it is the same noise pattern each time: the simulated GPS moved up to
  3.6 m between storing the place and the end. Nav stayed about 1.3 m or less from where it
  believed the target was. Better gains cannot fix that. The limit was not changed.
- Height within 1 m, every waypoint held 5 s, lean <= 15 deg, no throttle jump, motors
  stopped after landing: no failure in the 4360 runs.
- Older simulator tests: output identical to the code before this branch. `run_checks.sh`
  still fails the four cases listed in `NOTE_attfix.md` (`yawhold_*`, `linklost_turn30_*`).

**Test changes to know about.** The lasting GPS jump was 8 m at first and failed: `pos_est`
accepts it and the drone follows. `shift` now uses 15 m, which is detected. **The 8 m case
is still unsolved** and stays in `run_nav.sh` as `shift8`, marked KNOWN: it is counted apart,
and the script fails if it suddenly passes or if any other check fails in it. After a lost
radio, the throttle step in altitude hold is counted from nav's first tick: the existing
altitude hold makes steps of up to 0.06 by itself. A new wind-up unit test first had a wrong 5 deg limit (its drone
never moves); it now checks the integral itself. Touchdown speed without a barometer is
printed, not checked (next section).

## 7. NOT tested, or uncertain
- **GPS or heading lost in 6 m/s wind with gusts: up to 220 m of drift** in about 30 s,
  touching down at about 6 m/s sideways. It will probably tip over. The pilot must take over.
- **Barometer lost: hard landing, 3 to 4.2 m/s.** That is `fs_descent`'s blind descent. It
  then stands up to 18 s with props turning and up to 5 deg of lean.
- A lasting GPS shift under about 8 m is not noticed by anything on board (`shift8`).
- Altitude hold without GPS, radio lost, 3 m/s wind: it drifted 69 m and landed at 3.5 m/s
  sideways. The descent has no position to hold.
- GPS noise is assumed, not measured. Log the real module standing still for 10 min first.
- The simulator has no gust torque, no ground effect and no magnetic field from the motors.
- Time per tick on the board. Nav has a second `fs_descent`, square roots and 64-bit
  divisions. Measure with `orchestrator_take_loop_stats()`; the tick must stay under 2 ms.
- All gains are simulator values.

### Connection steps for `orchestrator.c`
1. Merge `agent/heading`. Feed `pos_est_predict()` and the heading module every tick, and
   `pos_est_gps()` from `gps_service()`. Both want the attitude **without** the level trim.
   `heading_ms` = now, while the heading module says valid.
2. In `rc_service()` keep the stick values in their own fields. Today it writes the sticks
   straight into the setpoints, and nav would then read its own output as the pilot.
3. After `alt_hold_service()` and `fs_service()`, before `control_update()`: fill
   `nav_input_t`, call `nav_update()`. Do this disarmed too: nav learns home and the ground.
   `throttle` = `throttle_in_use()`, `roll_deg` = `level_roll()`, `altitude_ms` = time of the
   last barometer **sample**, `accel_g` = the filtered `attitude.acc_lpf`.
4. `use_attitude`: replace roll and pitch, keep the pilot's yaw. `use_throttle`: replace the
   throttle. `stop_motors`: `set_state(ORCH_STATE_DISARMED)`, as `fs_service()` does.
5. Refuse altitude hold while `mode != NAV_OFF`, and switch it off when a command starts.
6. Only one of the two may act on a lost radio. `alt_hold` = altitude hold engaged,
   `mode_switch` = its position. In the link-loss branch of `rc_service()` do not call
   `fs_start()` yet. Call it right after `nav_update()` in the same tick, and only if nav
   still says `NAV_OFF` (flying by hand without altitude hold). Otherwise nav has taken
   over: switch altitude hold off.
   When the radio returns, do not turn the present switch position into a command: only a
   turn of the switch is one.
7. Copy `mission_item_t` to `nav_item_t` field by field (same fields and units).
8. Send mode, step, fault and every refused command to the ground station.

### Board test, props OFF, the user does it
1. Loop time with nav running. Then carry the drone 10 m north, east, south, west: the
   position must follow with the right sign.
2. Held in the hand, target to the north, nose north: the pitch setpoint must be negative.
   Turn the nose east: the roll setpoint must be negative. Move a stick: takeover at once.
3. Unplug GPS, then the compass: the GPS fault must appear within
   1.2 s. The heading module goes on with the gyro for 5 s, so that fault comes after about 5 s.
4. First flight: hold only, no wind, 10 m up, wide open field, thumb on the sticks.

## 8. Three questions for you
1. The drone hovers in steady wind exactly over its target. Which term makes it lean?
2. Why does nav go level when GPS is lost, and not keep the last wind lean?
3. The compass is 10 deg wrong. Why does the drone still arrive? What happens at 90 deg?
