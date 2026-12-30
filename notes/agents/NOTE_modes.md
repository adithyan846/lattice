# Note: flight modes, one place that decides

**Branch:** `agent/modes`. Modes: `c3c0d68`, `c565f44`. Switches: `control/mode_switch.c`, commits after that.
**Status:** module done, tested on the PC. Not connected. NOT tested on the board, and never
run together with nav. There was no task file; the task came from the user's message.

## 1. The problem, in two sentences
Radio loss, a lost sensor, an abort and the pilot's switch are handled in different places
(`orchestrator.c`, `alt_hold`, `nav`), and each decides for itself. With seven modes that
would end in two parts flying the drone at once, or in none.

## 2. The idea behind it
- **State machine:** seven modes. It only decides; `alt_hold`, `nav` and `fs_descent` fly.
- **Precondition table:** `NEEDS[mode]` lists what must be valid. Every start checks it.
- **Ratchet:** by itself the mode only falls back. Going up again takes a new switch flip or
  command. So a flickering sensor cannot switch it to and fro; no timers are needed for that.
- **Edge, not level:** a command or switch position acts when it *changes*. One left on from
  before arming does nothing.

## 3. The rules

### What a mode needs
| Mode | Radio | Altitude | Position, heading | Home | Mission | To start, also |
|---|---|---|---|---|---|---|
| STABILISE | yes | | | | | |
| ALT_HOLD | yes | yes | | | | flying |
| POS_HOLD | yes | yes | yes | | | flying, sticks centred |
| MISSION | yes | yes | yes | yes | yes | flying, sticks centred |
| RTL | | yes | yes | yes | | flying, sticks centred |
| LAND | | yes | drifts without | | | sticks centred |
| FAILSAFE_DESCENT | | | | | | |

Sticks centred: roll and pitch within 3 deg. Without radio they count as centred.

### What happens, first match wins
| # | Event | In mode | Result |
|---|---|---|---|
| 1 | Arm switch off, radio works | any | `stop_motors`, same tick |
| 2 | `on_ground` for 1 s, and 1 s in this mode | RTL, LAND, FAILSAFE | `stop_motors` |
| 3 | Radio lost, `on_ground` for 1 s | the four pilot modes | `stop_motors` (as today) |
| 4 | Radio lost | the four pilot modes | RTL if valid, else FAILSAFE |
| | | RTL, LAND, FAILSAFE | goes on |
| 5 | Switch to STABILISE | any | STABILISE |
| 6 | Roll or pitch over 3 deg, or throttle moved 10% | all but STABILISE, ALT_HOLD | STABILISE |
| 7 | Abort | all but LAND, FAILSAFE | LAND; without altitude FAILSAFE |
| 8 | Land command | the same | LAND if valid, else refused |
| 9 | RTL command (from the ground) | the four pilot modes | RTL if valid, else refused |
| | | LAND, FAILSAFE | refused: only the pilot ends a landing |
| 10 | Position or heading lost | POS_HOLD, MISSION, RTL | radio works: ALT_HOLD, else FAILSAFE |
| 11 | Altitude lost | ALT_HOLD, POS_HOLD, MISSION, RTL | STABILISE; FAILSAFE if there is no radio, or nobody has touched the sticks since it came back |
| | | LAND | FAILSAFE |
| 12 | Mission no longer valid | MISSION | POS_HOLD |
| 13 | `nav_failed` (after 0.2 s) | MISSION | RTL if valid, else ALT_HOLD |
| | | POS_HOLD / RTL / LAND | ALT_HOLD / LAND / FAILSAFE |
| 14 | Switch to ALT_HOLD, POS_HOLD, MISSION, RTL (0.1 s stable) | any | that mode if valid, else refused, stays |
| 15 | *off:* tilt over 45 deg for 0.5 s | POS_HOLD, MISSION, RTL | as 10 |
| | | LAND | FAILSAFE |
| 16 | *off:* battery CRITICAL, once per flight | the four pilot modes | RTL, else LAND; if GPS is lost on the way: LAND |

- A request with sticks not centred **waits** (warning `CENTRE_STICKS`) while it is held.
- After a lost radio returns, it must be stable for **0.5 s** before 5, 6 and 14 count and
  before "radio works" is true in 10 and 11. The arm switch does not wait.
- **Arming allowed:** radio stable 0.5 s, throttle zero, tilt under 25 deg, battery not
  CRITICAL, no command held, CH6 in STABILISE, CH7 and CH8 off (all three for 0.1 s).
  While armed the answer is always "allowed": it can never disarm.

### The switches (`control/mode_switch.c`)
| Channel | Switch | Values with the default settings |
|---|---|---|
| CH5 | arm | off up to 1500, on above (as today) |
| CH6 | STABILISE / ALT_HOLD / POS_HOLD | up to 1300 / 1400-1600 / from 1700 |
| CH7 | MISSION | off up to 1300, on from 1700 |
| CH8 | RTL | the same |

**Priority:** arm, RTL, MISSION, CH6. Settings: `mode_switch_config_t`.
- **Channel, direction, ranges** per switch. A value in no range (a gap, 0, over 2100) changes
  nothing and gives the warning `BAD_VALUE`. On the ground it blocks arming.
- **CH6 with two positions:** `mode_has_middle = false` gives STABILISE / POS_HOLD.
- **6-channel radio (bench):** `mode_switch_default_config(&cfg, 6)`. CH7 and CH8 do not exist.
  There is then **no RTL switch**; RTL still comes by itself when the radio is lost.
- **0.1 s:** a new position counts after 0.1 s without a break. `modes.c` then waits its own
  0.1 s, so ALT_HOLD, POS_HOLD, MISSION and RTL start **0.2 s** after the flip, STABILISE after
  0.1 s. Arm OFF does not wait.

| Event | Result |
|---|---|
| CH8 on | RTL |
| CH8 off while RTL flies | CH6. **Never the mission:** CH7 still on is **used up**, warning `LEFT_ON` |
| ... and the CH6 mode is not available | POS_HOLD; touching the ground: LAND, to finish the landing. Warning `REFUSED` |
| CH7 on | MISSION. Off again: CH6 |
| CH6 moved while CH7 or CH8 flies | nothing: they are above it. A **stick** gives STABILISE at once |
| Mode not available | stays in the present mode, warning `REFUSED`; the switch is **used up** |
| MISSION or RTL ends by a failsafe, a stick or a command | the switch is **used up** |
| Radio lost | CH7 and CH8 are **used up**, also if they were moved meanwhile |

**Used up** means: it counts as off until it really was off for 0.1 s. Until then the lower
switches work, and the warning is `LEFT_ON`. So a mission never restarts by itself.
If RTL was refused, the mission was never interrupted and goes on when CH8 goes off.
RTL is an exception in one point: while RTL flies and CH8 is on, CH6 and CH7 stay below it.
If a switch waits for centred sticks and is refused after all, a lower switch that was moved
meanwhile gets its turn.

### Why the motor test on AUX2 (CH6) cannot clash
The self test spins the motors one by one when CH6 goes above 1500 (`check_motors()`).
1. **Never at the same time.** `main()` calls `preflight_run()` once. It ends before
   `orchestrator_init()` and the flight loop. So no mode switch in flight can start the test,
   and during the test there are no modes.
2. **CH6 left up after the test does nothing.** Arming is refused until CH6 is in STABILISE.
3. **Selecting STABILISE cannot start the test.** With a *reversed* CH6, STABILISE would be
   2000: putting the switch in its safe place at start-up would spin the motors. So
   `mode_switch_init()` refuses every setting where the switch on the test channel rests
   above 1500, and arming is then never allowed. Need another direction? Reverse it in the
   transmitter, not here.
4. The arm switch may not be on the test channel.

What stays: during the 10 s window at start-up, moving CH6 up **does** spin the motors. That is
the test. ALT_HOLD (about 1500) may do it or not, by a few us. So: props off, CH6 all
the way up. The motor test from the app does not use CH6.

### Unstable flight: the proposal (rule 15, `unstable_action`, off)
Nav leans 15 deg at most and a full stick asks for 30. So 45 deg for 0.5 s while nav flies
means that something is wrong, perhaps the position loop itself (wrong heading, wrong sign).
The rule takes that loop away. It never acts against the pilot and never stops the motors.
The **warning** is always on. Switch the action on only after logs show no false warning.

### Decisions
**Confirmed by the user:**
1. **RTL also needs home.**
2. **Radio or GPS lost while landing: it goes on landing.**
3. **Abort without a barometer: FAILSAFE_DESCENT.** That blind descent is being changed on
   `agent/rc-failsafe` so that it must not climb, see section 7. A stick takes over.
4. **RTL switched off with CH7 still on: no mission.** CH6 decides. CH7 must go off and on.

**Mine, please check:**
5. **GPS lost in RTL with the radio back, nobody at the sticks: ALT_HOLD**, as you wrote. It
   then hovers and drifts until somebody acts (warning `TAKE_OVER`).
6. **0.5 s wait** for a returned radio, against switching back and forth on a bad link.
7. A stick gives STABILISE, not ALT_HOLD, as in nav. The pilot then also has the height.
8. **RTL switched off and the CH6 mode not available:** what is safest? RTL needs position and
   height, so POS_HOLD is possible in the air. Only ground contact rules it out; then LAND, not
   STABILISE, which would give the pilot the throttle while the drone touches the ground.
9. **RTL by switch also works out of LAND and FAILSAFE_DESCENT.** A command from the ground cannot.
10. Switches moved while the radio was away: CH6, and CH7 or CH8 switched *off*, count 0.5 s after
   it returns. Switched *on* does not count.

## 4. The three most important lines of code
```c
(void)(rule_stop(m, in) || rule_radio(m, in, have) || rule_takeover(m, in) || ...
```
The order **is** the priority, and at most one rule acts per tick.
```c
uint8_t lost = NEEDS[m->out.mode] & KEEPS & (uint8_t)~have;
```
One table for starting and for staying: they cannot contradict each other.
```c
m->cmd_waits = (uint8_t)((m->cmd_waits | (held & ~m->cmd_seen)) & held);
```
Only a *new* command counts. Otherwise a stuck abort button would lock the pilot out.

## 5. What I tried that did not work
- My limit "3 changes, then it settles" failed: it counted the pilot's own switch flip. It
  now counts only changes that nobody asked for (at most MISSION, RTL, LAND, FAILSAFE).
- Of 54 planted bugs one was not noticed: a switch flip that does not count as "the pilot is
  back". I added a test; now it is.
- My first connection code called `fs_start()` again on every tick.
- Switches, found by the tests: a stick moved within the first 0.1 s of a flip used the switch
  up, and RTL never came. Found by reading: CH6 and CH7 moved together, MISSION refused, and
  the move of CH6 was lost, even to STABILISE.
- My first version went on with the mission when RTL was switched off. You did not want that.
- Of 46 bugs planted in the switch module 6 were not noticed at first: 2 were in code that did
  nothing (removed), for 4 I added tests.

## 6. Tested (laptop only)
`make clean && make && make test-host` (run as parallel jobs): all pass. 35 warnings before and
after, none in the new files. RAM 168,544 B before **and** after: nothing calls the module, so the
linker drops it. Connected: about 4.8 KB for the modes and
2.9 KB for the switches, and 208 B of state. No float, no division.

`test_modes`, 7 s, with the memory and overflow checks on:
- **Every input in every situation: 157,286,400 single steps, 0 rule broken.** All 12 on/off
  inputs with radio, switches, sensors and commands, 5 switch positions, 4 stick cases, 2 battery states;
  from 7 modes with every combination of the internal timers at zero and full.
- **Why this is a proof and not a sample:** the start situations include more than can really
  happen. If a rule holds after one step from all of them, it holds after any number of steps.
- **No dead end.** From every mode, with any inputs held: it settles; without radio it is
  coming down and stops 1 s after ground contact, even with every sensor and nav dead; with
  radio one stick or switch movement gives STABILISE and the arm switch stops the motors.
- **No fast switching.** Sensors flickering every 2 ms to 2 s: at most 3 changes in a whole
  flight. The radio flickering as well: at most 3 in any second.
- The complete list of mode changes is compared with a table: none extra, none missing.
- 54 deliberate bugs in `modes.c`: all noticed (before RTL became a switch position; not repeated,
  8 new ones for the changes since then were).

`test_mode_switch`, 7 s: channel values in, flight mode out, both real modules together.
- **Any three switch moves in a row:** 27,648 sequences: all 12 positions of CH6, CH7, CH8, with
  altitude, position, home and mission each there or not. The mode is the expected one every time.
- **Failsafe:** 5,184 cases: all positions before, during and after losing radio, GPS or barometer.
  No mission starts without CH7 off and on again.
- **RTL switched off with CH7 on:** every CH6 position, CH7 switched on before RTL or during it.
- **Arming:** all 24 positions with CH5, for 8 channels, 6 channels and a 2-position CH6.
- Channel values from 0 to 4095, other channels and directions, 15 wrong settings refused.
- **Motor test:** for every setting tried that is accepted, arming is only possible with CH6 at or
  below 1500.
- 100 random flights of 100 s with noise, bad values and failing sensors: 116 missions, all
  asked for.
- 52 deliberate bugs: all noticed.

What the proof does **not** cover: whether the inputs are true, whether the part that flies the
mode does it well, and the wiring. Tilt, LOW and UNKNOWN battery and the two optional rules have single tests.

## 7. NOT tested, or uncertain
- **Nothing was run on the board, in the simulator, or together with nav.** The code below
  compiles against the headers of `agent/nav` (`9696182`) and `agent/battery`; it was not run.
- **"Safe exit" ends where `fs_descent` ends.** This branch still has the **old** one: blind it
  can climb, and it stops the motors after 60 s. The new one is on `agent/rc-failsafe`
  (`3ec10fd`, read at `9f6e483`), not merged here. By its note, simulator only:
  - **Blind it does not climb** if the learned hover is up to 30% wrong (0.01 m in 2160 runs).
    Lost while climbing it coasts up (2 m from 2 m/s); learned 80% too high it still climbs.
  - **The 15 s limit is for the blind descent only. With a barometer it is still 60 s**
    (`BLIND_MAX_MS`, `MAX_TIME_MS`). Blind from 30 m takes at most 7 s. With a barometer the
    motors can still stop in the air from above about 30 m; step 4 avoids that.
  - It lands harder: about 6 m/s from 5 m.
  - It also refuses to arm without a working barometer (`ORCH_ARM_NEEDS_BARO`). `modes.c` does not
    ask for one itself.
- **Switches:** no real transmitter was used. Whether CH7 and CH8 arrive, and the real middle value
  of CH6, must be seen on the bench. The bench found 1120 / 2000 for CH6 (`NOTE_failsafe.md` 6h).
- The arm channel is also fixed as CH5 above 1500 in `preflight.c`, `gcs_link.c` and
  `orchestrator.c`. **Do not move or reverse the arm switch** in the settings without changing those.
- A wrong `on_ground` = true in the air plus a lost radio stops the motors after 1 s. Today it
  does so at once.
- Losing altitude in RTL or POS_HOLD gives the pilot the throttle at once. Without the smooth
  handover (step 6) that is a jump, or a fall if the stick is down.
- Time per tick was not measured. The limits (45 deg, 0.5 s, ...) are my choice.

### Connection steps for `orchestrator.c`
First merge and connect heading, `pos_est`, battery and nav, each with its own note. Then:

1. In `g_orch`: `modes_t modes; modes_output_t mode_out; bool nav_accepted, nav_failed;`.
   In `orchestrator_init()`: `modes_default_config()`, `modes_init()`.
2. `rc_service()` stores sticks and switches in their own fields. It no longer starts anything
   itself: remove `fs_start()` and the change of altitude hold from it. **Keep** its direct
   disarm on arm switch off, and on radio loss on the ground. Two ways to stop are good.
3. **Switches.** Add `mode_switch_t sw; mode_switch_output_t sw_out;`. In `orchestrator_init()`:
   `mode_switch_default_config(&cfg, 8)`, `mode_switch_init()`; if that is false, report it.
   Every tick, just before `modes_update()`, also while the radio is lost:
```c
uint16_t us[MODE_SWITCH_CHANNELS];
for (uint8_t ch = 0; ch < MODE_SWITCH_CHANNELS; ch++)
    us[ch] = ibus_read_channel(ch);
mode_switch_update(&g_orch.sw, us, now_ms, link, armed, &g_orch.mode_out, &g_orch.sw_out);
in.arm_switch  = g_orch.sw_out.arm_switch;
in.mode_switch = g_orch.sw_out.mode_switch;
in.switches_ok = g_orch.sw_out.switches_ok;
```
   In `rc_service()` arm on `sw = raw_ch5_on && g_orch.sw_out.arm_switch`, not on the raw value:
   otherwise it arms 0.1 s before `arm_switch` is true, and `modes.c` stops the motors
   again. The disarm on raw CH5 off stays as it is. Remove the altitude hold on AUX2.
4. Every tick, armed or not, after `rc_service()` and **before** `nav_update()`:
```c
in.position_ok = g_orch.nav_out.gps_ok;         /* nav has checked the age */
in.heading_ok  = g_orch.nav_out.heading_ok;
in.altitude_ok = g_orch.nav_out.altitude_ok;
in.home_ok     = g_orch.nav_out.home_ok;
in.nav_failed  = g_orch.nav_failed;
in.on_ground   = !g_orch.airborne && !fs_descent_flying(&g_orch.fs);
in.battery     = in.armed && !batt.voltage_valid ? MODE_BATT_UNKNOWN : (mode_battery_t)batt.state;
flight_mode_t was = g_orch.mode_out.mode;
modes_update(&g_orch.modes, &in, &g_orch.mode_out);
flight_mode_t mode = g_orch.mode_out.mode;
if (mode != was)
    g_orch.nav_accepted = false;
if (!g_orch.nav_accepted && !fs_descent_active(&g_orch.fs))
    g_orch.nav_accepted = ask_nav(mode) == NAV_OK;  /* nav may refuse for one tick */
```
   `ask_nav`: POS_HOLD `nav_hold`, MISSION `nav_mission`, RTL `nav_rtl`, LAND **and
   FAILSAFE_DESCENT** `nav_land`, STABILISE and ALT_HOLD `nav_release` (always OK).
   With a barometer `nav_land` goes down at 1 m/s and uses `fs_descent` only near the
   ground, which avoids its 60 s limit. Without one, the blind descent has 15 s.
   Merge `agent/rc-failsafe` first and do the four changes of its note, 6g, in nav.
5. After `nav_update()`:
```c
g_orch.nav_failed = NAV_FOR[mode] != NAV_OFF &&     /* table: mode -> nav_mode_t */
                    (!g_orch.nav_accepted || g_orch.nav_out.mode != NAV_FOR[mode]);
if (mode == MODE_FAILSAFE_DESCENT && g_orch.nav_failed && !fs_descent_active(&g_orch.fs))
    fs_start(now);                                  /* nav cannot: the old way */
```
   While `g_orch.fs` is active, ignore the outputs of nav.
6. **Never give the pilot the throttle at once.** After nav: as long as `nav_out.use_throttle`
   is true, use that throttle, and only then engage `alt_hold` for ALT_HOLD. After `fs_start()`:
   `fs_descent_stick_matches()`, as today.
7. `stop_motors`: `set_state(ORCH_STATE_DISARMED)`, as `fs_service()` does.
8. Arming: in `orchestrator_request_arm()`, **after** the existing checks, refuse if
   `mode_out.arm != MODE_ARM_OK`. Do not remove the existing checks, nor the early return when ARMED.
9. **Only one may decide.** `nav.c` has its own radio rule and stick takeover:
   - Give nav `stick_valid = radio_ok && modes.radio_ms >= MODES_RADIO_MS`. Otherwise it lets go
     0.5 s earlier than this module, which would then see a failed RTL and land.
   - By nav's rule, radio loss in hand flight without altitude hold is not RTL. By yours here it is.
     Step 4 asks nav for RTL first. Test this. Do not follow step 6 of `NOTE_nav.md` as well.
   - Do not build part B of `NOTE_battery.md` a second time: it is rule 16.
10. Commands (`cmd_*`) must stay true until the mode changes or the operator withdraws them.
11. Send every change of mode, reason and warning as an event. No console print while armed.

**Before the first flight:** add the seven modes to the simulator and lose the radio, GPS and
barometer in each. Then on the board, props OFF, done by the user:
1. Log only (do not act on the output). Loop time, then every switch position: the values of CH5 to
   CH8, the mode, and that arming is refused in every position but the start position.
2. Transmitter off, GPS unplugged, compass unplugged: mode and reason must match section 3.
3. Arm switch off in every mode you can reach: motors stop at once.

## 8. Four questions for you
1. GPS flickers ten times a second in POS_HOLD. Which modes do you see, and why does the module
   need no timer for this?
2. Why is "arming allowed" always true while the drone is armed?
3. The radio returns during RTL and nobody touches the sticks. Why does it not go back to
   POS_HOLD, although the switch still says so?
4. The radio was lost during a mission and is back; CH7 is still on. Why does switching CH8 on and
   off not bring the mission back?
