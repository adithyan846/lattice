# Note: flight modes, one place that decides

**Branch / last commit:** `agent/modes`, module `c3c0d68`, tests after it, then this note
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
| 9 | RTL command | the four pilot modes | RTL if valid, else refused |
| | | LAND, FAILSAFE | refused: only the pilot ends a landing |
| 10 | Position or heading lost | POS_HOLD, MISSION, RTL | radio works: ALT_HOLD, else FAILSAFE |
| 11 | Altitude lost | ALT_HOLD, POS_HOLD, MISSION, RTL | STABILISE; FAILSAFE if there is no radio, or nobody has touched the sticks since it came back |
| | | LAND | FAILSAFE |
| 12 | Mission no longer valid | MISSION | POS_HOLD |
| 13 | `nav_failed` (after 0.2 s) | MISSION | RTL if valid, else ALT_HOLD |
| | | POS_HOLD / RTL / LAND | ALT_HOLD / LAND / FAILSAFE |
| 14 | Switch to ALT_HOLD, POS_HOLD, MISSION (0.1 s stable) | any | that mode if valid, else refused, stays |
| 15 | *off:* tilt over 45 deg for 0.5 s | POS_HOLD, MISSION, RTL | as 10 |
| | | LAND | FAILSAFE |
| 16 | *off:* battery CRITICAL, once per flight | the four pilot modes | RTL, else LAND; if GPS is lost on the way: LAND |

- A request with sticks not centred **waits** (warning `CENTRE_STICKS`) while it is held.
- After a lost radio returns, it must be stable for **0.5 s** before 5, 6 and 14 count and
  before "radio works" is true in 10 and 11. The arm switch does not wait.
- **Arming allowed:** radio stable 0.5 s, throttle zero, tilt under 25 deg, battery not
  CRITICAL, no command held. While armed the answer is always "allowed": it can never disarm.

### Unstable flight: the proposal (rule 15, `unstable_action`, off)
Nav leans 15 deg at most and a full stick asks for 30. So 45 deg for 0.5 s while nav flies
means that something is wrong, perhaps the position loop itself (wrong heading, wrong sign).
The rule takes that loop away. It never acts against the pilot and never stops the motors.
The **warning** is always on. Switch the action on only after logs show no false warning.

### Decisions I made; please check them
1. **RTL also needs home.** You named position, heading and altitude. Without home there is
   nowhere to return to, and nav refuses.
2. **Radio or GPS lost while landing: it goes on landing.** Read literally, your rules would
   turn an aborted flight back into RTL or ALT_HOLD.
3. **Abort without a barometer: FAILSAFE_DESCENT**, although that blind descent can climb
   (`NOTE_failsafe.md` 6d). An abort that does nothing seemed worse. A stick takes over.
4. **GPS lost in RTL with the radio back, nobody at the sticks: ALT_HOLD**, as you wrote. It
   then hovers and drifts until somebody acts (warning `TAKE_OVER`).
5. **0.5 s wait** for a returned radio, against switching back and forth on a bad link.
6. A stick gives STABILISE, not ALT_HOLD, as in nav. The pilot then also has the height.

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

## 6. Tested (laptop only)
`make clean && make && make test-host` (run as parallel jobs): all pass. 35 warnings before and
after, none in the new files. RAM 168,544 B before **and** after: nothing calls the module, so the
linker drops it. Connected: about 4.6 KB of code and 80 B of state. No float, no division.

`test_modes`, 5 s, with the memory and overflow checks on:
- **Every input in every situation: 100,663,296 single steps, 0 rule broken.** All 12 on/off
  inputs with radio, switches, sensors and commands, 4 switch positions, 4 stick cases, 2 battery states;
  from 7 modes with every combination of the internal timers at zero and full.
- **Why this is a proof and not a sample:** the start situations include more than can really
  happen. If a rule holds after one step from all of them, it holds after any number of steps.
- **No dead end.** From every mode, with any inputs held: it settles; without radio it is
  coming down and stops 1 s after ground contact, even with every sensor and nav dead; with
  radio one stick or switch movement gives STABILISE and the arm switch stops the motors.
- **No fast switching.** Sensors flickering every 2 ms to 2 s: at most 3 changes in a whole
  flight. The radio flickering as well: at most 3 in any second.
- The complete list of mode changes is compared with a table: none extra, none missing.
- 54 deliberate bugs in `modes.c`: all noticed.

What the proof does **not** cover: whether the inputs are true, whether the part that flies the
mode does it well, and the wiring. Tilt, LOW and UNKNOWN battery and the two optional rules have single tests.

## 7. NOT tested, or uncertain
- **Nothing was run on the board, in the simulator, or together with nav.** The code below
  compiles against the headers of `agent/nav` (`9696182`) and `agent/battery`; it was not run.
- **"Safe exit" ends where `fs_descent` ends.** Without a barometer it lands hard, can climb
  if the learned hover is wrong, and stops the motors after 60 s, which is **in the air** if it
  started above about 30 m.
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
3. The mode switch needs three or four positions. Today AUX2 has two (altitude hold). **You
   decide the channels.** A position without a mode of its own must give STABILISE.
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
   ground, which avoids the 60 s limit.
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
1. Log only (do not act on the output). Loop time, then every switch position.
2. Transmitter off, GPS unplugged, compass unplugged: mode and reason must match section 3.
3. Arm switch off in every mode you can reach: motors stop at once.

## 8. Three questions for you
1. GPS flickers ten times a second in POS_HOLD. Which modes do you see, and why does the module
   need no timer for this?
2. Why is "arming allowed" always true while the drone is armed?
3. The radio returns during RTL and nobody touches the sticks. Why does it not go back to
   POS_HOLD, although the switch still says so?
