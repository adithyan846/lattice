# Note: battery monitor (4S 4200 mAh)

**Branch / last commit:** `agent/battery`, three code commits, then this note
**Status:** host-tested, waiting for a board test. Not connected to the flight loop.

> **Never more than 3.3 V on an ADC pin.** That is the chip's supply (TI SBAS473F,
> table 6.3); damage above supply + 0.3 V (6.1). The 4.096 V range does not raise it.
>
> **Divider for 16.8 V:** at least 16.8 / 3.3 = **5.1 : 1**. Use **56k (to battery +) and
> 10k (to GND), 1 %, plus 100 nF across the 10k: ratio 6.6**. 16.8 V gives 2.55 V at
> the pin; 3.3 V is reached only at 21.8 V. If the 10k breaks off, the 56k limits the
> pin current to about 0.25 mA (limit 10 mA), but the pin is then over voltage.

## 1. The problem, in two sentences
The firmware cannot see the pack, so it cannot warn before the pack is empty. The ADC
sits on a slow I2C bus, and one normal reading would use up most of a 2 ms tick.

## 2. The idea behind it
- **State machine instead of waiting:** each tick looks at the bus once and does one step.
- **Low-pass filter + hold time:** a throttle punch is short, an empty pack is not.
- **Latch:** the state only gets worse. An empty pack recovers when the motors stop, and
  must not read OK again.

### Which chip, and how sure
| Fact | Source |
|---|---|
| "I2C ADC IC" U9 on I2C2; inputs on J10 pins 2, 4, 6, 8 | ARIES v3.0 datasheet, pin table |
| I2C2 at 0x10001000 | THEJAS32 datasheet, memory map; SDK `i2c.h` (`I2C_ADC 8`) |
| ADS1015, address 0x48 | ARIES Arduino core, `wiring_analog.cpp`; U9 pin numbers match TI's |

No C-DAC document names the part. The driver reads its settings back and rejects a chip
that answers differently.

## 3. What changed
- `platform/thejas32/adc_bus.c`, `hal/include/hal_adc_bus.h`: non-blocking I2C2.
- `devices/ads1015/`: driver. 20 readings/s; retries every 1 s after faults.
- `control/battery.c/.h`: voltage, current, percent, state.
- `tests/battery_adc.c`: bench program. `tests/host/test_battery.c`, `test_ads1015.c`.
- `Makefile`, `tests/host/Makefile`, `tests/README.md`: new files listed.

| Setting (`battery_config_t`) | Default |
|---|---|
| `divider_ratio` | 6.6 |
| LOW | under 14.0 V (3.5 V per cell) for 5 s, or 20 % left by used charge |
| CRITICAL | under 13.2 V (3.3 V per cell) for 3 s |
| no usable reading for 1 s | UNKNOWN (a LOW or CRITICAL is kept) |
| current sensor | off; needs `amps_per_volt` and `current_zero_mv` |

The state clears with `battery_reset()`, or when the pack is unplugged for 2 s while
**disarmed** and the board stays on USB.

### How to connect it (orchestrator.c was not edited)
1. In `g_orch`: `ads1015_t adc; battery_t batt;`
2. In `orchestrator_init()`:
```c
battery_config_t c;
battery_default_config(&c);
(void)battery_init(&g_orch.batt, &c);
(void)ads1015_init(&g_orch.adc, 0x01, hal_time_us());   /* 0x03 with current */
```
3. In `orchestrator_tick()`, next to `compass_service(now_us)`, armed or not:
```c
battery_input_t in = { .armed = g_orch.state == ORCH_STATE_ARMED };
ads1015_poll(&g_orch.adc, now_us);
in.volt_new = ads1015_take(&g_orch.adc, 0, &in.volt_pin_mv);
in.curr_new = ads1015_take(&g_orch.adc, 1, &in.curr_pin_mv);
battery_update(&g_orch.batt, &in, (uint32_t)hal_time_ms());
```
4. Setting: add `BATT_DIVIDER` to `params.c` (3 decimals, 1000..30000, disarmed only) with
   get/set functions that use `battery_set_config()`. `test_params.c` and
   `test_tune_link.c` expect 30 parameters: that becomes 31 (32 with `BATT_ACTION`, part B).
5. MAVLink: fill the three battery fields in `mavlink_out.c` (now "unknown").

### Agreed behaviour (user, 2026-12-29)

**Part A: connect now. Nothing here changes a flight already in the air.**

| State | Warning | Arming |
|---|---|---|
| UNKNOWN | warning, once per change and at each arming | allowed: the sensor is not fitted yet |
| LOW | warning, once | allowed |
| CRITICAL | strong warning (`EV_CRITICAL`), repeated every 10 s | **refused** |

1. Add `EV_BATTERY` at the **end** of `ev_code_t` (aux: state, value: pack mV) and
   `EV_ARM_BATTERY` at the end of `ev_arm_reason_t`. Add the texts to `tune_proto.py`.
   Events only: a console print blocks, and blocking is forbidden while armed.
2. Refuse in `orchestrator_request_arm()`, after the tilt check. That function returns early
   when already ARMED, so a CRITICAL in flight cannot disarm. Keep it that way.
   Side effect: switched off in the air by mistake, it cannot be armed again on CRITICAL.
3. No warning in the first 3 s after boot: the state is UNKNOWN until readings arrive.
4. Tests: every state x (disarmed, armed on the ground, flying). In flight, throttle,
   setpoints and state must be identical with the battery at OK and at CRITICAL.

**Part B: automatic action. Build later, behind one setting that is OFF by default.**

Setting `BATT_ACTION` in `params.c`: 0 = off (default), 1 = on. Change only while disarmed.

| State, setting on | In the air |
|---|---|
| UNKNOWN | warning only, never an action |
| LOW | warning only |
| CRITICAL | return to launch if the position is valid, otherwise a controlled landing |

Needs `control/nav.c` (branch `agent/nav`), `pos_est` and the heading connected and flown
first. See the connection steps in `NOTE_nav.md`. The order each tick, after `nav_update()`:
```c
if (action_on && !tried_ok && armed && st.state == BATTERY_CRITICAL && st.voltage_valid
    && nav_out.mode != NAV_RTL && nav_out.mode != NAV_LAND      /* already coming down */
    && !fs_descent_active(&g_orch.fs)) {        /* link-loss descent: leave it */
    nav_result_t r = nav_rtl(&nav);
    if (r == NAV_ERR_GPS || r == NAV_ERR_HEADING || r == NAV_ERR_ALTITUDE || r == NAV_ERR_HOME)
        r = nav_land(&nav);                     /* no valid position: land here */
    tried_ok = (r == NAV_OK);                   /* cleared only when disarmed */
}
```
- **"Position valid" is what `nav_rtl()` accepts:** GPS under 1 s old, heading, height and
  a home stored at arming. Do not use `pos_est`'s own flag: it stays valid for 2 s.
- **One action per flight.** If the pilot takes over with the sticks, it never starts again.
- `NAV_ERR_STICKS`: the pilot is steering. Nothing happens, and it is asked again next tick,
  so it starts when the roll and pitch sticks are centred. `NAV_ERR_NOT_FLYING`: do nothing.
- A return or landing that already runs is left alone. A mission or hold is replaced.
- The arm switch stays the kill switch.
- If GPS is lost on the way home, nav lands by itself.

**Part B may be turned on only after all of this, on the real drone:**

| Check | Result, date |
|---|---|
| Pack voltage in telemetry within 0.1 V of a multimeter **at the pack**: full, half, about 14 V | |
| The same with motors running, drone tied down (user only) | |
| Several flights logged with the setting off: no false LOW or CRITICAL | |
| Sag in hover and in punches fits the 14.0 V and 13.2 V limits | |
| `nav_rtl()` and `nav_land()` flown on command, with a full pack | |

The code helps to keep this rule: refuse `BATT_ACTION` = 1 while there is no valid voltage,
and set it back to 0 when `BATT_DIVIDER` changes. Loading saved parameters also writes
`BATT_DIVIDER`; that must not clear a saved `BATT_ACTION`. Test all three, and the default 0.

**Known risks to solve before turning it on:**
- The return first **climbs to 15 m** (`rtl_alt_cm`). On an empty pack that costs energy.
  Test that a return from the usual distance fits into what is left at 13.2 V.
- Landing without a position drifts with the wind: up to 220 m in 6 m/s wind (`NOTE_nav.md`).
- CRITICAL needs 3 s under the limit plus the filter. A pack that collapses faster is too
  quick for it. The pilot should land on LOW.

## 4. The three most important lines of code
```c
if (!step_ready(rd(REG_SR0), age_us))      /* adc_bus.c: look once ... */
```
...and return `-EAGAIN`. The normal driver has a `for` loop here.
```c
if (s > b->latched)                        /* battery.c: only gets worse */
```
```c
out->state = (b->valid || b->latched > BATTERY_OK) ? b->latched : BATTERY_UNKNOWN;
```
Without a sensor the answer is never OK.

## 5. What I tried that did not work
Percent from a plain 5 s average: a test with repeated punches pulled it down each time.
It now skips a drop of over 0.1 V per cell until that has lasted 5 s.

## 6. Tested
- `make clean && make && make test-host`: all pass, no warnings in the new files.
- `test_battery` (21 tests), `test_ads1015` (10, with a fake bus and chip): at most
  5 register accesses per tick. 15 bugs planted on purpose: all caught.
- Size before = after: 121392 text, 896 data, 46256 bss, because nothing calls the code
  yet. Connecting it adds up to about 6.3 KB code and 0.3 KB data.

## 7. NOT tested on the board, or uncertain
- Chip type, address, and that its supply is 3.3 V (step 1 measures it).
- **The bus pausing about 2 ms between bytes.** The vendor code never pauses so long.
- Time per poll in microseconds. The percent curve is a typical LiPo, not this pack.
- LOW / CRITICAL limits: check against the real sag in hover.
- An ADC pin with nothing connected floats and can show any voltage, even a good one.

### Safe bench test
Props off. ESCs and motors not connected. **Never connect 4S to VIN (7-12 V).**
1. USB only, nothing on J10. Run `make flash TEST=battery_adc`, then `make monitor`.
   Expect two `[PASS]` lines for the ADC. Measure 3.3 V between U9 pins 8 and 3.
   If it differs, stop. Note `poll max`.
2. Wire J10 pin 2 to GND (J9 pin 8): ADC0 near 0 mV, state UNKNOWN.
3. One 1.5 V AA cell, minus to GND, plus to J10 pin 2 through 10k: ADC0 within
   20 mV of the multimeter.
4. Build the divider **away from the board**. Feed it 16.8 V from a bench supply limited
   to 50 mA. The middle must read 2.5 to 2.6 V. Over 3.0 V: stop.
5. Board powered by USB first (an unpowered ADC must not see voltage). Supply off. Connect GND first, then the middle to J10 pin 2. Supply on, 16.8 V:
   `pack` within 0.2 V of the multimeter, state OK.
   True ratio = supply volts / pin volts: put it in `divider_ratio`.
6. Lower to 13.8 V: LOW after 6 to 7 s. 12.8 V: CRITICAL after about 4 s. Back to 16.8 V:
   stays CRITICAL. Supply off for 5 s, then on: OK. Dip to 13 V for 1 s: nothing.
7. Pull the wire off J10 and ground the pin: UNKNOWN within 2 s.
8. Only then the real pack, through a 1 A fuse, divider only. USB on first, then GND, then +.

## 8. Three questions for you
1. Why does 3.3 V limit the pin although the ADC range is 4.096 V?
2. Why is a pack that recovers to 15 V after landing still CRITICAL?
3. Why may the used charge raise LOW but not CRITICAL?
