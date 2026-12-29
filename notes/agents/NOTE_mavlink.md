# Note: MAVLink v2 telemetry for Mission Planner

**Branch / last code commit:** `agent/mavlink` / `bbb619d`
**Status:** waiting for a board test. Nothing here has run on the ARIES or the ESP32.

## 1. The problem, in two sentences
Mission Planner speaks MAVLink, and our board only spoke its own tuner protocol.
Also, the GPS search changed the speed of the serial port that the ESP32 uses, so the Wi-Fi link died during the self-test.

## 2. The idea behind the fix
- **One owner per port.** UART2 is the ESP32's. `make GPS_ON_UART2=1` gives it to the GPS instead, with no ESP32 link.
- **Encapsulation.** Each MAVLink packet travels inside one tuner frame (type `0x05`). The ESP32 unwraps it to UDP 14550.
- **Request to send.** The board sends MAVLink only while the ESP32 asks (`0x8D`, every second), so old ESP32 firmware sees no change.
- **Rate limiting and priority.** At most one packet per loop pass, and only when 16 bytes or fewer wait in the UART2 queue. A message that has to wait is not stored; the next one is newer.
- **View only.** The ESP32 throws away everything Mission Planner sends.

| Message | Rate | Notes |
|---|---|---|
| HEARTBEAT | 1 Hz | quadrotor, **generic** autopilot |
| SYS_STATUS | 1 Hz | sensor health, loop load; battery "unknown" |
| ATTITUDE | 10 Hz | see the yaw warning in section 7 |
| GLOBAL_POSITION_INT | 2 Hz | only with a good 3D fix under 1 s old; **never sent in the normal build**, because GPS is off |
| STATUSTEXT | per event, max 5/s | texts in `event_text()` |

## 3. What changed
- `board.h`, `gps.c/.h`, `preflight.c`, `Makefile`: UART2 has one owner; the self-test prints "GPS off (UART2 used by ESP32)". Commit `081e33a`.
- `orchestrator.c`: one line, no GPS retry every 15 s when GPS is off. Commit `bbb619d`. These two commits contain no MAVLink and can go to `main` first (section 9).
- `third_party/mavlink/`: official headers, `c_library_v2` commit `17d42c3`, unmodified. Only what we use (about 300 KB). `COPYING` is from the matching `mavlink/mavlink` revision.
- `app/src/mavlink_out.c/.h`: builds the messages, integers only.
- `app/src/tune_link.c/.h`: carries them. Parameter list and event replay now wait when the queue is 3/4 full.
- `lattice_esp32.ino` (v1.3): UDP 14550. MAVLink is not logged and not sent to the Tuner app.
- `tests/host/`: `test_preflight_uart2.c`, `test_mavlink.c`, `test_mavlink_decode.py` (pymavlink), and a fake UART with a real queue.

## 4. The three most important lines of code
```c
hal_uart_tx_pending(TL_UART_ESP) > TL_MAVLINK_QUEUE)  return;
```
MAVLink goes last: with anything more than 16 bytes waiting, it is skipped.
```c
f[0] = rad_from_deg(st.roll_deg);
```
Degrees in Q16.16 times an integer pi/180, then the sign, exponent and mantissa bits of a float are put together with shifts. No float is ever calculated.
```c
g.mavlink_ms = g.port[P_ESP].last_rx_ms;
```
Uses the pass's own time. A new clock read could be 1 ms later than `now_ms`; the unsigned subtraction would wrap to 4 billion ms and look like a time-out.

## 5. What I tried that did not work
- My first version did a new clock read there (the bug above). The old fakes hid it because their clock stood still during a pass.
- Limiting MAVLink alone was not enough. At 250 Hz samples the queue already overflowed when the ESP32 opened a log, even without MAVLink (5 samples in 4 s). That is why the parameter list and events now wait. **At 100 Hz, the rate our ESP32 asks for, nothing was lost before either**, so this only helps if the rate is raised.
- The library's packet signing added 1.8 KB. We do not use it, so it is switched off.

## 6. Tested (laptop only)
| Command | Result |
|---|---|
| `make` | builds, no new warnings; also with `GPS_ON_UART2=1` |
| `make test-host` | 10 C programs, 0 failed; 12 pymavlink tests and 19 tuner tests passed |
| `make esp32-build` | compiles (39 % of flash) |

- **UART2 after 60 s:** the real `orchestrator.c` runs 60 s disarmed in the host test. UART2 stays at 250000 baud, the link talks every second, 0 GPS retries (4 without the fix).
- **RAM:** 145,808 -> 155,472 bytes (+9,664) of 253,952.
- **Priority:** 4 s at 250 Hz with two log openings: 1000 samples with and without MAVLink, 0 dropped. On an overloaded link, 0 MAVLink packets were sent.
- **Loop time:** the board code in an RV32 instruction simulator needs 5,000 to 12,000 instructions in a pass that sends MAVLink, against about 800 to 1,500 in an idle pass. **Estimate:** 0.05 to 0.12 ms of the 2 ms at one instruction per clock. The real chip is slower than that by an unknown factor. About 14 passes per second send something.
- **UART2 load:** about 0.8 KB/s of 25 KB/s (calculated).
- I broke the code on purpose in several ways (time stamp, queue limits, degree constant, GPS on UART2); a test failed each time.

## 7. NOT tested, or uncertain
**NOT tested on the board:** everything, including the UART2 fix, real loop time, the ESP32 bridge and Mission Planner itself.

**No parameters (from Mission Planner's source, not tried).** It connects after two heartbeats, then opens "Getting Params". We never answer and I found no time-out: it asks again about every 4 s until you press **Cancel**. After Cancel it should go on connected, with empty parameter pages. Ticking **Config > Planner > "Params Download in BackGround"** should avoid the window. As a generic autopilot it may show an unknown or wrong flight mode, and firmware-specific pages will not work. Arm, mode and mission buttons do nothing.

**Yaw is not reliable.** It is the raw compass heading: not calibrated, not corrected for tilt, and disturbed by motor current. Without a compass it is 0, which looks like north. Do not judge heading or yaw drift from it.

**Roll and pitch are the flight filter's estimate**, not the truth. `ORCH_ATT_ALPHA` is 0.98, so it follows the accelerometer within about 0.1 s. The yaw investigation (`NOTE_yaw.md` on `agent/yaw`) thinks it can read too level in flight.

**Other limits**
- The host tests print "left shift of negative value" for `orchestrator.c:425` (`milli_to_fix16`). That line is older than this branch, and the test passes; GCC defines the result, the C standard does not. Not changed.
- Events sent before Mission Planner connects are not shown there (the Tuner app has them).
- Some phone hotspots block broadcast. Then use Mission Planner's **UDPCl** with the ESP32's address and port 14550.
- Anyone on the same Wi-Fi can view the telemetry.
- `agent/rc-failsafe` edits `orchestrator.c`, `tune_link.c`, `events.h` and `preflight.c`. Its new events will show as "Event 26: ..." until texts are added.
- `make test-host` does not rebuild when only firmware files change. Delete `build/host-tests` first (`agent/rc-failsafe` fixes this).

**Safe test steps, props off, you do the flashing**
1. Flash the ARIES and the ESP32 (v1.3). The self-test must say "GPS off (UART2 used by ESP32)".
2. Tuner app over Wi-Fi: live graphs, a parameter change, and a log download must work as before.
3. Mission Planner on the same Wi-Fi: choose **UDP**, port 14550, Connect. Tilt the frame: right side down = roll right, nose up = pitch up.
4. Compare tick and late times in the Tuner app with Mission Planner open and closed. Watch for "Loop overrun" and "Link dropped samples".
5. Press Arm in Mission Planner: nothing may happen.
6. Arm with the transmitter, still without props, and repeat step 4.

## 8. Three questions for you
1. Why is a late ATTITUDE message thrown away, but a late event kept for the next pass?
2. The test clock used to stand still inside a loop pass. Which bug did that hide, and why?
3. What two things stop Mission Planner's Arm button from starting the motors?

## 9. Merging: what goes where
**UART2 fix to `main` first.** Tested on `origin/main` (`bae69c1`) in a temporary worktree, without the MAVLink commits: `make` (145,856 bytes of RAM), `make GPS_ON_UART2=1` and `make test-host` all pass. Take `081e33a` **as it is** (same hash), then cherry-pick `bbb619d`. Then `agent/mavlink` merges later without conflicts. If both are cherry-picked, the later merge conflicts.

**Lost samples: `60cd0c5` here and `agent/log-gaps` are two different problems.**

| | `60cd0c5` (this branch) | `agent/log-gaps` (`51860bc`, `fcafc4c`) |
|---|---|---|
| Where | send queue on the ARIES, `tune_link.c` | the ESP32 logger and the log checker |
| Problem | a few samples lost when a log opens, at 250 Hz only | gaps of seconds in real flight logs |
| State | fixed, laptop test only | measures the cause; no fix yet |

They fit together: its `tx_drop` counter shows whether the ARIES dropped samples. Both branches edit only one common file, `lattice_esp32.ino`. A trial merge outside git had no conflicts and compiled. Nothing was merged.
