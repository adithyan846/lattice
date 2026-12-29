# NOTE: agent/comms, MAVLink over a telemetry radio

**Branch / last code commit:** `agent/comms` / `f5d032a`. **Status:** done on the laptop. NOT tested on the board, with a radio, or with a real ground station program.

## 1. The problem
The ESP32 is not allowed in the competition, but we need mission upload, live telemetry, battery and mission progress on a laptop. A plain radio at 57600 baud loses packets, and only one side can talk at a time.

## 2. The idea
UART2 now belongs to the radio and carries raw MAVLink v2. To Mission Planner the drone looks like an ArduPilot copter. A new mission is collected apart, checked, and stored in one step, so the old one stays until the new one is complete.

## 3. What changed
- `control/mission.c/.h` (new): up to 16 waypoints; replace all or nothing; count, get, valid, current.
- `app/src/mav_link.c/.h` (new): the two-way link.
- `app/src/mavlink_out.c/.h`: can add mode, battery, mission progress, GPS state. ESP32 packets are unchanged.
- `app/src/mavlink_lib.h` (new), `third_party/mavlink`: one library set-up, more official headers.
- `Makefile`, `board.h`: `make` = radio, `make LINK=esp32` = ESP32 for the bench, `make GPS_ON_UART2=1` = GPS.
- `orchestrator.c`: one line, read-only `fs_descent` in the status. `main.c`, `preflight.c`, `tune_link.c`: call the link, say who owns UART2.
- `tests/host`: `test_mission`, `test_mav_link`, `test_mav_link_gcs.py`, `test_preflight_radio`; sensor stubs moved to `fakes/fake_sensors.h`; fake UART receive buffer fixed.

RAM (code + data + stack, of 253,952 bytes): 168,544 before, **190,976** now (`LINK=esp32`: 171,120).

**Still to connect (navigation and battery branches, in `orchestrator.c`):**

| Call | When |
|---|---|
| `mav_link_set_handler(fn)` | once at start. `fn` gets START, RTL, LAND, ABORT; returns true only if it does it; may be called three times per button press; must not arm |
| `mav_link_set_nav(...)` | at every change: OFF, MISSION, DONE, HOLD, RTL, LAND |
| `mission_get()`, `mission_current()`, `mission_set_current()` | navigation reads the mission and moves it on |
| `mav_link_mission_reached(i)` | waypoint i reached (first = 0) |
| `mav_link_set_battery(mV, 10 mA, %)` | at least once a second; unknown after 3 s |

Until then the four commands answer "unsupported" and the battery shows unknown. The navigation must decide what a command may do during a failsafe descent; the link does not.

## 4. The three most important lines
1. `mission_replace(g.item, ...)` in `upload_complete()`: the only place an uploaded mission reaches the flight code.
2. `if (g.handler == NULL) return RES_UNSUPPORTED;`: never say "accepted" when nothing will happen.
3. `return g.answered || since_tx >= ML_GAP_MS;`: after each packet, leave time for the answer.

## 5. What did not work
- Sending the next packet right after an answer: it collided with the ground station's reply.
- Fixed 1 s telemetry: a request repeated every 1 or 2 s hit the same packet every time. Now the timing is slightly random.
- A damaged length byte makes the *ground station* wait for up to 255 more bytes, and heartbeats prolong that. 3 of 27 uploads failed at 10 % bad packets. If a message comes twice, the drone now sends 270 zeros first.

## 6. Ground station: use Mission Planner
From reading both programs' source code (master branch), not from running them.

| | Mission Planner | QGroundControl |
|---|---|---|
| ID "generic" (as before) | does not add home as item 0, so the numbering would be wrong | modes are numbers; RTL, land, start show "not supported" |
| ID "ArduPilot", quadrotor | mode names, home as item 0, upload works | same, but "start" while disarmed tries to arm (we refuse), and plans want a takeoff item (we refuse those) |
| Parameters | waits for the full list: we send 3 | goes on without |

**Use ID 3 (ArduPilot) + quadrotor.** Plan only plain waypoints, height "Relative", 1 to 120 m, no takeoff / RTL / land items: they are refused, with a text naming the item. Writing an empty plan clears the mission. Mode buttons: Auto = start, RTL, Land, Brake or Loiter = abort. The ESP32 build stays "generic", view only.

## 7. The ports (on paper)
Receiver, GPS and radio need three receive pins. The headers have two: UART1 (J2_15) and UART2 (J5_1). UART0 goes only to the USB chip (ARIES v3 datasheet, section 5).

| Option | For | Against |
|---|---|---|
| **A. GPS on I2C0** (J10_12, J10_10), receiver UART1, radio UART2 | no new timing risk; the SAM-M10Q chip has I2C | not known if the Orbit SAM brings the *GPS chip's* I2C out, or only the compass's; new driver part |
| **B. GPS by software UART** on a GPIO, 9600 baud | GPS packets have checksums, so errors are seen; UART1's unused TX can send the set-up before the receiver starts | a timer interrupt about every 35 us; flight loop load not measured |
| **C. PPM receiver** on a GPIO, GPS UART1, radio UART2 | few wires; GPS keeps a real UART | **no checksum and no failsafe flag**, so a lost link must be seen from missing pulses. The THEJAS32 datasheet (2.2.13) describes level interrupts and no timer capture, so pulse timing is by software and can jitter |
| D. One PWM wire per channel | simple | as C, with more pins |
| E. UART0, USB unplugged | a real UART | no header pin and the USB chip drives the line; needs a board modification (rule 8.45) |
| F. Extra UART chip, switch or second controller | easy | not on the approved parts list |

**Recommended: A, then B.** Both keep the receiver, which is the safety link, on a real UART with a checksum. C only if the approved receiver has no serial output; then set it to *no pulses* on signal loss and test that first. For A, `tests/i2c_scan.c` decides: the GPS chip should answer at 0x42 (u-blox default; check the datasheet). Until one is built, **the radio build has no GPS.**

**Please check:** FlySky is not on the approved list (rulebook v2.2). I found no public data for the TARANG receiver output, TARANG TELE baud rate and voltage, or Orbit SAM pins. Pins need 3.3 V.

## 8. Tested (laptop only)
- `make clean && make`: builds, no warnings in files I changed. `LINK=esp32` and `GPS_ON_UART2=1` build too.
- `make test-host`: `ALL HOST TESTS PASSED` (17 programs), `92 passed`, `21 passed`. No old test limit was changed.
- pymavlink ground station, simulated radio, packets lost, damaged, cut, repeated and colliding. 551 complete uploads per loss level (300 random seeds, a separate run; `make test-host` runs a smaller set):

| Bad packets | 0 % | 10 % | 20 % | 30 % | 45 % | 60 % |
|---|---|---|---|---|---|---|
| Upload accepted | 100 % | 99.5 % | 97.8 % | 94.2 % | 75.7 % | 46.3 % |

In every run, also those with a bad item or a vanished ground station, the stored mission was exactly the old or the new one.
- Telemetry uses about 130 of 5760 bytes/s with a level drone and no GPS; more when values are not zero.

## 9. NOT tested or uncertain
- NOT tested on the board: baud rate (57339 real, -0.45 %), loop time, the radio itself.
- Mission Planner and QGroundControl were never run against it.
- `GPS_RAW_INT` was only tested with a fake GPS.
- No password: anyone with the same radio settings can send commands. Losing the radio changes nothing in flight.
- The mission is in RAM only and is gone after power-off.

**First tests, props off:** (1) USB-serial adapter (3.3 V) on J5, Mission Planner at 57600: does it connect and show "Stabilize"? (2) Write and read 5 waypoints. (3) The same with the radios; during an upload, switch the ground radio off, then read the mission back: it must be the old one. (4) Compare the longest loop time with `LINK=esp32`.

## 10. Three questions
1. Why is a new mission not written straight into the old one, item by item?
2. Why does the drone wait 60 ms after a packet, even when it has more to say?
3. Why is a PPM receiver riskier than an iBUS one when the radio link is lost?
