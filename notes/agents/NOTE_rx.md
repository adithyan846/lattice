# Note: final receiver (REC BT-101, PPM), GPS on UART1

**Branch / last commit:** `agent/rx`, see `git log`
**Status:** waiting for a board test. **Nothing here has run on the board.**

## 1. The problem, in two sentences
The final receiver sends 8 channels as PPM on one wire, and THEJAS32 has neither
a timer capture nor edge interrupts. The GPS also needs UART1, which the FlySky
used until now.

## 2. Wiring, and the 3.3 V check: do this first

| Signal | Board |
|---|---|
| **PPM signal** | **GPIO3 = header J2 pin 16** (interrupt 13) |
| PPM ground | GND, common with the board |
| GPS TX -> RX / GPS RX <- TX | UART1: J2-15 (RX) / J2-13 (TX) |
| Radio TX -> RX / RX <- TX | UART2: J5-1 (RX) / J5-2 (TX) |

GPIO3 has a documented interrupt (only GPIO0..11 do) and no branch uses it; the
LEDs are GPIO22..24, the ESCs are PWM pins, and the SPI chip selects are their own.

**The pin takes 3.3 V, not 5 V** (THEJAS32 datasheet, table 9: at most supply
+ 0.3 V = 3.6 V; "high" from 2.0 V, "low" below 0.4 V). I found no published
output voltage for the BT-101. So, before the wire touches the board:
1. Power the receiver as it will fly, signal wire open, transmitter on.
2. Measure the **peak** of the signal to GND with a scope. A meter only shows the
   average: far below the peak for short high pulses.
3. Peak 2.4 to 3.3 V: connect directly. Above 3.3 V: divider, 2.2 kOhm from the
   receiver to GPIO3 and 3.9 kOhm from GPIO3 to GND (5.0 V becomes 3.2 V).
   No scope: fit the divider only if the receiver is known to give 5 V. With a
   3.3 V signal it leaves 2.1 V, just above the 2.0 V limit.
4. Without a divider add 47 kOhm from GPIO3 to GND, so a broken wire reads as
   silence and not as noise.

## 3. The idea behind it
- **Level made into edge** (state machine): the rising pin interrupts, the time is
  stored, the pin's interrupt goes off, TIMER_0 looks every 100 us until the pin is
  low. Works for short high and short low pulses.
- **Ring buffer**: the interrupt stores times only. The main loop decides, so a slow
  loop delays a frame but does not damage it.
- **All or nothing**: gap (3 to 20 ms), exactly 8 widths of 800..2200 us, gap, no
  noise. One fault drops the frame. 5 good frames in a row make the link valid;
  400 ms without a good frame lose it (limit asked for: 500).

## 4. What changed
- `platform/thejas32/edge_capture.c`, `irq.c`, `hal_edge.h`: the capture. Own trap
  entry, because the BSP's stores into a FreeRTOS task and we run none.
- `devices/ppm`: the decoder. `interfaces/rc/rc_input`: one interface for both.
- `interfaces/rc/rc_config.h`: channel order and directions. CH1-4 sticks, CH5 arm,
  CH6 mode, CH7 mission, CH8 RTL. Two functions on one channel stop the build.
  **CH7 and CH8 are only passed on; nothing on this branch acts on them.**
- `board.h`, `Makefile`: who owns which port. `make` = iBUS as before;
  `make RC=ppm` = PPM, GPS on UART1 and on. A double claim stops the build.
- `orchestrator.c`, `preflight.c`: receiver calls renamed, GPS texts name the port.
  Also `gcs_link.c`, not in the task: it read the iBUS arm switch directly, and
  with PPM its motor test would not have seen the switch.
- iBUS 100 ms rule and loss events: two commits taken unchanged from
  `agent/rc-failsafe` (`c55420b`, `9614750`), so both branches match.
- Loss events: RC_LOST = ms since the last good frame, RC_RESTORED = length and
  count. Plus = silence. Minus = the receiver still sends: iBUS "no signal", with
  PPM pulses without a good frame (the ground station words both as "no signal").

## 5. The three most important lines
- `lines_set(TIMER_LINE);` in `on_rise()`: the pin cannot interrupt again until the
  timer has seen it low. Without it a high pin would interrupt for ever.
- `if (g.in_frame && g.n == PPM_CHANNELS) frame_good(...)`: only a full frame
  between two gaps reaches the sticks.
- `#error "UART1 has two owners..."` in `board.h`: a wrong combination cannot be built.

## 6. If the receiver repeats its old values after link loss
**SBUS** carries two flag bits in every frame, "frame lost" and "failsafe". The
receiver may repeat old values, because it also says that they are old.
**PPM** has only pulse widths. Repeated old values look exactly like a pilot holding
still. **No firmware can tell, and the drone flies on with the last stick
positions** (`test_repeated_old_values_are_not_noticed` shows it). So:
1. `make flash TEST=ppm_rx`, props off. Step 3 says which of these it does:
   stops its pulses / repeats old values / sends a preset.
2. Stops its pulses: good, noticed in about 0.4 s.
3. Otherwise set the failsafe in the receiver or transmitter to **"no pulses"**.
4. Not possible: set a **preset with one channel outside 800..2200 us**. The frames
   are then rejected and the link is lost in 0.4 s, with no firmware change. A
   normal failsafe setting may not reach that far; the test shows it.
5. Not possible either: **do not fly with this receiver** over PPM. Do not use "arm
   switch OFF" as the preset: it stops the motors in the air at once.

Repeat the test after every new binding.

## 7. Effect of the interrupt on the loop: a bound, not a measurement
Longest path, counted in the disassembly: about 140 instructions and 8 peripheral
accesses. **Assuming** at most 3 cycles per instruction and 20 per access: under
6 us. The counts per second come from the simulated chip.

| Line | Interrupts/s | per 2 ms tick | time per tick |
|---|---|---|---|
| short high pulses | 1,800 | 4 (busiest about 12) | 24 us (72) |
| short low pulses | 9,150 | 19 | 115 us, 6 % |
| stuck high | 10,000 | 20 | 120 us, 6 % |
| noise (simulated) | 11,900 | 24 | 145 us, 7 % |
| hard limit by design | 20,000 | 40 | 240 us, 12 % |

- **Sensor reads:** the board is master on SPI and I2C, so an interrupt only makes a
  pause of up to 6 us (12 if two follow each other) between bytes. A UART holds
  one byte: 40 us at 250000 baud, longer than the pause.
- **PPM timing:** `timer.c` switches interrupts off for a moment; an edge can be
  stamped a few us late. A 5 us delay gave at most 6 us of error in the simulation.
- `ppm_rx` step 2 measures the real cost. If it is over 10 us or 10 %, do not fly.

## 8. Tested (laptop only)
`make clean && make && make test-host`: builds, no new warnings, ALL HOST TESTS
PASSED, 92 + 21 Python tests passed. Also built: `RC=ppm`, `LINK=esp32`, `RC=ppm
LINK=esp32`, `GPS_ON_UART2=1`, `TEST=ppm_rx`.
- `test_ppm`: bad widths, 1/7/9/12 channels, bad gaps, noise; 900,000 random pulses
  gave no frame; silence noticed after 392 ms.
- `test_edge_capture`: the real interrupt code on simulated registers.
- `test_preflight_ppm`: real self test and flight loop; pulses stop, disarmed on the
  ground after 402 ms; the 1.3 s GPS search is not recorded as a receiver loss.
- `test_ports.sh`: 20 port combinations.
- Simulator `run_checks.sh`: 4 checks fail (`yawhold_*`, `linklost_turn30_*`), **the
  same 4 with the same numbers before my change**. No limit was changed.

RAM of 253,952 bytes: before 190,976; iBUS 191,792 (+816); PPM 194,416 (+3,440).

Fixed on the way: the fake `hal_uart_write()` in the host tests returned a byte count
where the real one returns 0, so the GPS search was never tested past one speed.

## 9. NOT tested on the board, or uncertain
- Everything above. Most of all: that the interrupt follows the pin level as the
  datasheet says, and the new trap entry. If it behaves otherwise and interrupts
  never pause, the capture switches itself off and the link counts as lost.
- The BT-101's voltage, polarity, channel order, directions and behaviour on signal
  loss are unknown. A low pulse must be longer than 100 us (usual: 300 to 500).
- The GPS on UART1 has never been connected.

**Board steps, props off:** 3.3 V check -> `make flash TEST=ppm_rx`, `make monitor`
-> note which CH each stick moves and which way -> set `rc_config.h` -> transmitter
off and on -> `make clean && make RC=ppm`, `make flash RC=ppm` -> self test must
show the receiver and the GPS -> transmitter off while disarmed: RC_LOST appears.

## 10. Three questions for you
1. Why may the interrupt not simply stay on while the pin is high?
2. Why is a frame with 7 good channels thrown away completely?
3. The receiver repeats its last values. Why can SBUS firmware notice and PPM not?
