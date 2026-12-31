# Lattice: rules for coding agents

Flight controller firmware for the CDAC ARIES v3 (THEJAS32, RV32IM, 100 MHz).
A mistake here makes a drone with 10-inch props crash or hit someone.
Read README.md, then your task file in `notes/agents/`, before changing code.

## Hard rules
1. **No `float` or `double` in board code** (`app control devices interfaces
   platform hal`). There is no FPU and the soft-float library gives wrong
   results on this chip. Use `fix16_t` (Q16.16, `control/fix16.h`). PID gains
   are Q4.28 (`PID_GAIN()`). Simulators and Python tools may use floats.
2. **Never block the 500 Hz loop while armed** (2 ms per tick). No delays, no
   waiting on a bus, no long console prints.
3. **Every hardware wait needs a timeout** and must return an error.
4. **RAM is 248 KB for code + data + stack** (`platform/thejas32/thejas32.ld`).
   Report the size before and after your change (`make size`).
5. **Do not guess register values.** Name the datasheet table, or say you
   are unsure.
6. **Do not weaken a safety check** (arming, self test, ESC hang guard,
   failsafe-frame detection) to make something pass.

## Conventions
- Body frame is **FRD**: x forward, y right, z down. Flat and still, accel z
  is about -1000 mg. Roll + = right side down, pitch + = nose up,
  yaw + = nose right.
- The IMU is mounted upside down. Its axis mapping is in
  `interfaces/imu/imu.c`; simulators build with `-DIMU_INPUT_IS_FRD`.
- Motors, seen from above: M1 rear-right CW, M2 front-right CCW,
  M3 rear-left CCW, M4 front-left CW.
- Time differences use unsigned subtraction, so 32-bit wrap-around is safe.

## How to work
- Stay on your own branch and in your own folder. **Never commit to `main`
  or to another agent's branch. Never merge.** Push only when the user asks.
- Change only the files your task lists. If you need another file, stop and
  ask first.
- Show a plan and wait for approval before the first edit.
- Commit after each working step, with a message that says why.
- If something is unclear, or the code disagrees with the task file, stop
  and ask. Do not guess.
- Never run `make flash`, open the serial port or spin a motor. The user does
  that, with the props off.

## Before you say "done"
Run these and show the real output:
- `make` (firmware builds, no new warnings in files you changed)
- `make test-host` (all pass)
- the tests in your task file

Then fill in your note from `notes/agents/NOTE_TEMPLATE.md`. Separate what you
**tested** from what you **believe**. Anything not run on the real board is
"NOT tested on the board". A simulator pass is not proof for the real drone:
the simulator once hid an IMU axis error that would have flipped it.
