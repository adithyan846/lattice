# Task: gaps in flight logs, and log storage filling up (issues #2, #3)

Branch: `agent/log-gaps`, started from `main`.

## Problem
Flight logs can have 2-3 s gaps, and the ESP32's log storage fills up.

## Lead to check first (from reading the code, NOT proven)
`tools/tuner/lattice_esp32/lattice_esp32.ino` does everything in one `loop()`:
it reads the ARIES serial data and also writes and deletes files.
- `log_flush()` runs about once a second. When space is low it deletes old
  logs right there, possibly several, even in flight.
- It calls `fs_free()` every time, which may be slow on LittleFS.
- Meanwhile only the serial receive buffer holds data: 16384 bytes, about
  2.5 s of samples at 100 Hz (64 bytes per frame).
So one slow flush longer than that would lose data. Other candidates: a log
download during flight, or samples dropped on the ARIES side (`tx_dropped` in
the heartbeat). Say which one the evidence supports.

## Steps
1. **Measure before fixing.** Add timing for the longest `log_flush()`, delete
   and `loop()` pass, and serial overflow detection. Show them in the
   existing 10 s status line.
2. Write a laptop tool or test that finds gaps in a `.ltl` log using the
   sample `count` and `time_us`. Check `tools/tuner/flight_health.py` first; it
   may already do part of this.
3. **Stop and give the user a bench test** that shows the cause: how to nearly
   fill the storage, what to run, which numbers to send back.
4. Fix the cause the numbers show. Likely shape: free the space while
   disarmed, never delete while armed, and do not let file work stop the serial
   reading.
5. If storage still runs out in flight, stop logging cleanly, mark it in the
   log, and show it in the app. Never delete the log being written.

## Limits
- Do not change the log format or the link protocol; old logs must still open.
- Do not change anything in `app/` or `control/`.
- A logger fault must never affect flight.

## Files
`tools/tuner/lattice_esp32/`, `tools/tuner/flight_health.py`,
`tools/tuner/tests/`, `tools/tuner/README.md`.

## Tests
- `make esp32-build`. If `arduino-cli` is missing, say so and ask the user to
  install it. Do not claim that it compiles.
- `make test-host`, including new Python tests: a log with a known gap is
  detected, and a clean log is not.
- After the fix, the same bench test shows no gap over 100 ms with the storage
  nearly full. Only the user can run this.
