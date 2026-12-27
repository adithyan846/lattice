# Task: controlled descent when the radio link is lost (issue #5)

Branch: `agent/rc-failsafe`, started from `feature/althold`.
Reason: that branch has the altitude estimate this task needs, and on `main`
the laptop simulator does not build.

## Problem
In `rc_service()` (`app/src/orchestrator.c`) a lost link sets the throttle to
zero and clears the arm request, so an airborne drone drops.

## Wanted behaviour
| Situation when the link is lost | Do this |
|---|---|
| Not armed | Nothing new |
| Armed, not airborne (`g_orch.airborne` false) | Disarm at once, as today |
| Armed and airborne | Level (roll, pitch, yaw rate setpoints 0) and descend |

During the descent:
- Barometer fresh: descend at about 50 cm/s using the altitude estimate.
- Barometer stale or absent: lower the throttle slowly from its last value.
- Disarm on touchdown, after a maximum time, or if tilt passes 60 degrees.
- An IMU or ESC fault still behaves as it does now.

If the link comes back during the descent:
- Arm switch OFF: disarm at once. This stays the pilot's kill switch.
- Arm switch ON: give attitude control back at once, and throttle only when
  the stick is close to the current throttle, so there is no jump.
- After any failsafe disarm, arming needs a fresh OFF -> ON flip, as today.

The touchdown rule, maximum time and ramp rate are design choices. Propose
values with reasons in your plan. Wrongly detecting touchdown in the air drops
the drone, so explain how you prevent that.

## Files
`app/src/orchestrator.c/.h`, `app/src/events.h`, `control/alt_hold.c/.h` only if
needed, a new `control/` module if useful, `sim/sitl/run/`, `tests/host/`.
Prefer a small separate module with its own unit test over a longer
orchestrator. If you add an event code, find every place that decodes events
(`tools/tuner/tune_proto.py` too) and list it in your plan.

## Tests (must fail on the old code, pass on the new)
The simulator's receiver returns no data today and `sitl_main.c` uses the
setpoint API. First feed it real iBUS frames, so `rc_service()` really runs.
Then add these scenarios:
1. **Link lost at 5 m:** tilt stays under 5 degrees, descent speed stays under
   1 m/s, disarms only after touchdown.
2. **Same with the barometer frozen:** level, comes down, disarms.
3. **Link lost while armed on the ground:** disarms at once.
4. **Link back in mid-descent, arm switch ON:** pilot regains control, no
   throttle jump.
5. **Link back in mid-descent, arm switch OFF:** disarms at once.
6. **Receiver failsafe frames** (see `devices/ibus/ibus.c`), not just silence:
   same result as scenario 1.
Also run the existing `default`, `althold` and `barofault` scenarios.

## Tell the user in your note
Switching the transmitter off will no longer stop the motors at once in
flight. The arm switch is the kill switch.
