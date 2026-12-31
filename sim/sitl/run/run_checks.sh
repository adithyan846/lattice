#!/bin/sh
# Build the simulator and run every scenario that checks itself.
# From the lattice repo root:   sh sim/sitl/run/run_checks.sh
# Exits non-zero if one fails.  Details of one:  ./sim/sitl/run/sitl linklost
sh sim/sitl/run/build.sh >/dev/null || exit 1
bad=0
for s in rollhold yawhold_right yawhold_left \
         linklost linklost_baro linklost_ground linkback_on linkback_off \
         linklost_fsframes linklost_stuckbaro linklost_tilted linklost_tilt30 linklost_climb \
         linklost_climb_baro linklost_althold linklost_twice linklost_imu \
         linklost_turn10_right linklost_turn10_left \
         linklost_turn30_right linklost_turn30_left arm_nobaro; do
    if out=$(./sim/sitl/run/sitl $s 2>&1 >/dev/null); then
        echo "ok    $s"
    else
        echo "FAIL  $s"
        bad=1
    fi
    printf '%s\n' "$out" | grep -E '^\[CHECK\]|^  FAIL'
done
exit $bad
