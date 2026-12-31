#!/bin/sh
# Repeat the radio-link scenarios with many sensor-noise patterns, so that a
# pass is not luck.  From the lattice repo root, after run_checks.sh:
#   sh sim/sitl/run/run_seeds.sh [number of patterns, default 50]
# Prints each failed check with how often it failed and its worst value.
# Runs are independent; half the CPU cores are used.
n=${1:-50}
jobs=$(( ($(nproc) + 1) / 2 ))
for s in linklost linklost_baro linkback_on linkback_off linklost_fsframes \
         linklost_stuckbaro linklost_tilted linklost_tilt30 linklost_climb linklost_climb_baro \
         linklost_althold linklost_twice linklost_imu \
         linklost_turn10_right linklost_turn10_left \
         linklost_turn30_right linklost_turn30_left; do
    seq "$n" | xargs -P "$jobs" -I{} sh -c \
        "out=\$(SITL_SEED={} ./sim/sitl/run/sitl $s 2>&1 >/dev/null); rc=\$?
         printf '%s\nEXIT %s\n' \"\$(printf '%s\n' \"\$out\" | grep '^  FAIL' | cut -c1-61)\" \$rc" |
    awk -v s="$s" -v n="$n" '
        /^EXIT/ { runs++; if ($2 > 0) bad++; next }
        /FAIL/  { v = $NF; $NF = ""; c[$0]++; if (v > w[$0]) w[$0] = v }
        END { if (runs == n && !bad) print "ok    " s " x" n
              else print "FAIL  " s ": " bad + 0 " of " runs " runs failed"
              for (k in c) print "      " k " " c[k] "x, worst " w[k] }'
done
