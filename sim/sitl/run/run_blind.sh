#!/bin/sh
# Blind descent (link and barometer both gone) must never climb, even when the
# learned hover throttle is up to 30% wrong.  From the lattice repo root, after
# build.sh:
#   sh sim/sitl/run/run_blind.sh [noise patterns per case, default 1]
# Other cases:  HOVERS="0.33" LEARNS="1.4" ALTS="5" sh ...
#   learn   the learned value is wrong, the accelerometer is right
#   shift   the accelerometer itself is wrong in flight, so hover is learned
#           wrong (+0.43 g: 30% too low, -0.23 g: 30% too high)
# Prints per hover and error the worst climb and landing speed, then failures.
# Exits non-zero if any run fails.  Half the CPU cores are used.
n=${1:-1}
jobs=$(( ($(nproc) + 1) / 2 ))

for hover in ${HOVERS:-0.52 0.57 0.62}; do
for alt in ${ALTS:-2 5 10 30}; do
for curve in "" :curve; do
    for learn in ${LEARNS:-0.7 0.85 1 1.15 1.3}; do
        echo "takeoff:$hover:40:steady:alt=$alt:blind:learn=$learn$curve"
        echo "takeoff:$hover:40:steady:alt=$alt:nobaro:learn=$learn$curve"
    done
    for shift in 0.43 -0.23; do
        echo "takeoff:$hover:40:steady:alt=$alt:nobaro:shift=$shift$curve"
    done
    for learn in 0.7 1 1.3; do      # propeller vibration, 4 g and 40 deg/s
        echo "takeoff:$hover:40:steady:alt=$alt:blind:learn=$learn:vib=4:gvib=40$curve"
    done
done; done; done |
while read -r name; do seq "$n" | sed "s/.*/$name &/"; done |
xargs -P "$jobs" -L 1 sh -c '
    out=$(SITL_SEED=$1 ./sim/sitl/run/sitl "$0" 2>&1 >/dev/null); rc=$?
    echo "$out" | awk -v name="$0" -v rc=$rc "
        /^.CHECK/ { sub(/.*lost at /, \"\"); lost = \$1; high = \$4; land = \$10 }
        /^  FAIL/ { what = what \"; \" substr(\$0, 9, 44) \$(NF-2) }
        END { gsub(/  +/, \" \", what); print name \"|\" high - lost \"|\" land \"|\" rc \"|\" what }"' |
awk -F'|' '
    { split($1, p, ":"); err = ""
      for (i in p) if (p[i] ~ /^(learn|shift)=/) err = p[i]
      k = "hover " p[2] "  " err; runs[k]++; total++
      if (!(k in up) || $2 > up[k]) up[k] = $2
      if ($3 > land[k]) land[k] = $3
      if ($4 != 0) { bad[k]++; badsum++; if (shown++ < 20) print "FAIL  " $1 $5 } }
    END { for (k in runs) printf "%-26s climbs %6.2f m at most, lands at %5.1f m/s at most, %d of %d failed\n",
                 k, up[k], land[k], bad[k], runs[k] | "sort"
          close("sort")
          printf "%d of %d runs failed\n", badsum, total; exit badsum > 0 }'
