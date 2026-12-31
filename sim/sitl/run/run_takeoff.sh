#!/bin/sh
# Lose the radio link shortly after takeoff, with drones that hover at
# different throttles.  From the lattice repo root, after build.sh:
#   sh sim/sitl/run/run_takeoff.sh [noise patterns per case, default 1]
# Other drones and times:  HOVERS="0.15 0.42" TIMES="0.7 3" sh ...
# Prints one line per case: failed runs and the worst value of each failed
# check.  Exits non-zero if any run fails.  Half the CPU cores are used.
n=${1:-1}
jobs=$(( ($(nproc) + 1) / 2 ))

for curve in "" :curve :acchigh :acclow; do
for baro in "" :blind :nobaro; do
for style in "" :gentle :sit :ground; do
for hover in ${HOVERS:-0.20 0.33 0.50 0.57}; do
for after in ${TIMES:-0.5 1 2 5}; do
    seq "$n" | sed "s/.*/takeoff:$hover:$after$style$baro$curve &/"
done; done; done; done; done |
xargs -P "$jobs" -L 1 sh -c '
    out=$(SITL_SEED=$1 ./sim/sitl/run/sitl "$0" 2>&1 >/dev/null); rc=$?
    printf "%s\n" "$out" | grep "^  FAIL" | cut -c1-61 | sed "s/^/$0|/"
    echo "$0|EXIT $rc"' |
awk -F'|' '
    { split($2, w, " ") }
    w[1] == "EXIT" { runs[$1]++; total++; if (w[2] > 0) { bad[$1]++; badsum++ } next }
    { m = split($2, w, " "); v = w[m]; name = substr($2, 9, 44); sub(/ +$/, "", name)
      k = $1 "|" name; c[k]++
      if (c[k] == 1 || v > hi[k]) hi[k] = v; if (c[k] == 1 || v < lo[k]) lo[k] = v }
    END {
        for (s in runs) if (s in bad) {
            line = sprintf("FAIL  %-34s %d/%d", s, bad[s], runs[s])
            for (k in c) { split(k, p, "|"); if (p[1] == s)
                line = line sprintf("\n        %s: %dx, %s .. %s", p[2], c[k], lo[k], hi[k]) }
            print line
        }
        printf "%d of %d runs failed, in %d of %d cases\n", badsum, total, length(bad), length(runs)
        exit badsum > 0
    }'
