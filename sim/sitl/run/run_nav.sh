#!/bin/sh
# Fly every navigation scenario of sitl_nav.c.  From the lattice repo root:
#   sh sim/sitl/run/run_nav.sh [noise patterns per scenario, default 1]
# Only some of them:  ONLY=rtl sh sim/sitl/run/run_nav.sh 20
# Prints one line per scenario, and for a failure each failed check with how
# often it failed and its range.  Exits non-zero if any run fails.
# KNOWN = a problem that is not solved yet (see known below).  It stays in the
# list, is counted apart and does not change the exit code, but only while just
# that one check fails.  Any other failed check is a FAIL, and so is a known
# problem that no longer fails: then take it out of known.
# Runs are independent; half the CPU cores are used.
n=${1:-1}
jobs=$(( ($(nproc) + 1) / 2 ))
sh sim/sitl/run/build.sh >/dev/null || exit 1

# scenario=the check that is known to fail
known='nav:hold:shift8:w3=8 m GPS shift noticed
nav:mission:@fly:shift8:w3=8 m GPS shift noticed'

list() {
    # an 8 m GPS shift is not noticed: known failure
    printf '%s\n' "$known" | cut -d= -f1
    # radio lost: 1 s level, then RTL ...
    for what in hold mission:@fly mission:@wait althold; do
        for w in "" :w6:gust:hdg; do
            echo "nav:$what:link$w"
            echo "nav:$what:link:back8$w"
            for act in switch stick; do echo "nav:$what:link:back8:$act$w"; done
            # ... or down, when RTL is not possible
            for lost in andgps andcompass andbaro; do echo "nav:$what:link:$lost$w"; done
        done
        echo "nav:$what:link:back1:w3"
    done
    echo nav:althold:link:nogps; echo nav:althold:link:nogps:w3
    for what in hold althold; do
        for limit in far late; do echo "nav:$what:link:$limit:w3"; done
    done
    # ... RTL and landing go on
    for what in rtl:@climb rtl:@fly rtl:@down rtl:@touchdown land land:@touchdown; do
        echo "nav:$what:link:w6:gust"; echo "nav:$what:link:back8:w3"
    done
    # normal flights: every wind, with and without a 10 deg heading error
    for what in hold mission rtl land; do
        for wind in "" :w3 :w6 :gust :w3:gust :w6:gust; do
            for hdg in "" :hdg; do echo "nav:$what$wind$hdg"; done
        done
    done
    # each sensor lost in every mode and step, without wind and in the worst
    for w in "" :w6:gust:hdg; do
        for lost in gps compass baro; do
            for where in hold land mission:@fly mission:@wait rtl:@climb rtl:@fly \
                         rtl:@down rtl:@touchdown land:@touchdown; do
                echo "nav:$where:$lost$w"
            done
        done
    done
    # lost and back: 0.6 s must not matter; 8 s must not restart the mission
    for what in hold mission:@fly rtl:@fly; do
        echo "nav:$what:gps:back1:w6:gust"
        echo "nav:$what:gps:back8:w6:gust"
    done
    for what in hold mission:@fly; do echo "nav:$what:jump:w3"; echo "nav:$what:shift:w3"; done
    # the pilot takes over in every mode and step; no radio at all
    for stick in pilot throttle; do
        for where in hold land mission:@fly mission:@wait rtl:@climb rtl:@fly \
                     rtl:@down rtl:@touchdown; do
            echo "nav:$where:$stick:w3"
        done
    done
    # other motors
    for what in hold mission rtl land; do
        echo "nav:$what:h33:w6:gust:hdg"; echo "nav:$what:curve:w6:gust:hdg"
    done
    echo nav:rtl:nolink:w6:gust
    echo nav:rtl:nolink:gps:@fly:w6
}

list | grep -e "${ONLY:-.}" | while read -r s; do
    seq "$n" | sed "s/.*/$s &/"
done | xargs -P "$jobs" -L 1 sh -c '
    out=$(SITL_SEED=$1 ./sim/sitl/run/sitl "$0" 2>&1 >/dev/null); rc=$?
    printf "%s\n" "$out" | grep "^  FAIL" | cut -c1-61 | sed "s/^/$0|/"
    echo "$0|EXIT $rc"' |
awk -F'|' -v known="$known" '
    BEGIN { nk = split(known, a, "\n"); for (i = 1; i <= nk; i++) { split(a[i], b, "="); kn[b[1]] = b[2] } }
    { split($2, w, " ") }
    w[1] == "EXIT" { runs[$1]++; total++; if (w[2] > 0) bad[$1]++; next }
    { m = split($2, w, " "); v = w[m]; name = substr($2, 9, 44); sub(/ +$/, "", name)
      k = $1 "|" name; c[k]++
      if (c[k] == 1 || v > hi[k]) hi[k] = v; if (c[k] == 1 || v < lo[k]) lo[k] = v }
    END {
        for (s in runs) {
            if (s in kn) {
                other = 0
                for (k in c) { split(k, p, "|"); if (p[1] == s && p[2] != kn[s]) other = 1 }
                if (bad[s] == runs[s] && !other) {
                    print "KNOWN " s ": " kn[s] ": fails " bad[s] "/" runs[s]; knsum += bad[s]; continue }
                if (!other) {
                    print "FAIL  " s ": known problem failed only " bad[s] + 0 "/" runs[s] ", update the list"
                    badsum++; badn++; continue }
            }
            if (!(s in bad)) { print "ok    " s " x" runs[s]; continue }
            badsum += bad[s]; badn++
            line = sprintf("FAIL  %-34s %d/%d", s, bad[s], runs[s])
            for (k in c) { split(k, p, "|"); if (p[1] == s)
                line = line sprintf("\n        %s: %dx, %s .. %s", p[2], c[k], lo[k], hi[k]) }
            print line
        }
        printf "%d of %d runs failed, in %d of %d scenarios\n", badsum, total, badn, length(runs)
        if (knsum) printf "and %d runs failed on a known problem\n", knsum
        exit badsum > 0
    }'
