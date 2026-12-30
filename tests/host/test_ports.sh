#!/bin/sh
# Two devices on one port must stop the build: in board.h (whatever builds it)
# and in the Makefile.  Run by `make test-host`.
cd "$(dirname "$0")/../.." || exit 1
fail=0

header() {      # header ok|stop <flags>
    want=$1; shift
    if echo '#include "board.h"' | gcc -std=c11 -fsyntax-only -Ihal/include \
        -Iplatform/thejas32/board "$@" -x c - 2>/dev/null; then got=ok; else got=stop; fi
    [ $got = $want ] || { echo "  FAIL board.h $*: $got, expected $want"; fail=1; }
}
makefile() {    # makefile ok|stop <options>
    want=$1; shift
    if env -u MAKEFLAGS -u MAKELEVEL -u MFLAGS make -s --no-print-directory help "$@" >/dev/null 2>&1; then got=ok; else got=stop; fi
    [ $got = $want ] || { echo "  FAIL make $*: $got, expected $want"; fail=1; }
}

header ok
header ok   -DRC_PPM=1 -DGPS_ON_UART1=1 -DLINK_ESP32=0
header ok   -DGPS_ON_UART2=1
header stop -DGPS_ON_UART1=1                                # iBUS + GPS on UART1
header stop -DGPS_ON_UART2=1 -DLINK_ESP32=1
header stop -DGPS_ON_UART2=1 -DLINK_ESP32=0 -DLINK_RADIO=1
header stop -DLINK_ESP32=1 -DLINK_RADIO=1
header stop -DRC_PPM=1 -DGPS_ON_UART1=1 -DGPS_ON_UART2=1

makefile ok
makefile ok   RC=ppm
makefile ok   RC=ppm LINK=esp32
makefile ok   LINK=esp32
makefile ok   GPS_ON_UART2=1
makefile ok   RC=ppm GPS_ON_UART2=1
makefile stop GPS_ON_UART1=1
makefile stop RC=ibus GPS_ON_UART1=1
makefile stop GPS_ON_UART2=1 LINK=radio
makefile stop GPS_ON_UART2=1 LINK=esp32
makefile stop RC=ppm GPS_ON_UART1=1 GPS_ON_UART2=1
makefile stop RC=sbus

[ $fail = 0 ] && echo "  ok   20 port combinations: every double claim stops the build"
exit $fail
