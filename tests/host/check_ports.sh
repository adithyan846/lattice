#!/bin/sh
# ports.h must accept the wirings we use and stop the build on every clash.
cd "$(dirname "$0")/../.."
bad=0
try() {     # try <ok|clash> <flags...>
    want=$1; shift
    if printf '#include "ports.h"\n' | ${CC:-gcc} -Iplatform/thejas32/board "$@" -fsyntax-only -x c - 2>/dev/null
    then got=ok; else got=clash; fi
    [ $got = "$want" ] || { echo "FAIL: ports '$*' gave $got, expected $want"; bad=1; }
}
try ok
try ok    -DPORT_GPS_UART=PORT_NONE
try ok    -DPORT_ESP_I2C=PORT_NONE
try ok    -DPORT_ESP_I2C=PORT_NONE -DPORT_ESP_UART=2 -DPORT_GPS_UART=PORT_NONE
try clash -DPORT_ESP_I2C=PORT_NONE -DPORT_ESP_UART=2      # with the GPS
try clash -DPORT_ESP_I2C=PORT_NONE -DPORT_ESP_UART=1 -DPORT_GPS_UART=PORT_NONE  # with the receiver
try clash -DPORT_ESP_UART=2 -DPORT_GPS_UART=PORT_NONE     # ESP32 on two ports
try clash -DPORT_GPS_UART=1                               # with the receiver
try clash -DPORT_GPS_UART=0                               # with the console
try clash -DPORT_RC_UART=2                                # with the GPS
try clash -DPORT_ESP_I2C=0                                # with the compass
try clash -DPORT_COMPASS_I2C=1                            # with the ESP32
try clash -DPORT_IMU_SPI=2                                # with the barometer
try clash -DPORT_BARO_SPI=3                               # with the boot flash
[ $bad = 0 ] && echo "ports.h: all 14 wirings judged right"
exit $bad
