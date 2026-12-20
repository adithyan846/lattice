#!/bin/sh
# Build the start-up self test against the simulator. From the lattice root:
#   sh sim/sitl/run/build_preflight.sh
#   ./sim/sitl/run/preflight_sim ok      (also: armon, norc, noimu, zup)
set -e
SRC="app/src/preflight.c interfaces/imu/imu.c interfaces/barometer/barometer.c devices/esc/esc.c devices/ibus/ibus.c sim/sitl/sim_plant.c sim/sitl/run/preflight_sim.c"
INC="-Iapp/src -Icontrol -Iinterfaces/imu -Iinterfaces/barometer -Idevices/esc -Idevices/ibus -Idevices/lsm6dso -Idevices/mpu6050 -Idevices/bmp280 -Isim/sitl -Ihal/include -Iplatform/thejas32/board"
gcc -O2 -Wall -include stddef.h $INC $SRC -lm -o sim/sitl/run/preflight_sim
echo "built sim/sitl/run/preflight_sim"
