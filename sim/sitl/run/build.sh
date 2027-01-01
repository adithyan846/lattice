#!/bin/sh
# Build the Lattice SITL on the laptop. Run from the lattice repo root:
#   sh sim/sitl/run/build.sh
set -e
R=.
D=sim/sitl/run
SRC="app/src/orchestrator.c app/src/rc_cal.c $(ls control/*.c) interfaces/imu/imu.c interfaces/barometer/barometer.c devices/esc/esc.c devices/ibus/ibus.c sim/sitl/sim_plant.c $D/sitl_hal.c $D/sitl_main.c"
INC="-Iapp/src -Icontrol -Iinterfaces/imu -Iinterfaces/barometer -Idevices/esc -Idevices/ibus -Idevices/lsm6dso -Idevices/mpu6050 -Idevices/bmp280 -Isim/sitl -Ihal/include -Iplatform/thejas32/board"
gcc -O2 -Wall -include stddef.h $INC $SRC -lm -o $D/sitl
echo "built $D/sitl"
