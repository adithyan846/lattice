#!/bin/sh
# Build the real-time GCS simulator. From the lattice repo root:
#   sh sim/sitl/run/build_gcs_sim.sh && ./sim/sitl/run/gcs_sim
set -e
SRC="app/src/orchestrator.c app/src/gcs_link.c $(ls control/*.c) interfaces/imu/imu.c interfaces/barometer/barometer.c devices/esc/esc.c devices/ibus/ibus.c sim/sitl/sim_plant.c sim/sitl/run/gcs_sim.c"
INC="-Iapp/src -Icontrol -Iinterfaces/imu -Iinterfaces/barometer -Idevices/esc -Idevices/ibus -Idevices/lsm6dso -Idevices/mpu6050 -Idevices/bmp280 -Isim/sitl -Ihal/include -Iplatform/thejas32/board"
gcc -O2 -Wall -include stddef.h $INC $SRC -lm -o sim/sitl/run/gcs_sim
echo "built sim/sitl/run/gcs_sim"
