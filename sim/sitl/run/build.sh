#!/bin/sh
# Build the Lattice SITL on the laptop. Run from the lattice repo root:
#   sh sim/sitl/run/build.sh
set -e
R=.
D=sim/sitl/run
SRC="app/src/orchestrator.c app/src/events.c $(ls control/*.c) devices/ads1015/ads1015.c sim/sitl/run/no_adc.c interfaces/imu/imu.c interfaces/barometer/barometer.c interfaces/compass/compass.c interfaces/gps/gps.c devices/esc/esc.c devices/ibus/ibus.c devices/ist8310/ist8310.c devices/qmc5883l/qmc5883l.c devices/hmc5883l/hmc5883l.c devices/lis3mdl/lis3mdl.c sim/sitl/sim_plant.c sim/sitl/sim_gps_compass.c $D/sitl_hal.c $D/sitl_main.c $D/sitl_rc.c $D/sitl_nav.c"
INC="-Iapp/src -Icontrol -Iinterfaces/imu -Iinterfaces/barometer -Iinterfaces/compass -Iinterfaces/gps -Idevices/esc -Idevices/ibus -Idevices/lsm6dso -Idevices/mpu6050 -Idevices/bmp280 -Idevices/ist8310 -Idevices/qmc5883l -Idevices/hmc5883l -Idevices/lis3mdl -Idevices/m10q -Idevices/ads1015 -Isim/sitl -Ihal/include -Iplatform/thejas32/board"
gcc -O2 -Wall $EXTRA_CFLAGS -DIMU_INPUT_IS_FRD -include stddef.h $INC $SRC -Wl,--wrap=fs_descent_start -lm -o $D/sitl
echo "built $D/sitl"
