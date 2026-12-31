#!/bin/sh
# Build the start-up self test against the simulator. From the lattice root:
#   sh sim/sitl/run/build_preflight.sh
#   ./sim/sitl/run/preflight_sim ok      (also: armon, norc, noimu, zup)
set -e
SRC="app/src/preflight.c app/src/orchestrator.c app/src/events.c app/src/params.c app/src/param_store.c app/src/tune_link.c app/src/esp_link.c app/src/mavlink_out.c $(ls control/*.c) devices/ads1015/ads1015.c sim/sitl/run/no_adc.c interfaces/imu/imu.c interfaces/barometer/barometer.c interfaces/compass/compass.c interfaces/gps/gps.c devices/esc/esc.c devices/ibus/ibus.c devices/ist8310/ist8310.c devices/qmc5883l/qmc5883l.c devices/hmc5883l/hmc5883l.c devices/lis3mdl/lis3mdl.c devices/m10q/m10q.c sim/sitl/sim_plant.c sim/sitl/run/preflight_sim.c"
INC="-isystem third_party/mavlink -Iapp/src -Icontrol -Iinterfaces/imu -Iinterfaces/barometer -Iinterfaces/compass -Iinterfaces/gps -Idevices/esc -Idevices/ibus -Idevices/lsm6dso -Idevices/mpu6050 -Idevices/bmp280 -Idevices/ist8310 -Idevices/qmc5883l -Idevices/hmc5883l -Idevices/lis3mdl -Idevices/m10q -Idevices/ads1015 -Isim/sitl -Ihal/include -Iplatform/thejas32/board"
gcc -O2 -Wall -DPORT_ESP_I2C=PORT_NONE -include stddef.h $INC $SRC -lm -o sim/sitl/run/preflight_sim
echo "built sim/sitl/run/preflight_sim"
