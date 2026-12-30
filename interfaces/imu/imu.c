#include "imu.h"
#include "lsm6dso.h"
#include "mpu6050.h"
#include "board.h"
#include "hal_errno.h"
#include <stddef.h>

/*
 * IMU INTERFACE
 *
 * Device selection and update dispatch:
 *     MPU6050 on BOARD_I2C_IMU_BUS (board/ports.h)
 *     LSM6DSO on BOARD_SPI_IMU_BUS (board/ports.h)
 *
 * imu_init() auto-detects: it tries the LSM6DSO first, then the MPU6050.
 * imu_init_device() forces one when both are fitted or detection is not
 * desired.
 *
 * Data handling:
 *     Receives measurements from the device driver
 *     Stores the latest measurement
 *     Provides data to application/core consumers
 */

static imu_data_t latest_data;
static bool data_available = false;

static imu_device_t selected_device = IMU_DEVICE_NONE;
static imu_device_t last_attempted_device = IMU_DEVICE_NONE;

int imu_init_device(imu_device_t device)
{
    int ret;

    selected_device = IMU_DEVICE_NONE;
    last_attempted_device = device;

    switch (device)
    {
    case IMU_DEVICE_MPU6050:
        ret = mpu6050_init(BOARD_I2C_IMU_BUS);
        break;

    case IMU_DEVICE_LSM6DSO:
        ret = lsm6dso_init(BOARD_SPI_IMU_BUS);
        break;

    default:
        return -EINVAL;
    }

    if (ret == 0)
        selected_device = device;

    return ret;
}

/* Auto-detect: LSM6DSO first (SPI), then MPU6050 (I2C). */
int imu_init(void)
{
    int ret = imu_init_device(IMU_DEVICE_LSM6DSO);

    if (ret == 0)
        return 0;

    return imu_init_device(IMU_DEVICE_MPU6050);
}

/* 0 = new sample published, device specific positive = nothing new, <0 = error */
int imu_update(void)
{
    switch (selected_device)
    {
    case IMU_DEVICE_MPU6050:
        return mpu6050_update();

    case IMU_DEVICE_LSM6DSO:
        return lsm6dso_update();

    default:
        return -ENODEV;
    }
}

int imu_calibrate(void)
{
    switch (selected_device)
    {
    case IMU_DEVICE_MPU6050:
        return mpu6050_calibrate();

    case IMU_DEVICE_LSM6DSO:
        return 0;

    default:
        return -ENODEV;
    }
}

imu_device_t imu_device_selected(void)
{
    return selected_device;
}

const char *imu_device_name(void)
{
    switch (selected_device)
    {
    case IMU_DEVICE_MPU6050:
        return "MPU6050";

    case IMU_DEVICE_LSM6DSO:
        return "LSM6DSO";

    default:
        return "none";
    }
}

uint8_t imu_last_device_id(void)
{
    switch (last_attempted_device)
    {
    case IMU_DEVICE_MPU6050:
        return mpu6050_last_who_am_i();

    case IMU_DEVICE_LSM6DSO:
        return lsm6dso_last_who_am_i();

    default:
        return 0;
    }
}

/* ============================================================================
 * BOARD MOUNTING -> FRD BODY FRAME
 *
 * The flight code (control/attitude.c) works in FRD: x = forward, y = right,
 * z = DOWN. A chip lying flat reports +1 g on its own Z (Z up), so its axes
 * must be turned into FRD here, once, for every driver.
 *
 * For each FRD axis: which chip axis feeds it (0 = X, 1 = Y, 2 = Z) and the
 * sign.
 *
 * THIS DRONE: the LSM6DSO module is mounted CHIP FACING DOWN, with the chip's
 * +X arrow pointing to the drone's FRONT (a 180 deg flip about X).  Then
 * chip +Y points RIGHT and chip +Z points DOWN, which is already FRD:
 *     forward = +X,  right = +Y,  down = +Z
 * (Confirmed on hardware 2026-12-08: flat on the table the chip read
 *  Z = -966 mg in its own frame, i.e. gravity on chip -Z.)
 *
 * A chip mounted FACING UP with +X forward would instead need
 *     forward = +X,  right = -Y,  down = -Z   (Y and Z signs -1).
 *
 * CHECK IT (props off, Lattice GCS "Sensors" box, drone on a flat table):
 *   flat                    -> accel z about -1000, roll and pitch about 0
 *   tilt RIGHT side down    -> roll goes POSITIVE
 *   lift the NOSE           -> pitch goes POSITIVE
 *   turn nose RIGHT (CW from above) -> gyro z POSITIVE while turning
 * If one is wrong, change the numbers below (keep an even number of '-1'
 * flips when the axes are not swapped, otherwise left/right gets mirrored).
 *
 * The laptop simulators already produce FRD data and build with
 * -DIMU_INPUT_IS_FRD, which skips this mapping.
 * ========================================================================== */
#define IMU_FRD_X_FROM   0      /* forward <- chip X  */
#define IMU_FRD_X_SIGN   (+1)
#define IMU_FRD_Y_FROM   1      /* right   <- chip +Y (chip upside down) */
#define IMU_FRD_Y_SIGN   (+1)
#define IMU_FRD_Z_FROM   2      /* down    <- chip +Z (chip upside down) */
#define IMU_FRD_Z_SIGN   (+1)

#ifndef IMU_INPUT_IS_FRD
static void map_axes_i32(int32_t v[3])
{
    int32_t in[3] = { v[0], v[1], v[2] };
    v[0] = IMU_FRD_X_SIGN * in[IMU_FRD_X_FROM];
    v[1] = IMU_FRD_Y_SIGN * in[IMU_FRD_Y_FROM];
    v[2] = IMU_FRD_Z_SIGN * in[IMU_FRD_Z_FROM];
}

static int16_t neg16(int32_t sign, int16_t x)
{
    if (sign >= 0)
        return x;
    return (x == INT16_MIN) ? INT16_MAX : (int16_t)(-x);
}

static void map_axes_i16(int16_t v[3])
{
    int16_t in[3] = { v[0], v[1], v[2] };
    v[0] = neg16(IMU_FRD_X_SIGN, in[IMU_FRD_X_FROM]);
    v[1] = neg16(IMU_FRD_Y_SIGN, in[IMU_FRD_Y_FROM]);
    v[2] = neg16(IMU_FRD_Z_SIGN, in[IMU_FRD_Z_FROM]);
}
#endif

void imu_publish(const imu_data_t *data)
{
    if (data == NULL)
        return;

    latest_data = *data;

#ifndef IMU_INPUT_IS_FRD
    map_axes_i32(latest_data.accel_mg);
    map_axes_i32(latest_data.gyro_mdps);
    map_axes_i16(latest_data.accel_raw);
    map_axes_i16(latest_data.gyro_raw);
#endif

    latest_data.valid = true;
    data_available = true;
}

bool imu_get_latest(imu_data_t *data)
{
    if (data == NULL || !data_available)
        return false;

    *data = latest_data;
    return true;
}
