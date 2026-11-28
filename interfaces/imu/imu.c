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
 *     MPU6050 on BOARD_I2C_IMU_BUS (I2C0)
 *     LSM6DSO on BOARD_SPI_IMU_BUS (SPI1)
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

void imu_publish(const imu_data_t *data)
{
    if (data == NULL)
        return;

    latest_data = *data;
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
