#ifndef LATTICE_IMU_H
#define LATTICE_IMU_H

#include <stdint.h>
#include <stdbool.h>

/*
 * Axis order is X, Y, Z in the sensor frame.
 *
 * Integer units only: soft-float on the THEJAS32 toolchain returns wrong and
 * non-repeatable results (verified on hardware: the same raw counts gave
 * correct integer values and garbage floats), so no float fields are used.
 */
typedef struct
{
    int32_t gyro_mdps[3];       /* milli-degrees per second */
    int32_t accel_mg[3];        /* milli-g */

    int16_t gyro_raw[3];
    int16_t accel_raw[3];

    uint32_t timestamp_ms;
    bool valid;
} imu_data_t;

/*
 * Supported IMU devices.
 *
 * Auto-detection tries the LSM6DSO first (SPI) and falls back to the MPU6050
 * (I2C).  Use imu_init_device() to force one when both are fitted.
 */
typedef enum
{
    IMU_DEVICE_NONE = 0,
    IMU_DEVICE_MPU6050,
    IMU_DEVICE_LSM6DSO,
} imu_device_t;

/* Interface lifecycle */
int imu_init(void);
int imu_init_device(imu_device_t device);
int imu_update(void);

/* Calibrate the active device if it needs it.  MPU6050 takes ~4.5 s with the
 * board flat and still; LSM6DSO is factory trimmed and returns immediately. */
int imu_calibrate(void);

/* Active device after a successful init, or IMU_DEVICE_NONE. */
imu_device_t imu_device_selected(void);
const char *imu_device_name(void);

/* Last ID byte read by the most recently attempted device, for diagnostics. */
uint8_t imu_last_device_id(void);

/* Sensor data bus operations */
void imu_publish(const imu_data_t *data);
bool imu_get_latest(imu_data_t *data);

#endif
