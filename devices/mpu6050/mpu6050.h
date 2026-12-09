#ifndef LATTICE_MPU6050_H
#define LATTICE_MPU6050_H

#include <stdint.h>
#include <stdbool.h>

#include "hal_i2c.h"

/* ============================================================================
 * MPU6050 I2C ADDRESS
 *
 * 0x68 when AD0 is tied low (module default), 0x69 when AD0 is tied high.
 * ========================================================================== */

#define MPU6050_I2C_ADDR_DEFAULT    0x68U
#define MPU6050_I2C_ADDR_ALT        0x69U

/* ============================================================================
 * ERROR CODES
 *
 * All MPU6050 functions return 0 on success or one of these negative codes.
 * HAL I2C errors are reported as MPU6050_ERR_BUS.
 * ========================================================================== */

#define MPU6050_OK                  0
#define MPU6050_ERR_NOT_READY      -1   /* update/calibrate before a good init */
#define MPU6050_ERR_BUS            -2   /* I2C transaction failed / timed out  */
#define MPU6050_ERR_WHO_AM_I       -3   /* WHO_AM_I read back 0x00 or 0xFF      */
#define MPU6050_ERR_INVALID        -4   /* NULL pointer or bad argument         */

/* ============================================================================
 * CALIBRATION OFFSETS
 *
 * Raw LSB values subtracted from every sample.  Gyro offsets are the measured
 * bias, accelerometer offsets remove the difference from the ideal gravity
 * vector on the axis that points up while the board is flat.
 * ========================================================================== */

typedef struct
{
    int16_t accel[3];
    int16_t gyro[3];
} mpu6050_offsets_t;

/*
 * The I2C bus must already be configured (100 kHz is what the working
 * bring-up used) by the platform layer before calling mpu6050_init().
 *
 * mpu6050_init() configures the device but does not calibrate it: offsets start
 * at zero.  Call mpu6050_calibrate() with the board flat and still to measure
 * them (about 4 s), or load previously saved offsets with mpu6050_set_offsets().
 */
int mpu6050_init(hal_i2c_bus_t bus);
int mpu6050_init_addr(hal_i2c_bus_t bus, uint8_t addr_7bit);

/* Read one sample, apply offsets and publish it through the IMU interface. */
int mpu6050_update(void);

/* Collect samples, reject glitches/motion and store the resulting offsets.
 * Never fails on noisy data: it falls back to gyro-only bias from the median. */
int mpu6050_calibrate(void);

int mpu6050_get_offsets(mpu6050_offsets_t *offsets);
int mpu6050_set_offsets(const mpu6050_offsets_t *offsets);

/* Last WHO_AM_I byte read during init, for diagnostics. */
uint8_t mpu6050_last_who_am_i(void);

/* Last temperature converted to 0.01 C during mpu6050_update(). */
int32_t mpu6050_last_temperature_centi_c(void);

/* True when the part reported 0x68 (genuine MPU6050 temperature formula). */
bool mpu6050_is_genuine(void);

#endif
