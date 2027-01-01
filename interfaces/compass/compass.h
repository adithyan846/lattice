#ifndef LATTICE_COMPASS_H
#define LATTICE_COMPASS_H

#include <stdint.h>
#include <stdbool.h>

/*
 * COMPASS / MAGNETOMETER INTERFACE
 *
 * Device: magnetometer on the GPS module, on the bus set in board/ports.h
 * (BOARD_I2C_COMPASS_BUS, shared with the MPU6050 if one is fitted).
 * Auto-detects IST8310 (0x0C/0x0E), QMC5883L (0x0D), HMC5883L (0x1E) and
 * LIS3MDL (0x1C/0x1E).
 *
 * Integer units only (soft-float is unreliable on THEJAS32):
 *   magnetic field  milli-Gauss (mG), in the FRD body frame:
 *                   x = forward, y = right, z = down
 *   heading         centi-degrees, 0..35999, 0 = magnetic north,
 *                   clockwise positive (level, no tilt compensation)
 */

#define COMPASS_OK                  0
#define COMPASS_ERR_BUS            -1   /* I2C transaction failed / timed out  */
#define COMPASS_ERR_NOT_FOUND      -2   /* no supported chip ACKed on the bus  */
#define COMPASS_ERR_INIT           -3   /* chip found but setup failed         */

typedef enum
{
    COMPASS_DEVICE_NONE = 0,
    COMPASS_DEVICE_IST8310,
    COMPASS_DEVICE_QMC5883L,
    COMPASS_DEVICE_HMC5883L,
    COMPASS_DEVICE_LIS3MDL,
} compass_device_t;

typedef struct
{
    int32_t  mag_mg[3];         /* magnetic field, FRD body frame, mG */

    int16_t  mag_raw[3];        /* raw counts, FRD body frame */

    int32_t  heading_cdeg;      /* 0..35999, level magnetic heading   */

    uint32_t timestamp_ms;
    bool     valid;
} compass_data_t;

/* Probe the bus for a magnetometer and configure it.  0 = ready. */
int compass_init(void);

/* Read one sample.  0 = new sample published, 1 = no new data yet (QMC),
 * < 0 = error. */
int compass_update(void);

/* The same without waiting, so also while armed.  Only the IST8310 can do it:
 * compass_can_background() tells.  Do not mix with compass_update().
 *   start: 0 = running, < 0 = error
 *   poll:  COMPASS_BUSY = running, then as compass_update() */
#define COMPASS_BUSY                2
bool compass_can_background(void);
int compass_bg_start(void);
int compass_bg_poll(void);

/* Sensor data bus operations (same pattern as imu / barometer / gps). */
void compass_publish(const compass_data_t *data);
bool compass_get_latest(compass_data_t *data);

const char *compass_device_name(void);
compass_device_t compass_device_selected(void);
uint8_t compass_last_device_id(void);

#endif
