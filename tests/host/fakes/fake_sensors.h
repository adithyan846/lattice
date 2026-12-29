/***********************************************************************************
 * FILE ID         : fake_sensors.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Sensor stand-ins for the tests that run the real preflight.c
 *                   and orchestrator.c (include once, in the test's .c file).
 ***********************************************************************************/
#ifndef LATTICE_FAKE_SENSORS_H
#define LATTICE_FAKE_SENSORS_H

#include "barometer.h"
#include "bmp280.h"
#include "compass.h"
#include "hal_timer.h"
#include "imu.h"

#include <string.h>

/* ---- sensors: nothing connected, except the IMU once g_imu_there is set ---- */
static bool g_imu_there;
int board_init(void)                            { return 0; }
int imu_init(void)                              { return g_imu_there ? 0 : -1; }
int imu_update(void)                            { return g_imu_there ? 0 : -1; }
int imu_calibrate(void)                         { return 0; }
imu_device_t imu_device_selected(void)
{
    return g_imu_there ? IMU_DEVICE_LSM6DSO : IMU_DEVICE_NONE;
}
bool imu_get_latest(imu_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->accel_mg[2] = -1000;                     /* flat and still, FRD */
    d->timestamp_ms = (uint32_t)hal_time_ms();
    d->valid = g_imu_there;
    return g_imu_there;
}
const char *imu_device_name(void)               { return "none"; }
uint8_t imu_last_device_id(void)                { return 0; }
int barometer_init(void)                        { return -1; }
int barometer_update(void)                      { return -1; }
int barometer_start_continuous(void)            { return -1; }
int barometer_poll(void)                        { return -1; }
bool barometer_get_latest(barometer_data_t *d)  { (void)d; return false; }
uint8_t bmp280_last_chip_id(void)               { return 0; }
bool bmp280_is_bme280(void)                     { return false; }
int compass_init(void)                          { return COMPASS_ERR_NOT_FOUND; }
int compass_update(void)                        { return COMPASS_ERR_BUS; }
bool compass_get_latest(compass_data_t *d)      { (void)d; return false; }
const char *compass_device_name(void)           { return "none"; }
uint8_t compass_last_device_id(void)            { return 0; }

#endif
