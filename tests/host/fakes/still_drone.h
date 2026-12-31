/* Sensors of a flat, still drone, for tests that run the real flight loop: IMU and
 * barometer work, no compass, no GPS, no receiver.  Include it in one .c file. */
#ifndef LATTICE_STILL_DRONE_H
#define LATTICE_STILL_DRONE_H

#include "test.h"
#include "fake_hal.h"
#include "orchestrator.h"
#include "events.h"
#include "imu.h"
#include "barometer.h"
#include "bmp280.h"
#include "compass.h"
#include "gps.h"
#include "hal_timer.h"
#include "board.h"

int board_init(void)                            { return 0; }
int imu_init(void)                              { return 0; }
int imu_update(void)                            { return 0; }
int imu_calibrate(void)                         { return 0; }
imu_device_t imu_device_selected(void)          { return IMU_DEVICE_LSM6DSO; }
const char *imu_device_name(void)               { return "fake"; }
uint8_t imu_last_device_id(void)                { return 0; }
bool imu_get_latest(imu_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->accel_mg[2] = -1000;
    d->valid = true;
    return true;
}
int barometer_init(void)                        { return 0; }
int barometer_start_continuous(void)            { return 0; }
int barometer_poll(void)                        { return 0; }
int barometer_update(void)                      { return 0; }
uint8_t bmp280_last_chip_id(void)               { return 0; }
bool barometer_get_latest(barometer_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->timestamp_ms = (uint32_t)hal_time_ms();
    d->valid = true;
    return true;
}
int compass_init(void)                          { return COMPASS_ERR_NOT_FOUND; }
int compass_update(void)                        { return COMPASS_ERR_BUS; }
bool compass_can_background(void)               { return false; }
int compass_bg_start(void)                      { return COMPASS_ERR_BUS; }
int compass_bg_poll(void)                       { return COMPASS_ERR_BUS; }
bool compass_get_latest(compass_data_t *d)      { (void)d; return false; }
const char *compass_device_name(void)           { return "none"; }
bool gps_enabled(void)                          { return false; }
bool gps_ready(void)                            { return false; }
int gps_update(void)                            { return -1; }
bool gps_get_latest(gps_data_t *d)              { (void)d; return false; }
bool gps_alive(uint32_t now_ms)                 { (void)now_ms; return false; }
uint32_t gps_baud(void)                         { return 0; }
const char *gps_device_name(void)               { return "none"; }
const char *gps_fix_name(gps_fix_t fix)         { (void)fix; return "none"; }

/* The flight loop for this long, 2 ms per step. */
static inline void run(uint32_t ms)
{
    for (uint32_t k = 0; k < ms / 2U; k++)
        orchestrator_step();
}

/* Newest event with this code after event number `after`; how many there are. */
static inline int find_events(uint16_t after, uint8_t code, event_t *last)
{
    int n = 0;
    for (uint16_t s = after; s != events_latest(); )
    {
        event_t e;
        if (events_get(++s, &e) && e.code == code)
        {
            *last = e;
            n++;
        }
    }
    return n;
}

static inline void still_drone_reset(void)
{
    fake_uart_reset();
    fake_flash_reset();
    fake_pwm_reset();
    fake_time_set_us(1000000);
    fake_time_auto_us(20);                      /* the loop waits for its next tick */
}

#endif
