#include "gps.h"
#include "m10q.h"
#include "board.h"
#include "hal_errno.h"
#include "hal_timer.h"

#include <stddef.h>

/*
 * GPS INTERFACE
 *
 * Device: u-blox SAM-M10Q on BOARD_GPS_UART (devices/m10q).
 * Same pattern as the IMU / barometer interfaces: the driver publishes each
 * solution here, consumers read the latest copy.
 */

#define GPS_ALIVE_MS    1000U       /* 5 Hz solutions: 1 s = several missed */

static gps_data_t latest_data;
static bool data_available = false;
static bool ready = false;

bool gps_enabled(void)
{
    return BOARD_GPS_ENABLED;
}

int gps_init(void)
{
    data_available = false;
    ready = false;
    if (!gps_enabled())
        return -ENODEV;             /* no port in board/ports.h */

    int ret = m10q_init(BOARD_GPS_UART);
    ready = (ret == 0);
    return ret;
}

bool gps_ready(void)
{
    return ready;
}

int gps_update(void)
{
    if (!gps_enabled())
        return -ENODEV;
    return m10q_update();
}

void gps_publish(const gps_data_t *data)
{
    if (data == NULL)
        return;
    latest_data = *data;
    latest_data.valid = true;
    data_available = true;
}

bool gps_get_latest(gps_data_t *data)
{
    if (data == NULL || !data_available)
        return false;
    *data = latest_data;
    return true;
}

bool gps_alive(uint32_t now_ms)
{
    return data_available &&
           (uint32_t)(now_ms - latest_data.timestamp_ms) < GPS_ALIVE_MS;
}

const char *gps_device_name(void)   { return "SAM-M10Q"; }
uint32_t gps_baud(void)             { return m10q_baud(); }
uint32_t gps_nmea_sentences(void)   { return m10q_nmea_sentences(); }

const char *gps_fix_name(gps_fix_t fix)
{
    switch (fix)
    {
    case GPS_FIX_NONE:           return "no fix";
    case GPS_FIX_DEAD_RECKONING: return "DR";
    case GPS_FIX_2D:             return "2D";
    case GPS_FIX_3D:             return "3D";
    case GPS_FIX_GNSS_DR:        return "3D+DR";
    case GPS_FIX_TIME_ONLY:      return "time";
    default:                     return "?";
    }
}
