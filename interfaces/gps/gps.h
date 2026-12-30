#ifndef LATTICE_GPS_H
#define LATTICE_GPS_H

#include <stdint.h>
#include <stdbool.h>

/*
 * GPS INTERFACE
 *
 * Integer units only (soft-float is unreliable on THEJAS32):
 *   position    1e-7 degree      (u-blox native, ~1.1 cm at the equator)
 *   heights     millimetres
 *   speeds      millimetres / second
 *   heading     1e-5 degree
 */

typedef enum
{
    GPS_FIX_NONE = 0,
    GPS_FIX_DEAD_RECKONING = 1,
    GPS_FIX_2D = 2,
    GPS_FIX_3D = 3,
    GPS_FIX_GNSS_DR = 4,
    GPS_FIX_TIME_ONLY = 5,
} gps_fix_t;

typedef struct
{
    gps_fix_t fix;
    bool      fix_ok;           /* receiver says the fix is within limits */
    uint8_t   num_sv;           /* satellites used in the solution        */

    int32_t   lat_e7;
    int32_t   lon_e7;
    int32_t   alt_msl_mm;
    uint32_t  h_acc_mm;         /* horizontal accuracy estimate           */
    uint32_t  v_acc_mm;

    int32_t   vel_n_mms;
    int32_t   vel_e_mms;
    int32_t   vel_d_mms;
    int32_t   ground_speed_mms;
    int32_t   heading_e5;       /* heading of motion                       */
    uint16_t  pdop_e2;          /* position DOP x 100                      */

    uint32_t  itow_ms;          /* GPS time of week                        */
    uint32_t  timestamp_ms;     /* hal_time_ms() when received             */
    bool      valid;
} gps_data_t;

/* The GPS has a port in this build (PORT_GPS_UART, board/ports.h).  When false, the
 * functions below never touch a UART and gps_init() returns -ENODEV. */
bool gps_enabled(void);

/* Find and configure the receiver.  Blocks up to ~1 s while it tries the
 * possible baud rates.  0 = found and configured, < 0 = no answer. */
int gps_init(void);

/* The last gps_init() found the receiver.  Never waits. */
bool gps_ready(void);

/* Non-blocking: decode whatever has arrived.  Call every loop pass.
 * Returns the number of new position solutions (0 is normal), < 0 on error. */
int gps_update(void);

/* Sensor data bus operations (same pattern as imu / barometer). */
void gps_publish(const gps_data_t *data);
bool gps_get_latest(gps_data_t *data);

/* true when a solution arrived within the last second. */
bool gps_alive(uint32_t now_ms);

/* Diagnostics. */
const char *gps_device_name(void);
uint32_t    gps_baud(void);             /* baud the receiver answered at */
uint32_t    gps_nmea_sentences(void);   /* NMEA seen: config not applied */

const char *gps_fix_name(gps_fix_t fix);

#endif
