/* sim_gps_compass.h - a GPS receiver and a magnetometer for the simulator.
 *
 * GPS: 5 Hz, each solution describes where the drone was SIM_GPS_DELAY_MS ago.
 *   Noise per axis: 0.3 m white + 0.8 m that wanders slowly (30 s memory),
 *   0.1 m/s on velocity.  The same ASSUMED numbers as tests/host/test_pos_est.c,
 *   not measured on this drone.
 * Compass: 20 Hz, 47 ms old when read, 4 mG noise per axis, plus a small left
 *   over hard iron.  Local field 400 mG, dip 20 deg, declination 0.
 *
 * Own random stream: does not change any older scenario.  Floats are fine here,
 * this never runs on the board. */
#ifndef SIM_GPS_COMPASS_H
#define SIM_GPS_COMPASS_H

#include <stdbool.h>
#include <stdint.h>

#include "compass.h"
#include "gps.h"

#define SIM_GPS_DELAY_MS        120
#define SIM_COMPASS_DELAY_MS    47

/* Where the simulated world's (0, 0) is. */
#define SIM_HOME_LAT_E7         129716000
#define SIM_HOME_LON_E7         775946000

void sim_gps_compass_init(uint32_t seed);

/* Every 1 ms, after the physics. */
void sim_gps_compass_step(uint32_t now_ms);

/* true once per new solution / sample.  A lost GPS sends nothing. */
bool sim_gps_read(gps_data_t *out);
bool sim_compass_read(compass_data_t *out);

void sim_gps_set_lost(bool lost);
void sim_compass_set_lost(bool lost);
/* The next solutions are this far off (a multipath jump), metres. */
void sim_gps_set_jump(double north_m, double east_m);

/* True metres from the world's (0, 0) -> degrees, for mission items. */
void sim_ned_to_latlon(double north_m, double east_m, int32_t *lat_e7, int32_t *lon_e7);

#endif
