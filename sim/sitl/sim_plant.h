#ifndef SIM_PLANT_H
#define SIM_PLANT_H

#include <stdint.h>
#include <stdbool.h>

#include "imu.h"
#include "barometer.h"

/* ============================================================================
 * SITL VEHICLE PLANT
 *
 * 6-DOF rigid body with a Quad-X motor model, ground contact, drag and
 * sensor synthesis.  Units are SI internally; the public sensor functions
 * emit the exact integer units the firmware interfaces expect.
 *
 * Frame contract:
 *   body  = FRD  (+x forward, +y right, +z down)
 *   world = NED  (+x north, +y east, +z down)
 *
 *   level, stationary accelerometer = (0, 0, -1000) mg
 *   +gyro z = nose right
 *   +roll = right side down, +pitch = nose up
 * ========================================================================== */

typedef struct
{
    double mass_kg;
    double inertia_kgm2[3];        /* Ixx, Iyy, Izz */
    double arm_m;                  /* CG to motor along x and y */
    double max_thrust_n;           /* per motor at 2000 us */
    double yaw_torque_nm_per_n;    /* yaw moment per N of differential thrust */
    double motor_tau_s;            /* first-order motor lag (0 = instant) */
    double linear_drag_n_per_mps;
    double angular_drag_nm_per_radps;
    double gravity_mps2;

    double initial_alt_m;
    double initial_euler_deg[3];   /* roll, pitch, yaw */
    double initial_vel_ned_mps[3];

    double gyro_bias_dps[3];
    double gyro_noise_dps;         /* 1 sigma */
    double accel_noise_mg;         /* 1 sigma */
    double baro_noise_pa;          /* 1 sigma */
    double baro_offset_pa;

    bool quantize;                 /* emulate LSM6DSO LSB sizes */
    bool imu_dropout;
    bool baro_dropout;

    uint32_t seed;
} sim_plant_config_t;

typedef struct
{
    uint32_t t_us;
    double pos_ned_m[3];
    double vel_ned_m[3];
    double euler_deg[3];           /* roll, pitch, yaw */
    double omega_dps[3];           /* body rates */
    double thrust_n[4];
    double wind_ned_mps[3];        /* mean + gust, now */
    bool on_ground;
} sim_truth_t;

void sim_plant_default_config(sim_plant_config_t *cfg);

void sim_plant_init(const sim_plant_config_t *cfg);
void sim_plant_reset(void);

/* Advance the rigid body by exactly dt seconds.  Fixed step, no sleeping. */
void sim_plant_step(double dt);

/* Latest motor command from the ESC driver, 1000..2000 us. */
void sim_plant_set_motors(const uint16_t pulse_us[4]);

/* Sensor endpoints consumed by the simulated device drivers. */
bool sim_plant_read_imu(imu_data_t *out);
bool sim_plant_read_baro(barometer_data_t *out);

/* Ground truth for logs and the viewer. */
void sim_plant_truth(sim_truth_t *out);

/* SITL faults / scenario helpers. */
void sim_plant_set_imu_dropout(bool dropout);
void sim_plant_set_baro_dropout(bool dropout);

/* Wind (off by default).  Air moves at mean + gust; drag follows the speed
 * through the air.  gust_mps is the 1-sigma size of a slowly changing random
 * part (north and east, 2 s memory, cut at 2.5 sigma).  Own random stream:
 * without wind every older scenario stays exactly as it was.
 * On the ground, static friction then also stops the wind from pushing. */
void sim_plant_set_wind(double north_mps, double east_mps, double gust_mps);

/* Hover throttle for this plant (0..1). */
double sim_plant_hover_throttle(void);

#endif
