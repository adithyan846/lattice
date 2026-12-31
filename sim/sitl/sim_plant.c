#include "sim_plant.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define SIM_PI              3.14159265358979323846
#define SIM_DEG_PER_RAD     (180.0 / SIM_PI)
#define SIM_RAD_PER_DEG     (SIM_PI / 180.0)

/* LSM6DSO full-scale LSB sizes used by the real driver. */
#define LSM_GYRO_LSB_MDPS   (2000.0 * 1000.0 / 32768.0)   /* 61.04 mdps */
#define LSM_ACCEL_LSB_MG    (16.0 * 1000.0 / 32768.0)     /* 0.488 mg  */

typedef struct
{
    sim_plant_config_t cfg;

    double q[4];                 /* body -> world, (w, x, y, z) */
    double omega[3];             /* body rad/s */
    double vel[3];               /* NED m/s */
    double pos[3];               /* NED m */
    double accel_ned[3];         /* effective NED acceleration, from integration */
    double thrust[4];            /* N after motor lag */
    uint16_t pulse_us[4];
    uint32_t rng;
    double time_s;
    bool on_ground;

    bool windy;
    double wind_mean[2];         /* north, east, m/s */
    double gust_sigma;
    double gust[2];
    uint32_t wind_rng;
} sim_plant_t;

static sim_plant_t g_plant;

/* ============================================================================
 * SMALL MATH HELPERS
 * ========================================================================== */

static double clamp_d(double v, double lo, double hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static double clamp01(double v)
{
    return clamp_d(v, 0.0, 1.0);
}

static uint32_t rng_next(sim_plant_t *p)
{
    uint32_t x = p->rng;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;

    p->rng = x ? x : 0x6D2B79F5U;
    return p->rng;
}

static double rng_unit(sim_plant_t *p)
{
    return (double)(rng_next(p) >> 8) * (1.0 / 16777216.0);
}

/* Box-Muller, unit variance. */
static double rng_gauss(sim_plant_t *p)
{
    double u1 = rng_unit(p);
    double u2 = rng_unit(p);

    if (u1 < 1.0e-12)
        u1 = 1.0e-12;

    return sqrt(-2.0 * log(u1)) * cos(2.0 * SIM_PI * u2);
}

/* The same from the wind's own stream, so the sensor noise is not disturbed. */
static double wind_gauss(sim_plant_t *p)
{
    uint32_t sensor_rng = p->rng;
    p->rng = p->wind_rng;
    double g = rng_gauss(p);
    p->wind_rng = p->rng;
    p->rng = sensor_rng;
    return g;
}

static void wind_step(sim_plant_t *p, double dt)
{
    const double tau = 2.0;

    for (uint32_t i = 0; i < 2 && p->gust_sigma > 0.0; i++)
    {
        p->gust[i] += -p->gust[i] * dt / tau
                    + p->gust_sigma * sqrt(2.0 * dt / tau) * wind_gauss(p);
    }
}

/* Speed of the air over the ground, NED. */
static void wind_now(const sim_plant_t *p, double w[3])
{
    double most = 2.5 * p->gust_sigma;

    w[0] = w[1] = w[2] = 0.0;
    for (uint32_t i = 0; i < 2 && p->windy; i++)
        w[i] = p->wind_mean[i] + fmax(-most, fmin(most, p->gust[i]));
}

static void quat_identity(double q[4])
{
    q[0] = 1.0;
    q[1] = 0.0;
    q[2] = 0.0;
    q[3] = 0.0;
}

static void quat_normalise(double q[4])
{
    double n = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];

    if (n < 1.0e-12)
    {
        quat_identity(q);
        return;
    }

    n = 1.0 / sqrt(n);
    q[0] *= n;
    q[1] *= n;
    q[2] *= n;
    q[3] *= n;
}

static void quat_from_euler_deg(double q[4], const double euler_deg[3])
{
    double r = euler_deg[0] * SIM_RAD_PER_DEG * 0.5;
    double p = euler_deg[1] * SIM_RAD_PER_DEG * 0.5;
    double y = euler_deg[2] * SIM_RAD_PER_DEG * 0.5;

    double cr = cos(r), sr = sin(r);
    double cp = cos(p), sp = sin(p);
    double cy = cos(y), sy = sin(y);

    /* ZYX: yaw * pitch * roll */
    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;

    quat_normalise(q);
}

static void quat_to_euler_deg(const double q[4], double euler_deg[3])
{
    double w = q[0], x = q[1], y = q[2], z = q[3];

    double sinr_cosp = 2.0 * (w * x + y * z);
    double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    double roll = atan2(sinr_cosp, cosr_cosp);

    double sinp = 2.0 * (w * y - z * x);
    sinp = clamp_d(sinp, -1.0, 1.0);
    double pitch = asin(sinp);

    double siny_cosp = 2.0 * (w * z + x * y);
    double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    double yaw = atan2(siny_cosp, cosy_cosp);

    euler_deg[0] = roll * SIM_DEG_PER_RAD;
    euler_deg[1] = pitch * SIM_DEG_PER_RAD;
    euler_deg[2] = yaw * SIM_DEG_PER_RAD;
}

static void quat_to_rot(const double q[4], double r[3][3])
{
    double w = q[0], x = q[1], y = q[2], z = q[3];

    r[0][0] = 1.0 - 2.0 * (y * y + z * z);
    r[0][1] = 2.0 * (x * y - w * z);
    r[0][2] = 2.0 * (x * z + w * y);

    r[1][0] = 2.0 * (x * y + w * z);
    r[1][1] = 1.0 - 2.0 * (x * x + z * z);
    r[1][2] = 2.0 * (y * z - w * x);

    r[2][0] = 2.0 * (x * z - w * y);
    r[2][1] = 2.0 * (y * z + w * x);
    r[2][2] = 1.0 - 2.0 * (x * x + y * y);
}

static void rot_mul_v(const double r[3][3], const double v[3], double out[3])
{
    out[0] = r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2];
    out[1] = r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2];
    out[2] = r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2];
}

static void rot_t_mul_v(const double r[3][3], const double v[3], double out[3])
{
    out[0] = r[0][0] * v[0] + r[1][0] * v[1] + r[2][0] * v[2];
    out[1] = r[0][1] * v[0] + r[1][1] * v[1] + r[2][1] * v[2];
    out[2] = r[0][2] * v[0] + r[1][2] * v[1] + r[2][2] * v[2];
}

/* ============================================================================
 * LIFECYCLE
 * ========================================================================== */

void sim_plant_default_config(sim_plant_config_t *cfg)
{
    if (cfg == NULL)
        return;

    memset(cfg, 0, sizeof(*cfg));

    cfg->mass_kg = 1.0;
    cfg->inertia_kgm2[0] = 0.020;
    cfg->inertia_kgm2[1] = 0.020;
    cfg->inertia_kgm2[2] = 0.035;
    cfg->arm_m = 0.125;
    cfg->max_thrust_n = 7.5;               /* ~3:1 thrust to weight */
    cfg->yaw_torque_nm_per_n = 0.02;
    cfg->motor_tau_s = 0.020;
    cfg->linear_drag_n_per_mps = 0.15;
    cfg->angular_drag_nm_per_radps = 0.002;
    cfg->gravity_mps2 = 9.80665;

    cfg->initial_alt_m = 1.0;
    cfg->initial_euler_deg[0] = 0.0;
    cfg->initial_euler_deg[1] = 0.0;
    cfg->initial_euler_deg[2] = 0.0;

    cfg->gyro_bias_dps[0] = 0.35;
    cfg->gyro_bias_dps[1] = -0.25;
    cfg->gyro_bias_dps[2] = 0.15;
    cfg->gyro_noise_dps = 0.06;
    cfg->accel_noise_mg = 1.5;
    cfg->baro_noise_pa = 2.0;
    cfg->baro_offset_pa = 0.0;

    cfg->quantize = true;
    cfg->imu_dropout = false;
    cfg->baro_dropout = false;
    cfg->seed = 0x12345678U;
}

void sim_plant_init(const sim_plant_config_t *cfg)
{
    if (cfg != NULL)
        g_plant.cfg = *cfg;
    else
        sim_plant_default_config(&g_plant.cfg);

    sim_plant_reset();
}

void sim_plant_reset(void)
{
    memset(g_plant.q, 0, sizeof(g_plant.q));
    memset(g_plant.omega, 0, sizeof(g_plant.omega));
    memset(g_plant.vel, 0, sizeof(g_plant.vel));
    memset(g_plant.pos, 0, sizeof(g_plant.pos));
    memset(g_plant.thrust, 0, sizeof(g_plant.thrust));

    for (uint32_t i = 0; i < 4; i++)
        g_plant.pulse_us[i] = 1000;

    quat_from_euler_deg(g_plant.q, g_plant.cfg.initial_euler_deg);

    for (uint32_t i = 0; i < 3; i++)
        g_plant.vel[i] = g_plant.cfg.initial_vel_ned_mps[i];

    /* NED: down is positive, so altitude is negative z. */
    g_plant.pos[2] = -g_plant.cfg.initial_alt_m;
    g_plant.on_ground = (g_plant.cfg.initial_alt_m <= 0.001);

    g_plant.rng = g_plant.cfg.seed ? g_plant.cfg.seed : 0x6D2B79F5U;
    g_plant.time_s = 0.0;
    g_plant.windy = false;
}

/* ============================================================================
 * DYNAMICS
 * ========================================================================== */

void sim_plant_set_motors(const uint16_t pulse_us[4])
{
    if (pulse_us == NULL)
        return;

    for (uint32_t i = 0; i < 4; i++)
        g_plant.pulse_us[i] = (uint16_t)clamp_d(pulse_us[i], 1000.0, 2000.0);
}

void sim_plant_step(double dt)
{
    if (dt <= 0.0)
        return;

    const sim_plant_config_t *cfg = &g_plant.cfg;

    g_plant.time_s += dt;

    /* ---- motors: pulse width -> thrust, with first-order lag ---- */
    double total_thrust = 0.0;

    for (uint32_t i = 0; i < 4; i++)
    {
        double u = clamp01(((double)g_plant.pulse_us[i] - 1000.0) / 1000.0);
        double target = cfg->max_thrust_n * u;

        if (cfg->motor_tau_s > 0.0)
        {
            double alpha = dt / (cfg->motor_tau_s + dt);
            g_plant.thrust[i] += (target - g_plant.thrust[i]) * alpha;
        }
        else
        {
            g_plant.thrust[i] = target;
        }

        total_thrust += g_plant.thrust[i];
    }

    /* ---- body -> world rotation ---- */
    double r[3][3];
    quat_to_rot(g_plant.q, r);

    /* ---- translational dynamics ---- */
    double f_body[3] = { 0.0, 0.0, -total_thrust };
    double f_ned[3];
    rot_mul_v(r, f_body, f_ned);

    double a_ned[3];
    double wind[3];
    wind_step(&g_plant, dt);
    wind_now(&g_plant, wind);

    for (uint32_t i = 0; i < 3; i++)
    {
        a_ned[i] = f_ned[i] / cfg->mass_kg
                 - cfg->linear_drag_n_per_mps * (g_plant.vel[i] - wind[i]) / cfg->mass_kg;
    }

    a_ned[2] += cfg->gravity_mps2;

    for (uint32_t i = 0; i < 3; i++)
    {
        g_plant.vel[i] += a_ned[i] * dt;
        g_plant.pos[i] += g_plant.vel[i] * dt;
    }

    /* ---- motor torques (Quad-X) ---- */
    double f1 = g_plant.thrust[0];   /* rear right  CW  */
    double f2 = g_plant.thrust[1];   /* front right CCW */
    double f3 = g_plant.thrust[2];   /* rear left   CCW */
    double f4 = g_plant.thrust[3];   /* front left  CW  */

    double tau[3];
    tau[0] = cfg->arm_m * (f3 + f4 - f1 - f2);
    tau[1] = cfg->arm_m * (f2 + f4 - f1 - f3);
    tau[2] = cfg->yaw_torque_nm_per_n * (f2 + f3 - f1 - f4);

    for (uint32_t i = 0; i < 3; i++)
        tau[i] -= cfg->angular_drag_nm_per_radps * g_plant.omega[i];

    /* omega_dot = I^-1 (tau - omega x (I omega)) */
    double iw[3] =
    {
        cfg->inertia_kgm2[0] * g_plant.omega[0],
        cfg->inertia_kgm2[1] * g_plant.omega[1],
        cfg->inertia_kgm2[2] * g_plant.omega[2],
    };

    double gyro_term[3] =
    {
        g_plant.omega[1] * iw[2] - g_plant.omega[2] * iw[1],
        g_plant.omega[2] * iw[0] - g_plant.omega[0] * iw[2],
        g_plant.omega[0] * iw[1] - g_plant.omega[1] * iw[0],
    };

    for (uint32_t i = 0; i < 3; i++)
    {
        double omega_dot = (tau[i] - gyro_term[i]) / cfg->inertia_kgm2[i];
        g_plant.omega[i] += omega_dot * dt;
    }

    /* ---- quaternion integration ---- */
    double w = g_plant.q[0], x = g_plant.q[1];
    double y = g_plant.q[2], z = g_plant.q[3];
    double ox = g_plant.omega[0], oy = g_plant.omega[1], oz = g_plant.omega[2];

    double qd[4];
    qd[0] = -0.5 * (x * ox + y * oy + z * oz);
    qd[1] =  0.5 * (w * ox + y * oz - z * oy);
    qd[2] =  0.5 * (w * oy + z * ox - x * oz);
    qd[3] =  0.5 * (w * oz + x * oy - y * ox);

    for (uint32_t i = 0; i < 4; i++)
        g_plant.q[i] += qd[i] * dt;

    quat_normalise(g_plant.q);

    /* ---- ground contact: NED z = 0 is the ground ---- */
    if (g_plant.pos[2] > 0.0)
    {
        g_plant.pos[2] = 0.0;

        if (g_plant.vel[2] > 0.0)
            g_plant.vel[2] = 0.0;

        double damp = exp(-dt / 0.05);
        g_plant.vel[0] *= damp;
        g_plant.vel[1] *= damp;

        for (uint32_t i = 0; i < 3; i++)
            g_plant.omega[i] *= damp;

        if (g_plant.windy && fabs(g_plant.vel[0]) < 0.1 && fabs(g_plant.vel[1]) < 0.1)
            g_plant.vel[0] = g_plant.vel[1] = 0.0;      /* static friction */
    }

    g_plant.on_ground = (g_plant.pos[2] >= -0.001);
}

/* ============================================================================
 * SENSOR SYNTHESIS
 * ========================================================================== */

bool sim_plant_read_imu(imu_data_t *out)
{
    if (out == NULL || g_plant.cfg.imu_dropout)
        return false;

    const sim_plant_config_t *cfg = &g_plant.cfg;

    memset(out, 0, sizeof(*out));

    double t_us = g_plant.time_s * 1000000.0;

    /* gyro: body rate + bias + noise */
    double gyro_dps[3];

    for (uint32_t i = 0; i < 3; i++)
    {
        gyro_dps[i] = g_plant.omega[i] * SIM_DEG_PER_RAD
                    + cfg->gyro_bias_dps[i]
                    + rng_gauss(&g_plant) * cfg->gyro_noise_dps;
    }

    /* specific force: a - gravity, expressed in the body frame */
    double r[3][3];
    quat_to_rot(g_plant.q, r);

    double wind[3];
    wind_now(&g_plant, wind);

    double f_ned[3] =
    {
        -cfg->linear_drag_n_per_mps * (g_plant.vel[0] - wind[0]) / cfg->mass_kg,
        -cfg->linear_drag_n_per_mps * (g_plant.vel[1] - wind[1]) / cfg->mass_kg,
        -cfg->linear_drag_n_per_mps * (g_plant.vel[2] - wind[2]) / cfg->mass_kg,
    };

    /* The drag term is already part of acceleration; thrust must be added
     * separately so the accelerometer sees the motor force. */
    double f_body_thrust[3] =
    {
        0.0,
        0.0,
        -(g_plant.thrust[0] + g_plant.thrust[1] +
          g_plant.thrust[2] + g_plant.thrust[3]) / cfg->mass_kg,
    };

    double f_ned_thrust[3];
    rot_mul_v(r, f_body_thrust, f_ned_thrust);

    /* An accelerometer does not feel gravity itself, only the other forces:
     * thrust and drag in the air, plus the push of the ground when landed.
     * So it reads about 1 g in a hover, less than 1 g while starting to fall,
     * and exactly 1 g at rest on the ground.  (Landing shock not modelled.) */
    double specific_ned[3] =
    {
        f_ned_thrust[0] + f_ned[0],
        f_ned_thrust[1] + f_ned[1],
        f_ned_thrust[2] + f_ned[2],
    };

    if (g_plant.on_ground)
    {
        /* NED: up is negative.  The ground carries the weight that thrust
         * does not; it can push but never pull. */
        double support = cfg->gravity_mps2 + specific_ned[2];
        if (support > 0.0)
        {
            specific_ned[2] -= support;
            if (g_plant.windy && g_plant.vel[0] == 0.0 && g_plant.vel[1] == 0.0)
                specific_ned[0] = specific_ned[1] = 0.0;    /* friction holds it */
        }
    }

    /* Store for next step's accelerometer integration (optional). */
    for (uint32_t i = 0; i < 3; i++)
        g_plant.accel_ned[i] = specific_ned[i];

    double specific_body[3];
    rot_t_mul_v(r, specific_ned, specific_body);

    for (uint32_t i = 0; i < 3; i++)
    {
        double mg = (specific_body[i] / cfg->gravity_mps2) * 1000.0
                  + rng_gauss(&g_plant) * cfg->accel_noise_mg;

        if (cfg->quantize)
            mg = round(mg / LSM_ACCEL_LSB_MG) * LSM_ACCEL_LSB_MG;

        out->accel_mg[i] = (int32_t)lround(mg);

        double mdps = gyro_dps[i] * 1000.0;

        if (cfg->quantize)
            mdps = round(mdps / LSM_GYRO_LSB_MDPS) * LSM_GYRO_LSB_MDPS;

        out->gyro_mdps[i] = (int32_t)lround(mdps);

        int32_t raw_gyro = (int32_t)lround(mdps / LSM_GYRO_LSB_MDPS);
        int32_t raw_accel = (int32_t)lround(mg / LSM_ACCEL_LSB_MG);

        if (raw_gyro > 32767) raw_gyro = 32767;
        if (raw_gyro < -32768) raw_gyro = -32768;
        if (raw_accel > 32767) raw_accel = 32767;
        if (raw_accel < -32768) raw_accel = -32768;

        out->gyro_raw[i] = (int16_t)raw_gyro;
        out->accel_raw[i] = (int16_t)raw_accel;
    }

    out->timestamp_ms = (uint32_t)(t_us / 1000.0);
    out->valid = true;

    return true;
}

bool sim_plant_read_baro(barometer_data_t *out)
{
    if (out == NULL || g_plant.cfg.baro_dropout)
        return false;

    const sim_plant_config_t *cfg = &g_plant.cfg;

    double altitude_m = -g_plant.pos[2];

    /* ISA troposphere. */
    double ratio = 1.0 - 2.25577e-5 * altitude_m;
    ratio = clamp_d(ratio, 0.01, 1.0);

    double pressure = 101325.0 * pow(ratio, 5.25588);
    double temperature_c = 15.0 - 0.0065 * altitude_m;

    pressure += cfg->baro_offset_pa
              + rng_gauss(&g_plant) * cfg->baro_noise_pa;

    if (pressure < 30000.0)
        pressure = 30000.0;
    if (pressure > 110000.0)
        pressure = 110000.0;

    memset(out, 0, sizeof(*out));
    out->pressure_pa = (uint32_t)lround(pressure);
    out->temperature_centi_c = (int32_t)lround(temperature_c * 100.0);
    out->timestamp_ms = (uint32_t)(g_plant.time_s * 1000.0);
    out->valid = true;

    return true;
}

/* ============================================================================
 * TRUTH / HELPERS
 * ========================================================================== */

void sim_plant_truth(sim_truth_t *out)
{
    if (out == NULL)
        return;

    memset(out, 0, sizeof(*out));

    out->t_us = (uint32_t)(g_plant.time_s * 1000000.0);

    for (uint32_t i = 0; i < 3; i++)
    {
        out->pos_ned_m[i] = g_plant.pos[i];
        out->vel_ned_m[i] = g_plant.vel[i];
        out->omega_dps[i] = g_plant.omega[i] * SIM_DEG_PER_RAD;
    }

    quat_to_euler_deg(g_plant.q, out->euler_deg);

    for (uint32_t i = 0; i < 4; i++)
        out->thrust_n[i] = g_plant.thrust[i];

    out->on_ground = g_plant.on_ground;
    wind_now(&g_plant, out->wind_ned_mps);
}

void sim_plant_set_wind(double north_mps, double east_mps, double gust_mps)
{
    g_plant.windy = true;
    g_plant.wind_mean[0] = north_mps;
    g_plant.wind_mean[1] = east_mps;
    g_plant.gust_sigma = gust_mps;
    g_plant.gust[0] = g_plant.gust[1] = 0.0;
    g_plant.wind_rng = g_plant.cfg.seed ^ 0x5EED1234U;
    if (g_plant.wind_rng == 0U)
        g_plant.wind_rng = 1U;
}

void sim_plant_set_imu_dropout(bool dropout)
{
    g_plant.cfg.imu_dropout = dropout;
}

void sim_plant_set_baro_dropout(bool dropout)
{
    g_plant.cfg.baro_dropout = dropout;
}

double sim_plant_hover_throttle(void)
{
    const sim_plant_config_t *cfg = &g_plant.cfg;
    double hover = cfg->mass_kg * cfg->gravity_mps2 / (4.0 * cfg->max_thrust_n);

    return clamp01(hover);
}
