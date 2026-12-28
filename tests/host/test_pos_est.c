/***********************************************************************************
 * FILE ID         : test_pos_est.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of control/pos_est.c with synthetic GPS and IMU data
 *
 * The truth is computed here in double precision, with its own rotation
 * matrix, so a sign error in pos_est.c cannot hide in shared code.
 ***********************************************************************************/
#include "test.h"
#include "pos_est.h"

#include <math.h>

#define G       9.80665
#define RAD     (3.14159265358979323846 / 180.0)
#define DELAY   120             /* ms: assumed GPS delay in the simulation */

/* --- simulated drone ----------------------------------------------------- */
typedef struct
{
    double   t;                 /* s */
    uint32_t ms0;               /* clock at t = 0 */
    double   p[3], v[3], a[3];  /* NED truth */
    double   roll, pitch, yaw;  /* deg truth */
    double   lat0, lon0, alt0;
    double   accel_bias[3];     /* m/s^2, body */
    double   accel_noise;       /* m/s^2, 1 sigma */
    double   past_p[64][3], past_v[64][3];
    uint32_t tick;
    uint32_t itow;
    pos_est_t est;
    pos_est_input_t in;
} sim_t;

static sim_t S;

static double fx(fix16_t v) { return v / 65536.0; }

static void sim_start(uint32_t ms0)
{
    memset(&S, 0, sizeof(S));
    S.ms0 = ms0;
    S.lat0 = 45.0; S.lon0 = 7.0; S.alt0 = 100.0;
    S.itow = 1000;
    S.in.att_valid = true;
    S.in.heading_valid = true;
    pos_est_init(&S.est, DELAY);
}

static uint32_t now_ms(void) { return S.ms0 + S.tick * 2U; }

/* specific force in the body frame: f = R^T (a - g), textbook ZYX matrix */
static void specific_force(double f[3])
{
    double cr = cos(S.roll * RAD),  sr = sin(S.roll * RAD);
    double cp = cos(S.pitch * RAD), sp = sin(S.pitch * RAD);
    double cy = cos(S.yaw * RAD),   sy = sin(S.yaw * RAD);
    double R[3][3] = {
        { cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr },
        { sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr },
        { -sp,     cp * sr,                cp * cr },
    };
    double u[3] = { S.a[0], S.a[1], S.a[2] - G };
    for (int i = 0; i < 3; i++)
        f[i] = R[0][i] * u[0] + R[1][i] * u[1] + R[2][i] * u[2];
}

/* standard normal random number, repeatable */
static double randn(void)
{
    static uint32_t s = 12345;
    double sum = 0;
    for (int i = 0; i < 12; i++)
    {
        s = s * 1664525U + 1013904223U;
        sum += (s >> 8) / 16777216.0;
    }
    return sum - 6.0;
}

/* one 2 ms tick: truth, accelerometer, prediction */
static void sim_tick(void)
{
    double f[3];

    for (int i = 0; i < 3; i++)
    {
        S.p[i] += S.v[i] * 0.002 + 0.5 * S.a[i] * 4e-6;
        S.v[i] += S.a[i] * 0.002;
    }
    S.tick++;
    S.t += 0.002;
    if (S.tick % 10 == 0)               /* truth every 20 ms for the GPS delay */
        for (int i = 0; i < 3; i++)
        {
            S.past_p[(S.tick / 10) % 64][i] = S.p[i];
            S.past_v[(S.tick / 10) % 64][i] = S.v[i];
        }

    specific_force(f);
    for (int i = 0; i < 3; i++)
        S.in.accel_mg[i] = (int32_t)lround(
            (f[i] + S.accel_bias[i] + S.accel_noise * randn()) / G * 1000.0);
    S.in.roll_deg    = (fix16_t)lround(S.roll * 65536);
    S.in.pitch_deg   = (fix16_t)lround(S.pitch * 65536);
    S.in.heading_deg = (fix16_t)lround(S.yaw * 65536);
    S.in.att_ms = S.in.heading_ms = now_ms();
    pos_est_predict(&S.est, &S.in, 2000, now_ms());
}

/* the solution the receiver would deliver now: the truth DELAY ms ago */
static gps_data_t sim_gps(void)
{
    uint32_t k = (S.tick / 10 + 64 - DELAY / 20) % 64;
    const double *p = S.past_p[k], *v = S.past_v[k];
    double lat = S.lat0 * RAD;
    gps_data_t g;

    memset(&g, 0, sizeof(g));
    g.fix = GPS_FIX_3D; g.fix_ok = true; g.num_sv = 12; g.valid = true;
    g.h_acc_mm = 1000; g.v_acc_mm = 1500;
    g.lat_e7 = (int32_t)lround((S.lat0 + p[0] / (111132.95 - 559.85 * cos(2 * lat))) * 1e7);
    double lon = S.lon0 + p[1] / (111412.84 * cos(lat) - 93.5 * cos(3 * lat));
    if (lon > 180.0) lon -= 360.0;
    g.lon_e7 = (int32_t)lround(lon * 1e7);
    g.alt_msl_mm = (int32_t)lround((S.alt0 - p[2]) * 1000);
    g.vel_n_mms = (int32_t)lround(v[0] * 1000);
    g.vel_e_mms = (int32_t)lround(v[1] * 1000);
    g.vel_d_mms = (int32_t)lround(v[2] * 1000);
    S.itow += 200;
    g.itow_ms = S.itow;
    g.timestamp_ms = now_ms();
    return g;
}

static bool gps_due(void) { return S.tick % 100 == 0; }

/* fly with perfect GPS for some seconds */
static void sim_run(double seconds)
{
    uint32_t n = (uint32_t)lround(seconds * 500);
    while (n--)
    {
        sim_tick();
        if (gps_due())
        {
            gps_data_t g = sim_gps();
            pos_est_gps(&S.est, &g, now_ms());
        }
    }
}

static double err_pos(int first, int last)
{
    pos_est_output_t o; double s = 0;
    pos_est_get(&S.est, &o);
    for (int i = first; i <= last; i++) s += pow(fx(o.pos_m[i]) - S.p[i], 2);
    return sqrt(s);
}

static double err_vel(int first, int last)
{
    pos_est_output_t o; double s = 0;
    pos_est_get(&S.est, &o);
    for (int i = first; i <= last; i++) s += pow(fx(o.vel_mps[i]) - S.v[i], 2);
    return sqrt(s);
}

/* --- basics -------------------------------------------------------------- */
static void test_level_and_still_stays_put(void)
{
    sim_start(5000);
    sim_run(20);
    CHECK(err_pos(0, 2) < 0.02);
    CHECK(err_vel(0, 2) < 0.01);
}

/* Gravity check: any attitude at rest must give zero acceleration. */
static void test_tilt_without_motion(void)
{
    const double att[][3] = { { 10, 0, 0 }, { 0, 10, 0 }, { -20, 15, 130 },
                              { 25, -25, 275 }, { 5, 8, 359 } };
    for (unsigned i = 0; i < sizeof(att) / sizeof(att[0]); i++)
    {
        sim_start(5000);
        sim_run(3);
        S.roll = att[i][0]; S.pitch = att[i][1]; S.yaw = att[i][2];
        for (int n = 0; n < 500; n++) sim_tick();   /* 1 s without GPS */
        CHECK(err_vel(0, 2) < 0.03);                /* 1 mg steps: 0.01 m/s per s */
    }
}

/* Directions: accelerate along each axis at several headings, no GPS help. */
static void test_acceleration_direction(void)
{
    for (int yaw = 0; yaw < 360; yaw += 45)
        for (int axis = 0; axis < 3; axis++)
        {
            sim_start(5000);
            S.yaw = yaw; S.pitch = -8; S.roll = 5;
            sim_run(3);
            S.a[axis] = 2.0;
            for (int n = 0; n < 500; n++) sim_tick();
            CHECK(err_vel(0, 2) < 0.03);
            CHECK(err_pos(0, 2) < 0.04);
        }
}

static void test_delay_is_compensated(void)
{
    sim_start(5000);
    sim_run(3);
    S.a[0] = 1.0; sim_run(5);           /* 5 m/s north */
    S.a[0] = 0.0; sim_run(20);
    CHECK(err_pos(0, 1) < 0.10);        /* uncompensated: 5 * 0.12 = 0.6 m */
}

static void test_bias_is_learned(void)
{
    sim_start(5000);
    S.accel_bias[0] = 0.2; S.accel_bias[1] = -0.15; S.accel_bias[2] = 0.1;
    S.yaw = 60;
    sim_run(60);
    for (int i = 0; i < 3; i++)
        CHECK(fabs(S.est.bias_q32[i] / 4294967296.0 - S.accel_bias[i]) < 0.03);
    CHECK(err_vel(0, 2) < 0.03);
    S.yaw = 240;                        /* body-frame bias survives a turn */
    for (int n = 0; n < 500; n++) sim_tick();
    CHECK(err_vel(0, 2) < 0.06);
}

static void test_longitude_and_clock_wrap(void)
{
    sim_start(0xFFFFFFFFU - 9999U);     /* ms clock wraps after 10 s */
    S.lon0 = 179.99999; S.lat0 = -17.0;
    sim_run(3);
    S.a[1] = 1.0; sim_run(3);
    S.a[1] = 0.0; sim_run(20);          /* 60+ m east, across 180 deg */
    CHECK(S.p[1] > 50);
    CHECK(err_pos(0, 1) < 0.10);
    CHECK(err_vel(0, 1) < 0.05);
}

int main(void)
{
    RUN(test_level_and_still_stays_put);
    RUN(test_tilt_without_motion);
    RUN(test_acceleration_direction);
    RUN(test_delay_is_compensated);
    RUN(test_bias_is_learned);
    RUN(test_longitude_and_clock_wrap);
    TEST_MAIN_END();
}
