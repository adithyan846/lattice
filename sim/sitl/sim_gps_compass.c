/* sim_gps_compass.c - see sim_gps_compass.h */
#include "sim_gps_compass.h"

#include <math.h>
#include <string.h>

#include "sim_plant.h"

#define RAD             (3.14159265358979323846 / 180.0)
#define PAST_MS         256             /* truth of the last 256 ms */

#define GPS_PERIOD_MS   200
#define GPS_WHITE_M     0.3
#define GPS_WANDER_M    0.8
#define GPS_WANDER_S    30.0
#define GPS_VEL_MPS     0.1

#define MAG_PERIOD_MS   50
#define MAG_FIELD_MG    400.0
#define MAG_DIP_DEG     20.0
#define MAG_NOISE_MG    4.0
static const double MAG_HARD_IRON_MG[3] = { 6.0, -5.0, 8.0 };

static struct
{
    uint32_t    rng;
    sim_truth_t past[PAST_MS];
    uint32_t    ms;
    double      wander[3], jump[2];
    bool        gps_lost, mag_lost, gps_new, mag_new;
    gps_data_t      gps;
    compass_data_t  mag;
} S;

static double randn(void)
{
    double sum = 0;
    for (int i = 0; i < 12; i++)
    {
        S.rng = S.rng * 1664525U + 1013904223U;
        sum += (S.rng >> 8) / 16777216.0;
    }
    return sum - 6.0;
}

void sim_gps_compass_init(uint32_t seed)
{
    memset(&S, 0, sizeof(S));
    S.rng = seed ^ 0xC0A1FACEU;
    for (int i = 0; i < 3; i++)
        S.wander[i] = GPS_WANDER_M * randn();
}

/* WGS84 metres per degree at the simulated place. */
static double m_per_deg_lat(void)
{
    double lat = SIM_HOME_LAT_E7 * 1e-7 * RAD;
    return 111132.95 - 559.85 * cos(2 * lat);
}

static double m_per_deg_lon(void)
{
    double lat = SIM_HOME_LAT_E7 * 1e-7 * RAD;
    return 111412.84 * cos(lat) - 93.5 * cos(3 * lat);
}

void sim_ned_to_latlon(double north_m, double east_m, int32_t *lat_e7, int32_t *lon_e7)
{
    *lat_e7 = SIM_HOME_LAT_E7 + (int32_t)lround(north_m / m_per_deg_lat() * 1e7);
    *lon_e7 = SIM_HOME_LON_E7 + (int32_t)lround(east_m / m_per_deg_lon() * 1e7);
}

static const sim_truth_t *truth_ago(uint32_t ms)
{
    return &S.past[(S.ms - ms) % PAST_MS];
}

static void make_gps(uint32_t now_ms)
{
    const sim_truth_t *t = truth_ago(SIM_GPS_DELAY_MS);
    const double keep = GPS_PERIOD_MS / 1000.0 / GPS_WANDER_S;
    double e[3], v[3];

    for (int i = 0; i < 3; i++)
    {
        S.wander[i] += -S.wander[i] * keep + GPS_WANDER_M * sqrt(2 * keep) * randn();
        e[i] = S.wander[i] + GPS_WHITE_M * randn();
        v[i] = t->vel_ned_m[i] + GPS_VEL_MPS * randn();
    }
    memset(&S.gps, 0, sizeof(S.gps));
    S.gps.fix = GPS_FIX_3D;
    S.gps.fix_ok = true;
    S.gps.num_sv = 14;
    S.gps.h_acc_mm = 1000;
    S.gps.v_acc_mm = 1500;
    S.gps.pdop_e2 = 150;
    sim_ned_to_latlon(t->pos_ned_m[0] + e[0] + S.jump[0], t->pos_ned_m[1] + e[1] + S.jump[1],
                      &S.gps.lat_e7, &S.gps.lon_e7);
    S.gps.alt_msl_mm = (int32_t)lround((900.0 - t->pos_ned_m[2] + 1.5 * e[2]) * 1000);
    S.gps.vel_n_mms = (int32_t)lround(v[0] * 1000);
    S.gps.vel_e_mms = (int32_t)lround(v[1] * 1000);
    S.gps.vel_d_mms = (int32_t)lround(v[2] * 1000);
    S.gps.ground_speed_mms = (int32_t)lround(hypot(v[0], v[1]) * 1000);
    S.gps.itow_ms = 100000U + now_ms;
    S.gps.timestamp_ms = now_ms;
    S.gps.valid = true;
    S.gps_new = true;
}

static void make_mag(uint32_t now_ms)
{
    const sim_truth_t *t = truth_ago(SIM_COMPASS_DELAY_MS);
    const double r = t->euler_deg[0] * RAD, p = t->euler_deg[1] * RAD, y = t->euler_deg[2] * RAD;
    const double n = MAG_FIELD_MG * cos(MAG_DIP_DEG * RAD), d = MAG_FIELD_MG * sin(MAG_DIP_DEG * RAD);

    /* earth (n, 0, d) -> body: yaw, then pitch, then roll */
    double fwd = n * cos(y), right = -n * sin(y);
    double m[3];
    m[0] = fwd * cos(p) - d * sin(p);
    double down = fwd * sin(p) + d * cos(p);
    m[1] = right * cos(r) + down * sin(r);
    m[2] = -right * sin(r) + down * cos(r);

    memset(&S.mag, 0, sizeof(S.mag));
    for (int i = 0; i < 3; i++)
        S.mag.mag_mg[i] = (int32_t)lround(m[i] + MAG_HARD_IRON_MG[i] + MAG_NOISE_MG * randn());
    double level = atan2(-S.mag.mag_mg[1], S.mag.mag_mg[0]) / RAD;      /* as compass.c */
    S.mag.heading_cdeg = (int32_t)lround(level * 100 + 36000) % 36000;
    S.mag.timestamp_ms = now_ms;
    S.mag.valid = true;
    S.mag_new = true;
}

void sim_gps_compass_step(uint32_t now_ms)
{
    if (S.ms == 0)                      /* the past before the start */
        for (int i = 0; i < PAST_MS; i++)
            sim_plant_truth(&S.past[i]);
    S.ms++;
    sim_plant_truth(&S.past[S.ms % PAST_MS]);

    if (S.ms % GPS_PERIOD_MS == 0 && !S.gps_lost)
        make_gps(now_ms);
    if (S.ms % MAG_PERIOD_MS == 0 && !S.mag_lost)
        make_mag(now_ms);
}

bool sim_gps_read(gps_data_t *out)
{
    bool fresh = S.gps_new;
    S.gps_new = false;
    *out = S.gps;
    return fresh;
}

bool sim_compass_read(compass_data_t *out)
{
    bool fresh = S.mag_new;
    S.mag_new = false;
    *out = S.mag;
    return fresh;
}

void sim_gps_set_lost(bool lost)        { S.gps_lost = lost; }
void sim_compass_set_lost(bool lost)    { S.mag_lost = lost; }
void sim_gps_set_jump(double n, double e) { S.jump[0] = n; S.jump[1] = e; }
