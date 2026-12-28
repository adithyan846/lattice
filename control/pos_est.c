#include "pos_est.h"

#include <string.h>

/* ============================================================================
 * TUNING (starting values from the host tests, not flight-tuned)
 *
 * Corrections per GPS fix (5 Hz).  Two sets: with the accelerometer the
 * prediction is good, so GPS may be smoothed hard; without it GPS is all
 * there is, so follow it faster.
 * ========================================================================== */
typedef struct
{
    fix16_t pos_from_pos;       /* m     per m   */
    fix16_t vel_from_pos;       /* m/s   per m   */
    fix16_t vel_from_vel;       /* m/s   per m/s */
    fix16_t bias_from_vel;      /* m/s^2 per m/s */
} gains_t;

static const gains_t gains_accel    = { F16(0.10), F16(0.02), F16(0.30), F16(0.05) };
static const gains_t gains_gps_only = { F16(0.30), F16(0.05), F16(0.60), 0 };

#define HIST_PERIOD_MS      20U
#define MAX_GPS_DELAY_MS    400U
#define ATT_STALE_MS        50U
#define HEADING_STALE_MS    200U

/* ============================================================================
 * FIXED-POINT HELPERS
 * ========================================================================== */
#define Q32_PER_MM          4294967LL           /* 2^32 / 1000              */
#define Q32_PER_MS          4294967LL           /* 2^32 / 1000, seconds     */
#define Q32_PER_US          4295                /* 2^32 / 1e6, 8 ppm high   */
#define MG_TO_MPS2_Q32      42119241LL          /* 0.00980665 * 2^32        */
#define GRAVITY             F16(9.80665)
#define BIAS_MAX_Q32        ((int64_t)1 << 31)  /* 0.5 m/s^2, about 50 mg   */
#define VEL_MAX_Q32         ((int64_t)100 << 32)
#define POS_MAX_Q32         ((int64_t)30000 << 32)  /* must fit Q16.16      */
#define Q30_ONE             1073741824

static int64_t clamp64(int64_t v, int64_t limit)
{
    if (v > limit)  return limit;
    if (v < -limit) return -limit;
    return v;
}

static fix16_t q32_to_fix16(int64_t v) { return (fix16_t)(v >> 16); }

/* value * sine, sine in Q30 */
static int32_t mul30(int32_t a, int32_t s) { return (int32_t)(((int64_t)a * s) >> 30); }

/* sin() of an angle where the full uint32 range is one turn, Q30 result.
 * fix16_sin() needs a 64-bit division (~10 us each here); this needs none,
 * and any angle wraps by itself.  Taylor series, error < 5e-6. */
static int32_t sin_q30(uint32_t angle)
{
    int32_t x = (int32_t)(angle & 0x3FFFFFFFU);     /* 0..1 inside a quadrant */
    if (angle & 0x40000000U)
        x = Q30_ONE - x;

    int32_t x2 = mul30(x, x);
    int32_t p = 5026995 - mul30(x2, 172273);
    p = 85569306   - mul30(x2, p);
    p = 693598668  - mul30(x2, p);
    p = 1686629713 - mul30(x2, p);
    p = mul30(p, x);
    return (angle & 0x80000000U) ? -p : p;
}

static int32_t cos_q30(uint32_t angle) { return sin_q30(angle + 0x40000000U); }

static uint32_t angle_from_deg(fix16_t deg)
{
    return (uint32_t)(((int64_t)deg * 11930465) >> 16);         /* 2^32 / 360 */
}

/* ============================================================================
 * ROTATION, FRD body <-> NED earth (yaw, then pitch, then roll)
 * ========================================================================== */
static void body_to_earth(const pos_est_t *e, const int32_t b[3], int32_t out[3])
{
    int32_t t  = mul30(b[1], e->sr) + mul30(b[2], e->cr);
    int32_t fwd   = mul30(b[0], e->cp) + mul30(t, e->sp);       /* level frame */
    int32_t right = mul30(b[1], e->cr) - mul30(b[2], e->sr);
    out[0] = mul30(fwd, e->cy) - mul30(right, e->sy);
    out[1] = mul30(fwd, e->sy) + mul30(right, e->cy);
    out[2] = mul30(t, e->cp) - mul30(b[0], e->sp);
}

static void earth_to_body(const pos_est_t *e, const int32_t v[3], int32_t out[3])
{
    int32_t fwd   = mul30(v[0], e->cy) + mul30(v[1], e->sy);
    int32_t right = mul30(v[1], e->cy) - mul30(v[0], e->sy);
    int32_t t     = mul30(fwd, e->sp) + mul30(v[2], e->cp);
    out[0] = mul30(fwd, e->cp) - mul30(v[2], e->sp);
    out[1] = mul30(t, e->sr) + mul30(right, e->cr);
    out[2] = mul30(t, e->cr) - mul30(right, e->sr);
}

/* ============================================================================
 * PAST STATES
 * A GPS solution describes where we WERE.  Compare it with the state from
 * that moment, not with the present one.
 * ========================================================================== */
static void hist_push(pos_est_t *e, uint32_t now_ms)
{
    if (e->hist_count > 0)
    {
        uint32_t last = (e->hist_next + POS_EST_HIST_LEN - 1U) % POS_EST_HIST_LEN;
        if ((uint32_t)(now_ms - e->hist[last].t_ms) < HIST_PERIOD_MS)
            return;
    }
    pos_est_hist_t *h = &e->hist[e->hist_next];
    h->t_ms = now_ms;
    for (int i = 0; i < 3; i++)
    {
        h->pos[i] = q32_to_fix16(e->pos_q32[i]);
        h->vel[i] = q32_to_fix16(e->vel_q32[i]);
    }
    e->hist_next = (e->hist_next + 1U) % POS_EST_HIST_LEN;
    if (e->hist_count < POS_EST_HIST_LEN)
        e->hist_count++;
}

/* State at t_ms: nearest stored one, moved along its own velocity. */
static void hist_at(const pos_est_t *e, uint32_t t_ms, fix16_t pos[3], fix16_t vel[3])
{
    const pos_est_hist_t *best = &e->hist[0];
    int32_t best_dt = INT32_MAX;

    for (uint32_t i = 0; i < e->hist_count; i++)
    {
        int32_t dt = (int32_t)(t_ms - e->hist[i].t_ms);
        int32_t mag = dt < 0 ? -dt : dt;
        if (mag < (best_dt < 0 ? -best_dt : best_dt))
        {
            best = &e->hist[i];
            best_dt = dt;
        }
    }
    for (int i = 0; i < 3; i++)
    {
        vel[i] = best->vel[i];
        pos[i] = best->pos[i] +
                 (fix16_t)(((int64_t)best->vel[i] * (best_dt * Q32_PER_MS)) >> 32);
    }
}

/* ============================================================================
 * GPS DEGREES -> LOCAL METRES
 * ========================================================================== */
static void set_home(pos_est_t *e, const gps_data_t *g)
{
    e->home_lat_e7 = g->lat_e7;
    e->home_lon_e7 = g->lon_e7;

    /* WGS84: metres per degree
     *   latitude   111132.95 - 559.85 cos(2 lat)
     *   longitude  111412.84 cos(lat) - 93.5 cos(3 lat)
     * times 1e-7 * 2^32 */
    uint32_t lat = (uint32_t)(((int64_t)g->lat_e7 * 1281023894) >> 30);
    e->north_scale = 47731239 - mul30(240454, cos_q30(lat * 2U));
    e->east_scale  = mul30(47851450, cos_q30(lat)) - mul30(40158, cos_q30(lat * 3U));
}

static void gps_to_local(const pos_est_t *e, const gps_data_t *g,
                         int64_t pos_q32[3], int64_t vel_q32[3])
{
    int64_t dlat = (int64_t)g->lat_e7 - e->home_lat_e7;
    int64_t dlon = (int64_t)g->lon_e7 - e->home_lon_e7;
    if (dlon > 1800000000LL)  dlon -= 3600000000LL;     /* across 180 deg */
    if (dlon < -1800000000LL) dlon += 3600000000LL;

    pos_q32[0] = dlat * e->north_scale;
    pos_q32[1] = dlon * e->east_scale;
    pos_q32[2] = ((int64_t)e->home_alt_mm - g->alt_msl_mm) * Q32_PER_MM;
    vel_q32[0] = g->vel_n_mms * Q32_PER_MM;
    vel_q32[1] = g->vel_e_mms * Q32_PER_MM;
    vel_q32[2] = g->vel_d_mms * Q32_PER_MM;
}

/* ============================================================================
 * CORRECTION
 * ========================================================================== */
/* Pull axes first..last towards the GPS.  err_* = GPS minus past state. */
static void correct(pos_est_t *e, int first, int last, bool accel_used,
                    const fix16_t err_pos[3], const fix16_t err_vel[3])
{
    const gains_t *k = accel_used ? &gains_accel : &gains_gps_only;
    int32_t want[3] = { 0, 0, 0 };      /* missing acceleration, earth */

    for (int i = first; i <= last; i++)
    {
        /* Q16 * Q16 = Q32 */
        int64_t dp = (int64_t)err_pos[i] * k->pos_from_pos;
        int64_t dv = (int64_t)err_pos[i] * k->vel_from_pos +
                     (int64_t)err_vel[i] * k->vel_from_vel;
        e->pos_q32[i] += dp;
        e->vel_q32[i] += dv;
        /* the past gets the same step, or the next late fix would see the
         * old error again and correct it twice */
        for (uint32_t h = 0; h < e->hist_count; h++)
        {
            e->hist[h].pos[i] += q32_to_fix16(dp);
            e->hist[h].vel[i] += q32_to_fix16(dv);
        }
        want[i] = (int32_t)(((int64_t)err_vel[i] * k->bias_from_vel) >> 8);  /* Q24 */
    }

    if (accel_used)
    {
        int32_t body[3];
        earth_to_body(e, want, body);
        for (int i = 0; i < 3; i++)
            e->bias_q32[i] = clamp64(e->bias_q32[i] - (int64_t)body[i] * 256,
                                     BIAS_MAX_Q32);
    }
}

/* ============================================================================
 * PUBLIC
 * ========================================================================== */
void pos_est_init(pos_est_t *e, uint32_t gps_delay_ms)
{
    memset(e, 0, sizeof(*e));
    e->cr = e->cp = e->cy = Q30_ONE;
    e->gps_delay_ms = gps_delay_ms > MAX_GPS_DELAY_MS ? MAX_GPS_DELAY_MS : gps_delay_ms;
}

void pos_est_predict(pos_est_t *e, const pos_est_input_t *in,
                     uint32_t dt_us, uint32_t now_ms)
{
    int32_t acc[3] = { 0, 0, 0 };       /* earth frame, Q16.16 m/s^2 */

    e->use_accel_d = in->att_valid && (uint32_t)(now_ms - in->att_ms) <= ATT_STALE_MS;
    e->use_accel_h = e->use_accel_d && in->heading_valid &&
                     (uint32_t)(now_ms - in->heading_ms) <= HEADING_STALE_MS;

    if (e->use_accel_d)
    {
        uint32_t r = angle_from_deg(in->roll_deg);
        uint32_t p = angle_from_deg(in->pitch_deg);
        e->sr = sin_q30(r);  e->cr = cos_q30(r);
        e->sp = sin_q30(p);  e->cp = cos_q30(p);
        if (e->use_accel_h)
        {
            uint32_t y = angle_from_deg(in->heading_deg);
            e->sy = sin_q30(y);  e->cy = cos_q30(y);
        }

        int32_t f[3];
        for (int i = 0; i < 3; i++)
            f[i] = (int32_t)((in->accel_mg[i] * MG_TO_MPS2_Q32) >> 16) -
                   q32_to_fix16(e->bias_q32[i]);
        body_to_earth(e, f, acc);
        acc[2] += GRAVITY;              /* specific force -> acceleration */
        if (!e->use_accel_h)
            acc[0] = acc[1] = 0;        /* direction unknown: constant velocity */
    }

    if (!e->ready)
        return;

    int32_t dt_q32 = (int32_t)(dt_us * Q32_PER_US);
    for (int i = 0; i < 3; i++)
    {
        e->vel_q32[i] = clamp64(e->vel_q32[i] + (((int64_t)acc[i] * dt_q32) >> 16),
                                VEL_MAX_Q32);
        int32_t vel_q24 = (int32_t)(e->vel_q32[i] >> 8);
        e->pos_q32[i] = clamp64(e->pos_q32[i] + (((int64_t)vel_q24 * dt_q32) >> 24),
                                POS_MAX_Q32);
    }
    hist_push(e, now_ms);
}

void pos_est_gps(pos_est_t *e, const gps_data_t *gps, uint32_t now_ms)
{
    int64_t mp[3], mv[3];

    if (!e->homed)
    {
        set_home(e, gps);
        e->home_alt_mm = gps->alt_msl_mm;
        e->homed = true;
    }
    gps_to_local(e, gps, mp, mv);

    if (!e->ready)
    {
        for (int i = 0; i < 3; i++)
        {
            e->pos_q32[i] = mp[i];
            e->vel_q32[i] = mv[i];
        }
        e->ready = true;
        hist_push(e, now_ms);
        return;
    }

    fix16_t past_pos[3], past_vel[3], err_pos[3], err_vel[3];
    hist_at(e, gps->timestamp_ms - e->gps_delay_ms, past_pos, past_vel);
    for (int i = 0; i < 3; i++)
    {
        err_pos[i] = q32_to_fix16(mp[i]) - past_pos[i];
        err_vel[i] = q32_to_fix16(mv[i]) - past_vel[i];
    }
    correct(e, 0, 1, e->use_accel_h, err_pos, err_vel);
    correct(e, 2, 2, e->use_accel_d, err_pos, err_vel);
}

void pos_est_get(const pos_est_t *e, pos_est_output_t *out)
{
    for (int i = 0; i < 3; i++)
    {
        out->pos_m[i]   = q32_to_fix16(e->pos_q32[i]);
        out->vel_mps[i] = q32_to_fix16(e->vel_q32[i]);
    }
    out->horiz_valid = e->ready;
    out->down_valid  = e->ready;
}
