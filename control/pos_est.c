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
static const gains_t gains_gps_only = { F16(0.30), F16(0.05), F16(0.80), 0 };

#define HIST_PERIOD_MS      20U
#define MAX_GPS_DELAY_MS    400U
#define ATT_STALE_MS        50U
#define HEADING_STALE_MS    200U

/* Fault handling */
#define MIN_SATELLITES      6U
#define MAX_H_ACC_MM        5000U
#define MAX_V_ACC_MM        8000U
#define MAX_GPS_SPEED_MMS   50000           /* per axis                     */
#define MAX_RANGE_Q32       ((int64_t)20000 << 32)  /* m from home          */
#define GPS_STALE_MS        500U
#define GPS_DEGRADED_MS     500U
#define GPS_LOST_MS         2000U
#define PREDICT_GAP_US      100000U         /* loop stalled: start again    */
#define PREDICT_GAP_MS      100U

#define GATE_POS            F16(5.0)        /* m, plus 2 x reported accuracy */
#define GATE_VEL            F16(3.0)        /* m/s                          */
#define GATE_GROWTH         F16(2.0)        /* per second without a fix     */

#define CAND_TIME_MS        1000U
#define CAND_MIN_FIXES      4U
#define CAND_POS_Q32        ((int64_t)2 << 32)      /* m                    */
#define CAND_VEL_Q32        ((int64_t)3 << 32)      /* m/s                  */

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

static bool within(int64_t v, int64_t limit) { return v <= limit && v >= -limit; }

static fix16_t q32_to_fix16(int64_t v) { return (fix16_t)(v >> 16); }

/* Age of a timestamp.  A sensor may stamp its data a moment after `now` was
 * read; that is age 0.  Further in the future is nonsense: infinitely old. */
static uint32_t age_ms(uint32_t now_ms, uint32_t then_ms)
{
    int32_t d = (int32_t)(now_ms - then_ms);
    if (d >= 0)   return (uint32_t)d;
    if (d >= -50) return 0;
    return UINT32_MAX;
}

/* distance covered in ms (|ms| <= 1000, |v| <= 100 m/s) */
static int64_t travel_q32(int64_t vel_q32, int32_t ms)
{
    return ((vel_q32 >> 8) * (ms * Q32_PER_MS)) >> 24;
}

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
 * FAULT HANDLING
 * ========================================================================== */
static void group_lost(pos_est_t *e, pos_est_group_t *g, int first, int last)
{
    g->ready = false;
    g->cand_n = 0;
    for (int i = first; i <= last; i++)
        e->vel_q32[i] = 0;
}

/* Set axes to this fix, and rewrite their past to match. */
static void group_restart(pos_est_t *e, pos_est_group_t *g, int first, int last,
                          const int64_t mp[3], const int64_t mv[3],
                          uint32_t fix_ms, uint32_t now_ms)
{
    for (int i = first; i <= last; i++)
    {
        e->pos_q32[i] = mp[i] + travel_q32(mv[i], (int32_t)(now_ms - fix_ms));
        e->vel_q32[i] = mv[i];
        for (uint32_t h = 0; h < e->hist_count; h++)
        {
            int32_t dt = (int32_t)(e->hist[h].t_ms - fix_ms);
            e->hist[h].pos[i] = q32_to_fix16(mp[i] + travel_q32(mv[i], dt));
            e->hist[h].vel[i] = q32_to_fix16(mv[i]);
        }
    }
    g->ready = true;
    g->resets++;
    g->cand_n = 0;
}

/* true once fixes have agreed with each other for CAND_TIME_MS */
static bool candidate_ok(pos_est_group_t *g, int first, int last,
                         const int64_t mp[3], const int64_t mv[3], uint32_t ts_ms)
{
    uint32_t gap = ts_ms - g->cand_last_ms;
    bool agrees = g->cand_n > 0 && gap <= CAND_TIME_MS;

    for (int i = first; i <= last && agrees; i++)
        agrees = within(mp[i] - g->cand_pos[i] - travel_q32(g->cand_vel[i], (int32_t)gap),
                        CAND_POS_Q32) &&
                 within(mv[i] - g->cand_vel[i], CAND_VEL_Q32);
    if (!agrees)
    {
        g->cand_n = 0;
        g->cand_start_ms = ts_ms;
    }
    g->cand_n++;
    g->cand_last_ms = ts_ms;
    for (int i = first; i <= last; i++)
    {
        g->cand_pos[i] = mp[i];
        g->cand_vel[i] = mv[i];
    }
    return g->cand_n >= CAND_MIN_FIXES &&
           (uint32_t)(ts_ms - g->cand_start_ms) >= CAND_TIME_MS;
}

static pos_est_gps_result_t group_fix(pos_est_t *e, pos_est_group_t *g,
                                      int first, int last, bool accel_used,
                                      const int64_t mp[3], const int64_t mv[3],
                                      uint32_t acc_mm, uint32_t ts_ms, uint32_t now_ms)
{
    uint32_t fix_ms = ts_ms - e->gps_delay_ms;      /* when it was true */

    if (g->ready)
    {
        fix16_t past_pos[3], past_vel[3];
        fix16_t err_pos[3] = { 0, 0, 0 }, err_vel[3] = { 0, 0, 0 };
        uint32_t coast = age_ms(now_ms, g->last_good_ms);
        if (coast > GPS_LOST_MS)
            coast = GPS_LOST_MS;
        int32_t grow = (int32_t)(((int64_t)GATE_GROWTH * (int32_t)((coast * Q32_PER_MS) >> 16)) >> 16);
        int64_t gate_pos = (int64_t)(GATE_POS + grow) * 65536 + 2 * (acc_mm * Q32_PER_MM);
        int64_t gate_vel = (int64_t)(GATE_VEL + grow) * 65536;
        bool fits = true;

        hist_at(e, fix_ms, past_pos, past_vel);
        for (int i = first; i <= last; i++)
        {
            int64_t dp = mp[i] - (int64_t)past_pos[i] * 65536;
            int64_t dv = mv[i] - (int64_t)past_vel[i] * 65536;
            if (!within(dp, gate_pos) || !within(dv, gate_vel))
            {
                fits = false;
                break;
            }
            err_pos[i] = q32_to_fix16(dp);
            err_vel[i] = q32_to_fix16(dv);
        }
        if (fits)
        {
            correct(e, first, last, accel_used, err_pos, err_vel);
            g->last_good_ms = now_ms;
            g->cand_n = 0;
            return POS_EST_GPS_USED;
        }
    }

    if (!candidate_ok(g, first, last, mp, mv, ts_ms))
        return g->ready ? POS_EST_GPS_JUMP : POS_EST_GPS_WAITING;

    group_restart(e, g, first, last, mp, mv, fix_ms, now_ms);
    g->last_good_ms = now_ms;
    return POS_EST_GPS_RESET;
}

static bool fix_is_good(const gps_data_t *g)
{
    return g->valid && g->fix == GPS_FIX_3D && g->fix_ok &&
           g->num_sv >= MIN_SATELLITES && g->h_acc_mm <= MAX_H_ACC_MM &&
           within(g->lat_e7, 900000000) && within(g->lon_e7, 1800000000) &&
           !(g->lat_e7 == 0 && g->lon_e7 == 0) &&
           within(g->vel_n_mms, MAX_GPS_SPEED_MMS) &&
           within(g->vel_e_mms, MAX_GPS_SPEED_MMS) &&
           within(g->vel_d_mms, MAX_GPS_SPEED_MMS);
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

    e->use_accel_d = in->att_valid && age_ms(now_ms, in->att_ms) <= ATT_STALE_MS;
    e->use_accel_h = e->use_accel_d && in->heading_valid &&
                     age_ms(now_ms, in->heading_ms) <= HEADING_STALE_MS;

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

    e->last_predict_ms = now_ms;
    if (dt_us > PREDICT_GAP_US)
    {
        /* the motion during a stall is unknown */
        group_lost(e, &e->horiz, 0, 1);
        group_lost(e, &e->down, 2, 2);
        e->hist_next = e->hist_count = 0;
        return;
    }
    if (e->horiz.ready && age_ms(now_ms, e->horiz.last_good_ms) > GPS_LOST_MS)
        group_lost(e, &e->horiz, 0, 1);
    if (e->down.ready && age_ms(now_ms, e->down.last_good_ms) > GPS_LOST_MS)
        group_lost(e, &e->down, 2, 2);

    int32_t dt_q32 = (int32_t)(dt_us * Q32_PER_US);
    for (int i = 0; i < 3; i++)
    {
        if (!(i < 2 ? e->horiz.ready : e->down.ready))
            continue;
        e->vel_q32[i] = clamp64(e->vel_q32[i] + (((int64_t)acc[i] * dt_q32) >> 16),
                                VEL_MAX_Q32);
        int32_t vel_q24 = (int32_t)(e->vel_q32[i] >> 8);
        e->pos_q32[i] = clamp64(e->pos_q32[i] + (((int64_t)vel_q24 * dt_q32) >> 24),
                                POS_MAX_Q32);
    }
    hist_push(e, now_ms);
}

pos_est_gps_result_t pos_est_gps(pos_est_t *e, const gps_data_t *gps, uint32_t now_ms)
{
    int64_t mp[3], mv[3];

    /* GPS time, not our clock: a frozen receiver repeats the same itow */
    if (e->itow_seen && gps->itow_ms == e->last_itow_ms)
        return POS_EST_GPS_DUPLICATE;
    e->itow_seen = true;
    e->last_itow_ms = gps->itow_ms;

    if (age_ms(now_ms, gps->timestamp_ms) > GPS_STALE_MS)
        return POS_EST_GPS_STALE;

    gps_to_local(e, gps, mp, mv);
    if (!fix_is_good(gps) ||
        (e->horiz.homed && !(within(mp[0], MAX_RANGE_Q32) && within(mp[1], MAX_RANGE_Q32))))
    {
        e->horiz.cand_n = 0;        /* a restart needs an unbroken run */
        e->down.cand_n = 0;
        return POS_EST_GPS_BAD_FIX;
    }

    pos_est_gps_result_t res =
        group_fix(e, &e->horiz, 0, 1, e->use_accel_h, mp, mv,
                  gps->h_acc_mm, gps->timestamp_ms, now_ms);
    if (e->horiz.ready)
        e->horiz.homed = true;
    else if (!e->horiz.homed && e->horiz.cand_n == 1)
    {
        set_home(e, gps);           /* new run, new home; final once ready */
        e->horiz.cand_pos[0] = e->horiz.cand_pos[1] = 0;
    }

    if (gps->v_acc_mm > MAX_V_ACC_MM ||
        (e->down.homed && !within(mp[2], MAX_RANGE_Q32)))
    {
        e->down.cand_n = 0;
        return res;
    }
    (void)group_fix(e, &e->down, 2, 2, e->use_accel_d, mp, mv,
                    gps->v_acc_mm, gps->timestamp_ms, now_ms);
    if (e->down.ready)
        e->down.homed = true;
    else if (!e->down.homed && e->down.cand_n == 1)
    {
        e->home_alt_mm = gps->alt_msl_mm;
        e->down.cand_pos[2] = 0;
    }
    return res;
}

void pos_est_get(const pos_est_t *e, uint32_t now_ms, pos_est_output_t *out)
{
    bool running = age_ms(now_ms, e->last_predict_ms) <= PREDICT_GAP_MS;

    for (int i = 0; i < 3; i++)
    {
        out->pos_m[i]   = q32_to_fix16(e->pos_q32[i]);
        out->vel_mps[i] = q32_to_fix16(e->vel_q32[i]);
    }
    out->gps_age_ms  = e->horiz.ready ? age_ms(now_ms, e->horiz.last_good_ms) : UINT32_MAX;
    out->horiz_valid = running && e->horiz.ready && out->gps_age_ms <= GPS_LOST_MS;
    out->down_valid  = running && e->down.ready &&
                       age_ms(now_ms, e->down.last_good_ms) <= GPS_LOST_MS;
    out->degraded    = out->gps_age_ms > GPS_DEGRADED_MS;
    out->gps_only    = !e->use_accel_h;
    out->horiz_resets = e->horiz.resets;
    out->down_resets  = e->down.resets;
}
