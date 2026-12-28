#include "fs_descent.h"

#include <stddef.h>

/* Hover reference */
#define HOVER_RATE              F16(0.3333)     /* 1 / 3 s averaging time      */
#define HOVER_ACC_MIN_SQ        F16(0.8649)     /* 0.93 g squared              */
#define HOVER_ACC_MAX_SQ        F16(1.1449)     /* 1.07 g squared              */

/* Descent */
#define DESCENT_VS_CM_S         F16(-50.0)
#define DESCENT_EASE            F16(25.0)       /* cm/s per s: reach it in 2 s */
#define SLEW_PER_S              F16(0.5)        /* fastest throttle change     */
#define BLIND_RAMP_PER_S        F16(0.01)
#define FLY_MIN                 F16(0.88)       /* x hover, while flying: a noisy
                                                 * barometer cannot make it drop */
#define FLY_MIN_CLIMBING        F16(0.70)       /* x hover, to stop a climb    */
#define CLIMBING_VS_CM_S        F16(250.0)      /* the estimate lags: when it says
                                                 * 250 the climb is nearly over */
#define FLY_MAX                 F16(1.25)       /* x hover                     */
#define BLIND_START_MIN         F16(0.90)       /* x hover, BARO -> BLIND      */
#define FLOOR                   F16(0.50)       /* x hover, while testing      */
#define FLOOR_ABS               F16(0.08)       /* attitude control stops at 0.05 */
#define I_LIMIT_Q32             ((int64_t)F16(0.10) << 16)
#define VS_RATE                 F16(2.0)        /* 1 / 0.5 s climb-rate filter */

/* Is it on the ground? */
#define STILL_VS_CM_S           F16(-20.0)      /* above this = not descending */
#define SINK_VS_CM_S            F16(-30.0)      /* below this = still flying   */
#define STILL_MS                2000U           /* 1 s mistook the start for ground */
#define TEST_RAMP_PER_S         F16(0.15)
#define GROUND_THROTTLE         F16(0.60)       /* x hover                     */
#define GROUND_ACC_MIN_SQ       F16(0.7225)     /* 0.85 g squared              */
#define GROUND_ACC_MAX_SQ       F16(1.3225)     /* 1.15 g squared              */
#define GROUND_GYRO_DPS         F16(20.0)
#define GROUND_VS_CM_S          F16(25.0)
#define GROUND_MS               1000U

/* Limits */
#define MAX_TIME_MS             60000U
#define MAX_TILT_DEG            F16(60.0)
#define STICK_MATCH             F16(0.03)
#define DT_MAX_S                F16(0.02)

static fix16_t abs_fix(fix16_t v)
{
    if (v == FIX16_MIN) return FIX16_MAX;
    return v < 0 ? -v : v;
}

static int64_t clamp64(int64_t v, int64_t lo, int64_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static int64_t q32(fix16_t v)       { return (int64_t)v * 65536; }
static fix16_t q16(int64_t v)       { return (fix16_t)(v / 65536); }

/* fraction (Q16.16) of the hover reference, Q32.32 */
static int64_t of_hover(const fs_descent_t *fd, fix16_t fraction)
{
    return (fd->hover_q32 / 65536) * fraction;
}

static int64_t floor_q32(const fs_descent_t *fd)
{
    int64_t f = of_hover(fd, FLOOR);
    return f > q32(FLOOR_ABS) ? f : q32(FLOOR_ABS);
}

/* Move from towards to by at most rate * dt. */
static int64_t slew(int64_t from, int64_t to, fix16_t rate_per_s, fix16_t dt_s)
{
    int64_t step = (int64_t)rate_per_s * dt_s;      /* Q16 * Q16 = Q32 */
    return from + clamp64(to - from, -step, step);
}

static bool accel_between(const fix16_t a[3], fix16_t min_sq, fix16_t max_sq)
{
    int64_t sq = 0;
    for (int i = 0; i < 3; i++)
        sq += (int64_t)a[i] * a[i];
    return sq >= q32(min_sq) && sq <= q32(max_sq);
}

/* true once cond has held for hold_ms without a break */
static bool held_for(bool cond, bool *timing, uint32_t *since_ms,
                     uint32_t now_ms, uint32_t hold_ms)
{
    if (!cond)
    {
        *timing = false;
        return false;
    }
    if (!*timing)
    {
        *timing = true;
        *since_ms = now_ms;
    }
    return (uint32_t)(now_ms - *since_ms) >= hold_ms;
}

void fs_descent_init(fs_descent_t *fd)
{
    *fd = (fs_descent_t){0};
}

void fs_descent_forget(fs_descent_t *fd)
{
    fd->hover_valid = false;
}

void fs_descent_learn(fs_descent_t *fd, fix16_t throttle,
                      const fix16_t accel_g[3], fix16_t dt_s)
{
    if (!fd->hover_valid)
    {
        fd->hover_q32 = q32(throttle);
        fd->hover_valid = true;
        return;
    }

    /* Speeding up or slowing down: this throttle is not hover. */
    if (!accel_between(accel_g, HOVER_ACC_MIN_SQ, HOVER_ACC_MAX_SQ))
        return;

    fix16_t k = fix16_mul(HOVER_RATE, dt_s);
    fd->hover_q32 += (q32(throttle) - fd->hover_q32) / 65536 * k;
}

void fs_descent_start(fs_descent_t *fd, uint32_t now_ms, fix16_t throttle,
                      fix16_t vs_cm_s, bool baro_fresh)
{
    if (!fd->hover_valid)
    {
        fd->hover_q32 = q32(throttle);
        fd->hover_valid = true;
    }

    fd->mode = baro_fresh ? FS_DESCENT_BARO : FS_DESCENT_BLIND;
    fd->start_ms = now_ms;
    fd->out_q32 = q32(throttle);
    fd->blind_q32 = fd->hover_q32;
    fd->i_q32 = 0;
    fd->vs_lpf = vs_cm_s;
    fd->vs_target = vs_cm_s > 0 ? 0 : vs_cm_s < DESCENT_VS_CM_S ? DESCENT_VS_CM_S : vs_cm_s;
    fd->testing = false;
    fd->still_timing = false;
    fd->ground_timing = false;
    fd->stick_seen = false;
}

void fs_descent_stop(fs_descent_t *fd)
{
    fd->mode = FS_DESCENT_OFF;
}

bool fs_descent_active(const fs_descent_t *fd)
{
    return fd->mode != FS_DESCENT_OFF;
}

fix16_t fs_descent_throttle(const fs_descent_t *fd)
{
    return q16(fd->out_q32);
}

static void update_baro(fs_descent_t *fd, const fs_descent_input_t *in, fix16_t dt,
                        bool near_1g)
{
    fd->vs_lpf = fix16_add(fd->vs_lpf,
                           fix16_mul(fix16_mul(VS_RATE, dt),
                                     fix16_sub(in->vs_cm_s, fd->vs_lpf)));

    /* Not descending although asked to: maybe on the ground.  Test it. */
    bool still = near_1g && fd->vs_lpf > STILL_VS_CM_S;
    if (held_for(still, &fd->still_timing, &fd->still_ms, in->now_ms, STILL_MS))
        fd->testing = true;
    if (!near_1g || fd->vs_lpf < SINK_VS_CM_S)
        fd->testing = false;                /* it fell: still flying */

    if (fd->testing)
    {
        fd->out_q32 = slew(fd->out_q32, floor_q32(fd), TEST_RAMP_PER_S, dt);
        return;
    }

    fd->vs_target = fix16_sub(fd->vs_target, fix16_mul(DESCENT_EASE, dt));
    if (fd->vs_target < DESCENT_VS_CM_S)
        fd->vs_target = DESCENT_VS_CM_S;

    fix16_t err = fix16_sub(fd->vs_target, in->vs_cm_s);
    int64_t p = q32(fix16_mul(in->vel_p, err));
    int64_t i = fd->i_q32 + (int64_t)fix16_mul(in->vel_i, err) * dt;
    i = clamp64(i, -I_LIMIT_Q32, I_LIMIT_Q32);

    int64_t want = fd->hover_q32 + p + i;
    int64_t lo = of_hover(fd, in->vs_cm_s > CLIMBING_VS_CM_S ? FLY_MIN_CLIMBING : FLY_MIN);
    int64_t hi = of_hover(fd, FLY_MAX);
    if ((want > lo || err > 0) && (want < hi || err < 0) &&
        in->vs_cm_s <= CLIMBING_VS_CM_S)
        fd->i_q32 = i;                      /* no wind-up at a limit or in a climb */

    fd->out_q32 = slew(fd->out_q32, clamp64(want, lo, hi), SLEW_PER_S, dt);
}

fs_descent_result_t fs_descent_update(fs_descent_t *fd, const fs_descent_input_t *in)
{
    if (fd->mode == FS_DESCENT_OFF)
        return FS_DESCENT_RUNNING;

    if (abs_fix(in->roll_deg) > MAX_TILT_DEG || abs_fix(in->pitch_deg) > MAX_TILT_DEG)
        return FS_DESCENT_TILT;
    if ((uint32_t)(in->now_ms - fd->start_ms) >= MAX_TIME_MS)
        return FS_DESCENT_TIME_LIMIT;

    fix16_t dt = in->dt_s;
    if (dt < 0) dt = 0;
    if (dt > DT_MAX_S) dt = DT_MAX_S;

    bool near_1g = accel_between(in->accel_g, GROUND_ACC_MIN_SQ, GROUND_ACC_MAX_SQ);

    if (fd->mode == FS_DESCENT_BARO && !in->baro_fresh)
    {
        /* Carry on from the throttle that was working, if it is plausible. */
        fd->mode = FS_DESCENT_BLIND;
        fd->blind_q32 = clamp64(fd->out_q32, of_hover(fd, BLIND_START_MIN), fd->hover_q32);
        fd->testing = false;
    }

    if (fd->mode == FS_DESCENT_BARO)
    {
        update_baro(fd, in, dt, near_1g);
    }
    else
    {
        fd->blind_q32 = slew(fd->blind_q32, floor_q32(fd), BLIND_RAMP_PER_S, dt);
        fd->out_q32 = slew(fd->out_q32, fd->blind_q32, SLEW_PER_S, dt);
    }
    fd->out_q32 = clamp64(fd->out_q32, q32(FLOOR_ABS), q32(FIX16_ONE));

    bool ground = near_1g && fd->out_q32 <= of_hover(fd, GROUND_THROTTLE);
    for (int i = 0; i < 3; i++)
        ground = ground && abs_fix(in->gyro_dps[i]) < GROUND_GYRO_DPS;
    if (fd->mode == FS_DESCENT_BARO)
        ground = ground && abs_fix(fd->vs_lpf) < GROUND_VS_CM_S;

    if (held_for(ground, &fd->ground_timing, &fd->ground_ms, in->now_ms, GROUND_MS))
        return FS_DESCENT_TOUCHDOWN;

    return FS_DESCENT_RUNNING;
}

void fs_descent_link_back(fs_descent_t *fd)
{
    fd->stick_seen = false;
}

bool fs_descent_stick_matches(fs_descent_t *fd, fix16_t stick)
{
    fix16_t now = fs_descent_throttle(fd);
    bool crossed = fd->stick_seen &&
                   ((fd->stick_prev < now && stick >= now) ||
                    (fd->stick_prev > now && stick <= now));

    fd->stick_seen = true;
    fd->stick_prev = stick;
    return crossed || abs_fix(fix16_sub(stick, now)) <= STICK_MATCH;
}
