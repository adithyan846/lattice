#include "fs_descent.h"

#include <stddef.h>

/* Has it left the ground?  Only a flying drone can push itself up. */
#define THROTTLE_LOW            F16(0.05)       /* below this: on the ground   */
#define LIFT_ACC                F16(1.05)       /* g, for LIFT_MS              */
#define LIFT_CM                 100             /* or this much height         */
#define LIFT_MS                 100U

/* Hover reference */
#define HOVER_MIN               F16(0.05)
#define LEARN_MIN_S             F16(0.1)        /* averaging time: all of the  */
#define LEARN_MAX_S             F16(3.0)        /* flight so far, up to 3 s    */
#define LEARN_DESCENT_S         F16(0.5)
#define LEARN_ACC_MIN           F16(0.3)        /* less thrust tells nothing   */
#define G_CM_S2                 F16(980.7)
#define UP_GAIN                 F16(0.0225)     /* per sample of 45 ms: 2 s    */
#define ACC_ERR_GAIN            F16(0.0028)     /* slow: found on the ground first */
#define ACC_ERR_GROUND_S        F16(1.0)        /* average of the last second  */
#define ACC_ERR_MAX             F16(60.0)       /* cm/s^2, 6%                  */

/* Descent */
#define DESCENT_VS_CM_S         F16(-50.0)
#define DESCENT_EASE            F16(25.0)       /* cm/s per s: reach it in 2 s */
#define SLEW_PER_S              F16(0.5)        /* fastest throttle change     */
#define BLIND_START             F16(0.70)       /* x hover: 0.91 if hover was learned
                                                 * 30% too high, so it still sinks */
#define BLIND_RAMP_PER_S        F16(0.03)
#define FLY_MIN                 F16(0.88)       /* x hover, while flying: a noisy
                                                 * barometer cannot make it drop */
#define FLY_MIN_CLIMBING        F16(0.70)       /* x hover, to stop a climb    */
#define CLIMBING_VS_CM_S        F16(50.0)
#define FLY_MAX                 F16(1.25)       /* x hover                     */
#define FLOOR                   F16(0.50)       /* x hover, while testing      */
#define FLOOR_ABS               F16(0.08)       /* attitude control stops at 0.05 */
#define I_LIMIT_Q32             ((int64_t)F16(0.10) << 16)
#define VS_RATE                 F16(2.0)        /* 1 / 0.5 s climb-rate filter */

/* vel_p and vel_i are throttle amounts found with a drone that hovers here.
 * A heavier drone needs more throttle for the same push: scale with hover.
 * Limited, because the measured hover can be wrong just after takeoff. */
#define GAIN_HOVER              F16(0.33)
#define GAIN_SCALE_MIN          F16(0.5)        /* hover 0.165 */
#define GAIN_SCALE_MAX          F16(2.0)        /* hover 0.66  */

/* Is it on the ground? */
#define STILL_VS_CM_S           F16(-20.0)      /* above this = not descending */
#define SINK_UP_CM_S            F16(-30.0)      /* same, by the quicker estimate */
#define SINK_VS_CM_S            F16(-30.0)      /* below this = still flying   */
#define STILL_MS                2000U           /* 1 s mistook the start for ground */
#define TEST_RAMP_PER_S         F16(0.15)
#define GROUND_THROTTLE         F16(0.60)       /* x hover                     */
#define GROUND_ACC_MIN_SQ       F16(0.7225)     /* 0.85 g squared              */
#define GROUND_ACC_MAX_SQ       F16(1.3225)     /* 1.15 g squared              */
#define GROUND_GYRO_DPS         F16(20.0)
#define GROUND_VS_CM_S          F16(25.0)
#define GROUND_MS               1000U

/* The same question without a barometer: does thrust move the reading? */
#define PROBE_BELOW             F16(0.72)       /* x hover                     */
#define PROBE_STEP              F16(0.20)       /* x hover                     */
#define PROBE_WAIT_MS           700U            /* quiet this long first       */
#define PROBE_MS                500U            /* moved, and back again       */
#define PROBE_LPF_RATE          F16(10.0)       /* 1 / 0.1 s                   */
#define PROBE_GROUND_G          F16(0.07)       /* half of the least seen flying */

/* Limits */
#define MAX_TIME_MS             60000U
#define BLIND_MAX_MS            15000U          /* 30 m take at most 7 s       */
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
    fd->flying = false;
    fd->lift_timing = false;
    fd->learn_s = 0;
    fd->up_cm_s = 0;
    fd->hover_q32 = 0;
}

bool fs_descent_flying(const fs_descent_t *fd)
{
    return fd->flying;
}

/* Thrust / weight.  The propellers push along body z. */
static fix16_t lift_g(const fs_descent_t *fd, const fs_descent_input_t *in)
{
    return fix16_sub(-in->accel_g[2], fix16_div(fd->acc_err, G_CM_S2));
}

static void limit_acc_err(fs_descent_t *fd)
{
    if (fd->acc_err > ACC_ERR_MAX)  fd->acc_err = ACC_ERR_MAX;
    if (fd->acc_err < -ACC_ERR_MAX) fd->acc_err = -ACC_ERR_MAX;
}

/* At rest on the ground it must read exactly 1 g: the rest is its own error. */
static void check_accel(fs_descent_t *fd, const fs_descent_input_t *in)
{
    fix16_t extra = fix16_mul(fix16_sub(-in->accel_g[2], FIX16_ONE), G_CM_S2);
    if (abs_fix(extra) > ACC_ERR_MAX)
        return;                             /* being moved, or falling */
    fd->still_s = fix16_add(fd->still_s, in->dt_s);
    if (fd->still_s > ACC_ERR_GROUND_S)
        fd->still_s = ACC_ERR_GROUND_S;
    if (fd->still_s > 0)
        fd->acc_err = fix16_add(fd->acc_err,
                                fix16_mul(fix16_div(in->dt_s, fd->still_s),
                                          fix16_sub(extra, fd->acc_err)));
}

static void notice_takeoff(fs_descent_t *fd, const fs_descent_input_t *in)
{
    bool up = lift_g(fd, in) > LIFT_ACC ||
              (in->baro_fresh && in->altitude_cm - fd->ground_cm > LIFT_CM);

    if (!fd->flying &&
        held_for(up, &fd->lift_timing, &fd->lift_ms, in->now_ms, LIFT_MS))
    {
        fd->flying = true;
        fd->learn_s = 0;
    }
}

/* Move the hover reference towards throttle / lift, averaging over tau
 * (tau = dt: take it as it is). */
static void measure_hover(fs_descent_t *fd, const fs_descent_input_t *in,
                          fix16_t throttle, fix16_t tau)
{
    if (lift_g(fd, in) < LEARN_ACC_MIN || in->dt_s <= 0)
        return;
    fix16_t hover = fix16_div(throttle, lift_g(fd, in));
    if (hover < HOVER_MIN) hover = HOVER_MIN;
    if (hover > FIX16_ONE) hover = FIX16_ONE;
    fd->hover_q32 += (q32(hover) - fd->hover_q32) / 65536 * fix16_div(in->dt_s, tau);
}

/* The part of the thrust that points straight up, in g.  Leaning 30 deg takes
 * 13% more thrust just to stay level: taken as body z alone, that looks like a
 * climb of 1.3 m/s more every second, and the descent then cut the throttle. */
static fix16_t vertical_g(const fs_descent_t *fd, const fs_descent_input_t *in)
{
    if (!in->accel_is_body)
        return lift_g(fd, in);
    const fix16_t *a = in->accel_g;
    fix16_t side = fix16_add(fix16_mul(a[1], fix16_sin(in->roll_deg)),
                             fix16_mul(a[2], fix16_cos(in->roll_deg)));
    fix16_t down = fix16_sub(fix16_mul(side, fix16_cos(in->pitch_deg)),
                             fix16_mul(a[0], fix16_sin(in->pitch_deg)));
    return fix16_sub(-down, fix16_div(fd->acc_err, G_CM_S2));
}

/* Climb rate: the accelerometer at once, the barometer in the long run. */
static void track_climb(fs_descent_t *fd, const fs_descent_input_t *in)
{
    fix16_t acc = fix16_mul(fix16_sub(vertical_g(fd, in), FIX16_ONE), G_CM_S2);
    fd->up_cm_s = fix16_add(fd->up_cm_s, fix16_mul(acc, in->dt_s));
    if (in->baro_fresh && in->baro_new)
    {
        fix16_t diff = fix16_sub(in->vs_cm_s, fd->up_cm_s);
        fd->up_cm_s = fix16_add(fd->up_cm_s, fix16_mul(UP_GAIN, diff));
        fd->acc_err = fix16_sub(fd->acc_err, fix16_mul(ACC_ERR_GAIN, diff));
        limit_acc_err(fd);
    }
}

void fs_descent_learn(fs_descent_t *fd, const fs_descent_input_t *in)
{
    if (in->throttle < THROTTLE_LOW)
    {
        fs_descent_forget(fd);
        fd->ground_cm = in->altitude_cm;
        check_accel(fd, in);
        return;
    }

    track_climb(fd, in);
    notice_takeoff(fd, in);
    if (!fd->flying)
    {
        fd->hover_q32 = q32(in->throttle);  /* not known yet: assume about this */
        return;
    }
    if (fd->learn_s == 0)
        measure_hover(fd, in, in->throttle, in->dt_s);  /* forget that guess */

    fd->learn_s = fix16_add(fd->learn_s, in->dt_s);
    if (fd->learn_s > LEARN_MAX_S)
        fd->learn_s = LEARN_MAX_S;
    measure_hover(fd, in, in->throttle,
                  fd->learn_s > LEARN_MIN_S ? fd->learn_s : LEARN_MIN_S);
}

static void go_blind(fs_descent_t *fd, uint32_t now_ms)
{
    fd->mode = FS_DESCENT_BLIND;
    fd->blind_q32 = of_hover(fd, BLIND_START);
    fd->blind_ms = now_ms;
    fd->probe = 0;
    fd->probe_lpf = 0;
    fd->testing = false;
    fd->still_timing = false;
    fd->ground_timing = false;
}

void fs_descent_start(fs_descent_t *fd, uint32_t now_ms, fix16_t throttle,
                      fix16_t vs_cm_s, bool baro_fresh)
{
    if (fd->hover_q32 == 0)
        fd->hover_q32 = q32(throttle);

    fd->mode = FS_DESCENT_BARO;
    fd->start_ms = now_ms;
    fd->out_q32 = q32(throttle);
    fd->i_q32 = 0;
    fd->vs_lpf = vs_cm_s;
    fd->vs_target = vs_cm_s > 0 ? 0 : vs_cm_s < DESCENT_VS_CM_S ? DESCENT_VS_CM_S : vs_cm_s;
    fd->testing = false;
    fd->still_timing = false;
    fd->ground_timing = false;
    fd->stick_seen = false;
    if (!baro_fresh)
        go_blind(fd, now_ms);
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

static fix16_t gain_scale(const fs_descent_t *fd)
{
    fix16_t scale = fix16_div(q16(fd->hover_q32), GAIN_HOVER);
    if (scale < GAIN_SCALE_MIN) return GAIN_SCALE_MIN;
    if (scale > GAIN_SCALE_MAX) return GAIN_SCALE_MAX;
    return scale;
}

static void update_baro(fs_descent_t *fd, const fs_descent_input_t *in, fix16_t dt,
                        bool near_1g)
{
    fd->vs_lpf = fix16_add(fd->vs_lpf,
                           fix16_mul(fix16_mul(VS_RATE, dt),
                                     fix16_sub(in->vs_cm_s, fd->vs_lpf)));

    /* Not descending although asked to: maybe on the ground.  Test it. */
    bool still = near_1g && fd->vs_lpf > STILL_VS_CM_S && fd->up_cm_s > SINK_UP_CM_S;
    if (held_for(still, &fd->still_timing, &fd->still_ms, in->now_ms, STILL_MS))
        fd->testing = true;
    if (!near_1g || fd->vs_lpf < SINK_VS_CM_S)
        fd->testing = false;                /* it fell: still flying */

    /* Keep measuring hover, but only while it clearly moves up or down: lying
     * on the ground at low throttle would look like a very low hover. */
    if (fd->flying && (!near_1g || fd->vs_lpf < SINK_VS_CM_S ||
                       fd->vs_lpf > -SINK_VS_CM_S))
        measure_hover(fd, in, q16(fd->out_q32), LEARN_DESCENT_S);

    if (fd->testing)
    {
        fd->out_q32 = slew(fd->out_q32, floor_q32(fd), TEST_RAMP_PER_S, dt);
        return;
    }

    fd->vs_target = fix16_sub(fd->vs_target, fix16_mul(DESCENT_EASE, dt));
    if (fd->vs_target < DESCENT_VS_CM_S)
        fd->vs_target = DESCENT_VS_CM_S;

    fix16_t err = fix16_sub(fd->vs_target, fd->up_cm_s);
    fix16_t push = fix16_mul(err, gain_scale(fd));
    int64_t p = q32(fix16_mul(in->vel_p, push));
    int64_t i = fd->i_q32 + (int64_t)fix16_mul(in->vel_i, push) * dt;
    i = clamp64(i, -I_LIMIT_Q32, I_LIMIT_Q32);

    int64_t want = fd->hover_q32 + p + i;
    int64_t lo = of_hover(fd, fd->up_cm_s > CLIMBING_VS_CM_S ? FLY_MIN_CLIMBING : FLY_MIN);
    int64_t hi = of_hover(fd, FLY_MAX);
    if ((want > lo || err > 0) && (want < hi || err < 0) &&
        fd->up_cm_s <= CLIMBING_VS_CM_S)
        fd->i_q32 = i;                      /* no wind-up at a limit or in a climb */

    fd->out_q32 = slew(fd->out_q32, clamp64(want, lo, hi), SLEW_PER_S, dt);
}

static bool gyros_quiet(const fs_descent_input_t *in)
{
    for (int i = 0; i < 3; i++)
        if (abs_fix(in->gyro_dps[i]) >= GROUND_GYRO_DPS)
            return false;
    return true;
}

/* Feel for the ground without a barometer, see fs_descent.h.  True: landed. */
static bool probe_ground(fs_descent_t *fd, const fs_descent_input_t *in, fix16_t dt)
{
    fix16_t lift = lift_g(fd, in);
    if (fd->probe_lpf == 0)
        fd->probe_lpf = lift;
    fd->probe_lpf = fix16_add(fd->probe_lpf, fix16_mul(fix16_mul(PROBE_LPF_RATE, dt),
                                                       fix16_sub(lift, fd->probe_lpf)));
    bool quiet = gyros_quiet(in);

    if (fd->probe == 0)
    {
        bool ready = quiet && fd->out_q32 <= of_hover(fd, PROBE_BELOW);
        if (held_for(ready, &fd->still_timing, &fd->still_ms, in->now_ms, PROBE_WAIT_MS))
        {
            fd->probe = 1;
            fd->probe_ms = in->now_ms;
            fd->probe_before = fd->probe_lpf;
        }
        return false;
    }
    if (!quiet)                                 /* disturbed: that tells nothing */
    {
        fd->probe = 0;
        fd->still_timing = false;
        fd->testing = false;
        return false;
    }
    if ((uint32_t)(in->now_ms - fd->probe_ms) < PROBE_MS)
        return false;
    fd->probe_ms = in->now_ms;
    if (fd->probe == 1)
    {
        fd->probe = 2;
        fd->probe_during = fd->probe_lpf;
        return false;
    }

    fix16_t around = fix16_add(fd->probe_before, fd->probe_lpf) / 2;
    bool ground = abs_fix(fix16_sub(around, fd->probe_during)) < PROBE_GROUND_G;
    bool again = ground && fd->testing;
    fd->testing = ground;
    fd->probe = 0;
    fd->still_timing = false;
    return again;
}

static bool update_blind(fs_descent_t *fd, const fs_descent_input_t *in, fix16_t dt)
{
    if (fd->probe == 0)
        fd->blind_q32 = slew(fd->blind_q32, floor_q32(fd), BLIND_RAMP_PER_S, dt);

    int64_t goal = fd->blind_q32;
    int64_t step = of_hover(fd, PROBE_STEP);
    if (fd->probe == 1)                         /* up only if there is no room below */
        goal += goal - step < q32(FLOOR_ABS) ? step : -step;
    fd->out_q32 = slew(fd->out_q32, goal, SLEW_PER_S, dt);
    return probe_ground(fd, in, dt);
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
        go_blind(fd, in->now_ms);

    track_climb(fd, in);
    notice_takeoff(fd, in);

    if (fd->mode == FS_DESCENT_BLIND)
    {
        if ((uint32_t)(in->now_ms - fd->blind_ms) >= BLIND_MAX_MS)
            return FS_DESCENT_TIME_LIMIT;
        bool landed = update_blind(fd, in, dt);
        fd->out_q32 = clamp64(fd->out_q32, q32(FLOOR_ABS), q32(FIX16_ONE));
        return landed ? FS_DESCENT_TOUCHDOWN : FS_DESCENT_RUNNING;
    }

    update_baro(fd, in, dt, near_1g);
    fd->out_q32 = clamp64(fd->out_q32, q32(FLOOR_ABS), q32(FIX16_ONE));

    bool ground = near_1g && fd->out_q32 <= of_hover(fd, GROUND_THROTTLE) &&
                  gyros_quiet(in) && abs_fix(fd->vs_lpf) < GROUND_VS_CM_S;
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
