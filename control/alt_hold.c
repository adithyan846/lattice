#include "alt_hold.h"

#include <limits.h>
#include <stddef.h>

/* Alpha-beta filter gains for a ~20 Hz barometer. */
#define ALT_HOLD_EST_ALPHA          F16(0.35)
#define ALT_HOLD_EST_BETA           F16(0.05)
#define ALT_HOLD_EST_DT_MIN_S       F16(0.005)   /* reject absurd sample spacing */
#define ALT_HOLD_EST_DT_MAX_S       F16(0.25)
#define ALT_HOLD_EST_VS_LIMIT       F16(2000.0)  /* cm/s */
#define ALT_HOLD_EST_RESIDUAL_LIMIT_CM  10000    /* ignore > 100 m jumps */

/* Controller limits. */
#define ALT_HOLD_CTRL_DT_MAX_S      F16(0.1)
#define ALT_HOLD_TARGET_RANGE_CM    10000        /* +/- 100 m from engage altitude */
#define ALT_HOLD_I_LIMIT            F16(0.25)    /* max integral throttle contribution */
#define ALT_HOLD_P_LIMIT            F16(2.0)     /* sanity clamp before adding terms */

static fix16_t clamp_fix(fix16_t v, fix16_t lo, fix16_t hi)
{
    if (lo > hi)
    {
        fix16_t t = lo;
        lo = hi;
        hi = t;
    }
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static fix16_t clamp_sym(fix16_t v, fix16_t limit)
{
    if (limit < 0)
        limit = 0;
    if (v >  limit) return limit;
    if (v < -limit) return -limit;
    return v;
}

/* Exact Q16*Q16*Q16 -> Q16 product with rounding.  Multiplying the three
 * factors separately in fix16 loses the whole step whenever the gain and the
 * tick time are small (e.g. 0.0008 throttle/(cm/s)/s at 500 Hz). */
static fix16_t mul3_q16(fix16_t a, fix16_t b, fix16_t c)
{
    int64_t p = (int64_t)a * (int64_t)b * (int64_t)c;

    if (p >= 0)
        p = (p + (INT64_C(1) << 31)) >> 32;
    else
        p = -(((-p) + (INT64_C(1) << 31)) >> 32);

    if (p > INT32_MAX) return INT32_MAX;
    if (p < INT32_MIN) return INT32_MIN;
    return (fix16_t)p;
}

static int32_t q16_to_i32(int64_t q16)
{
    int64_t rounded;

    if (q16 >= 0)
        rounded = (q16 + 32768) >> 16;
    else
        rounded = -(((-q16) + 32768) >> 16);

    if (rounded > INT32_MAX) return INT32_MAX;
    if (rounded < INT32_MIN) return INT32_MIN;
    return (int32_t)rounded;
}

void alt_hold_init(alt_hold_t *ah, const alt_hold_config_t *cfg)
{
    if (ah == NULL)
        return;

    *ah = (alt_hold_t){0};
    if (cfg != NULL)
        ah->cfg = *cfg;
}

void alt_hold_set_config(alt_hold_t *ah, const alt_hold_config_t *cfg)
{
    if (ah == NULL || cfg == NULL)
        return;
    ah->cfg = *cfg;
}

void alt_hold_estimator_reset(alt_hold_t *ah)
{
    if (ah == NULL)
        return;

    ah->have_altitude = false;
    ah->altitude_q16_cm = 0;
    ah->vs_cm_s = 0;
}

void alt_hold_estimator_update(alt_hold_t *ah, int32_t altitude_cm, fix16_t dt_s)
{
    if (ah == NULL)
        return;

    if (!ah->have_altitude)
    {
        ah->altitude_q16_cm = (int64_t)altitude_cm * 65536;
        ah->vs_cm_s = 0;
        ah->have_altitude = true;
        return;
    }

    if (dt_s < ALT_HOLD_EST_DT_MIN_S)
        dt_s = ALT_HOLD_EST_DT_MIN_S;
    if (dt_s > ALT_HOLD_EST_DT_MAX_S)
        dt_s = ALT_HOLD_EST_DT_MAX_S;

    /* Predict with the old vertical speed. */
    int64_t predicted = ah->altitude_q16_cm + fix16_mul(ah->vs_cm_s, dt_s);

    /* Residual = measured - predicted, in Q16.16 cm. */
    int64_t residual64 = ((int64_t)altitude_cm * 65536) - predicted;
    const int64_t limit = (int64_t)ALT_HOLD_EST_RESIDUAL_LIMIT_CM << 16;

    if (residual64 > limit) residual64 = limit;
    if (residual64 < -limit) residual64 = -limit;

    fix16_t residual = (fix16_t)residual64;

    /* alpha-beta correction: position += alpha * residual,
     * velocity += beta * residual / dt. */
    fix16_t alt_correction = fix16_mul(ALT_HOLD_EST_ALPHA, residual);
    fix16_t beta_residual = fix16_mul(ALT_HOLD_EST_BETA, residual);
    fix16_t vel_correction = fix16_div(beta_residual, dt_s);

    ah->altitude_q16_cm = predicted + alt_correction;
    ah->vs_cm_s = clamp_sym(fix16_add(ah->vs_cm_s, vel_correction),
                            ALT_HOLD_EST_VS_LIMIT);
}

bool alt_hold_engage(alt_hold_t *ah, fix16_t pilot_throttle)
{
    if (ah == NULL || !ah->have_altitude)
        return false;

    ah->base_throttle = clamp_fix(pilot_throttle, 0, FIX16_ONE);
    ah->engage_q16_cm = ah->altitude_q16_cm;
    ah->target_q16_cm = ah->altitude_q16_cm;
    ah->vs_target_cm_s = 0;
    ah->i_term = 0;
    ah->output_throttle = clamp_fix(ah->base_throttle,
                                    clamp_fix(ah->cfg.min_thr, 0, FIX16_ONE),
                                    clamp_fix(ah->cfg.max_thr, 0, FIX16_ONE));
    ah->engaged = true;
    return true;
}

void alt_hold_disengage(alt_hold_t *ah)
{
    if (ah == NULL)
        return;

    ah->engaged = false;
    ah->vs_target_cm_s = 0;
    ah->i_term = 0;
    ah->output_throttle = 0;
}

bool alt_hold_is_engaged(const alt_hold_t *ah)
{
    return ah != NULL && ah->engaged;
}

bool alt_hold_has_altitude(const alt_hold_t *ah)
{
    return ah != NULL && ah->have_altitude;
}

fix16_t alt_hold_update(alt_hold_t *ah, fix16_t pilot_throttle, fix16_t dt_s)
{
    if (ah == NULL || !ah->engaged)
        return 0;

    if (dt_s < 0)
        dt_s = 0;
    if (dt_s > ALT_HOLD_CTRL_DT_MAX_S)
        dt_s = ALT_HOLD_CTRL_DT_MAX_S;

    fix16_t max_vs = ah->cfg.max_vs;
    if (max_vs < 0) max_vs = 0;

    fix16_t pos_p = ah->cfg.pos_p;
    fix16_t vel_p = ah->cfg.vel_p;
    fix16_t vel_i = ah->cfg.vel_i;
    if (pos_p < 0) pos_p = 0;
    if (vel_p < 0) vel_p = 0;
    if (vel_i < 0) vel_i = 0;

    fix16_t min_thr = clamp_fix(ah->cfg.min_thr, 0, FIX16_ONE);
    fix16_t max_thr = clamp_fix(ah->cfg.max_thr, 0, FIX16_ONE);
    if (max_thr < min_thr)
        max_thr = min_thr;

    /* Pilot throttle movement integrates the altitude target. */
    fix16_t pilot = clamp_fix(pilot_throttle, 0, FIX16_ONE);
    fix16_t deviation = fix16_sub(pilot, ah->base_throttle);
    fix16_t target_rate = clamp_sym(fix16_mul(deviation, max_vs), max_vs);

    ah->target_q16_cm += fix16_mul(target_rate, dt_s);

    /* Keep the target within a sane band of the engage altitude. */
    const int64_t range = (int64_t)ALT_HOLD_TARGET_RANGE_CM << 16;
    int64_t offset = ah->target_q16_cm - ah->engage_q16_cm;
    if (offset > range) offset = range;
    if (offset < -range) offset = -range;
    ah->target_q16_cm = ah->engage_q16_cm + offset;

    /* Altitude error -> vertical speed setpoint (P), clamped to max_vs. */
    int64_t error64 = ah->target_q16_cm - ah->altitude_q16_cm;
    const int64_t error_limit = (int64_t)ALT_HOLD_EST_RESIDUAL_LIMIT_CM << 16;
    if (error64 > error_limit) error64 = error_limit;
    if (error64 < -error_limit) error64 = -error_limit;

    fix16_t vs_target = clamp_sym(fix16_mul(pos_p, (fix16_t)error64), max_vs);
    ah->vs_target_cm_s = vs_target;

    /* Vertical speed error -> PI throttle around base throttle. */
    fix16_t vs_error = fix16_sub(vs_target, ah->vs_cm_s);
    fix16_t p_term = clamp_fix(fix16_mul(vel_p, vs_error),
                               -ALT_HOLD_P_LIMIT, ALT_HOLD_P_LIMIT);

    fix16_t i_term = ah->i_term;
    if (vel_i <= 0)
    {
        i_term = 0;
    }
    else
    {
        fix16_t step = mul3_q16(vel_i, vs_error, dt_s);
        i_term = clamp_sym(fix16_add(i_term, step), ALT_HOLD_I_LIMIT);
    }

    fix16_t output = fix16_add(
        fix16_add(ah->base_throttle, p_term), i_term);

    /* Conditional integration: freeze the I-term when the output is clamped
     * and the error would push it further into the limit. */
    bool pushing_high = output > max_thr && vs_error > 0;
    bool pushing_low  = output < min_thr && vs_error < 0;

    if (pushing_high || pushing_low)
    {
        i_term = ah->i_term;
        output = fix16_add(fix16_add(ah->base_throttle, p_term), i_term);
    }
    else
    {
        ah->i_term = i_term;
    }

    output = clamp_fix(output, min_thr, max_thr);
    ah->output_throttle = output;
    return output;
}

int32_t alt_hold_altitude_cm(const alt_hold_t *ah)
{
    if (ah == NULL || !ah->have_altitude)
        return 0;
    return q16_to_i32(ah->altitude_q16_cm);
}

int32_t alt_hold_target_cm(const alt_hold_t *ah)
{
    if (ah == NULL)
        return 0;
    return q16_to_i32(ah->target_q16_cm);
}

fix16_t alt_hold_vertical_speed_cm_s(const alt_hold_t *ah)
{
    return ah != NULL ? ah->vs_cm_s : 0;
}

fix16_t alt_hold_vs_target_cm_s(const alt_hold_t *ah)
{
    return ah != NULL ? ah->vs_target_cm_s : 0;
}

fix16_t alt_hold_output_throttle(const alt_hold_t *ah)
{
    return ah != NULL ? ah->output_throttle : 0;
}
