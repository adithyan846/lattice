/***********************************************************************************
 * FILE ID         : params.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Tunable parameter table (see params.h)
 *
 * The table only describes each parameter; the value itself lives in the
 * orchestrator (rate PID settings, angle loop, gyro filter), so there is one
 * source of truth.  read_value()/write_value() convert between the scaled
 * decimal integer on the wire and the controller's fixed-point formats
 * (Q4.28 for PID gains, Q16.16 for everything else).
 ***********************************************************************************/

#include "params.h"
#include "orchestrator.h"

#include <stddef.h>

typedef enum
{
    T_RATE_P,
    T_RATE_I,
    T_RATE_D,
    T_RATE_IMAX,
    T_RATE_OMAX,
    T_RATE_DLPF,
    T_ANGLE_P,
    T_ANGLE_MAXRATE,
    T_GYRO_LPF,
    T_ITERM_TAKEOFF,
    T_TRIM_ROLL,
    T_TRIM_PITCH,
    T_ALT_POS_P,
    T_ALT_VEL_P,
    T_ALT_VEL_I,
    T_ALT_MAX_VS,
    T_ALT_MIN_THR,
    T_ALT_MAX_THR,
    T_BATT_DIVIDER,
    T_BATT_ACTION,
} target_t;

typedef struct
{
    const char *name;
    uint8_t  target;        /* target_t */
    uint8_t  axis;          /* orch_axis_t, rate targets only */
    uint8_t  decimals;
    uint8_t  flags;
    int32_t  min;
    int32_t  max;
} param_def_t;

#define A   PARAM_F_ARMED_OK

/* Ranges are generous around the F450 defaults but keep a typo (an extra
 * zero) from reaching the motors. */
#define RATE_AXIS(NAME, AX)                                                       \
    { "RATE_" NAME "_P",    T_RATE_P,    AX, 7, A, 0,   200000 }, /* 0..0.02  */  \
    { "RATE_" NAME "_I",    T_RATE_I,    AX, 7, A, 0,   200000 }, /* 0..0.02  */  \
    { "RATE_" NAME "_D",    T_RATE_D,    AX, 7, A, 0,    10000 }, /* 0..0.001 */  \
    { "RATE_" NAME "_IMAX", T_RATE_IMAX, AX, 3, A, 0,      500 }, /* 0..0.5   */  \
    { "RATE_" NAME "_OMAX", T_RATE_OMAX, AX, 3, 0, 100,   1000 }, /* 0.1..1   */  \
    { "RATE_" NAME "_DLPF", T_RATE_DLPF, AX, 1, 0, 50,    2000 }  /* 5..200Hz */

static const param_def_t g_defs[] =
{
    RATE_AXIS("ROLL",  ORCH_AXIS_ROLL),
    RATE_AXIS("PITCH", ORCH_AXIS_PITCH),
    RATE_AXIS("YAW",   ORCH_AXIS_YAW),
    { "ANGLE_P",       T_ANGLE_P,       0, 2, A, 0,    1000 }, /* 0..10      */
    { "ANGLE_MAXRATE", T_ANGLE_MAXRATE, 0, 0, 0, 30,    360 }, /* dps        */
    { "GYRO_LPF_HZ",   T_GYRO_LPF,      0, 1, 0, 100,  2000 }, /* 10..200 Hz */
    { "ITERM_TAKEOFF", T_ITERM_TAKEOFF, 0, 2, 0, 10,     90 }, /* throttle   */
    { "ACC_TRIM_ROLL", T_TRIM_ROLL,     0, 2, 0, -1000, 1000 }, /* +-10 deg  */
    { "ACC_TRIM_PITCH",T_TRIM_PITCH,    0, 2, 0, -1000, 1000 }, /* +-10 deg  */
    { "ALT_POS_P",     T_ALT_POS_P,     0, 2, 0, 0,      500 }, /* 0..5       */
    { "ALT_VEL_P",     T_ALT_VEL_P,     0, 4, 0, 0,     1000 }, /* 0..0.1     */
    { "ALT_VEL_I",     T_ALT_VEL_I,     0, 5, 0, 0,    10000 }, /* 0..0.1     */
    { "ALT_MAX_VS",    T_ALT_MAX_VS,    0, 0, 0, 10,     500 }, /* cm/s       */
    { "ALT_MIN_THR",   T_ALT_MIN_THR,   0, 2, 0, 0,      100 }, /* throttle   */
    { "ALT_MAX_THR",   T_ALT_MAX_THR,   0, 2, 0, 0,      100 }, /* throttle   */
    { "BATT_DIVIDER",  T_BATT_DIVIDER,  0, 3, 0, 1000, 30000 }, /* pack / pin */
    { "BATT_ACTION",   T_BATT_ACTION,   0, 0, 0, 0,        1 }, /* 0 = off    */
};

#undef A
#undef RATE_AXIS

#define PARAM_COUNT     (sizeof(g_defs) / sizeof(g_defs[0]))

static int32_t g_default[PARAM_COUNT];
static bool    g_loading;       /* values come from the saved record */

/* ============================================================================
 * FIXED POINT <-> SCALED DECIMAL  (rounded half away from zero; the level
 * trims are the only negative values)
 * ========================================================================== */

static const int64_t g_pow10[] =
    { 1, 10, 100, 1000, 10000, 100000, 1000000, 10000000 };

static int32_t fixed_to_scaled(int32_t fixed, uint32_t shift, uint8_t decimals)
{
    int64_t v = (int64_t)fixed * g_pow10[decimals];
    int64_t half = (int64_t)1 << (shift - 1U);
    int64_t mag = ((v < 0 ? -v : v) + half) >> shift;
    return (int32_t)(v < 0 ? -mag : mag);
}

static int32_t scaled_to_fixed(int32_t scaled, uint32_t shift, uint8_t decimals)
{
    int64_t p = g_pow10[decimals];
    int64_t n = (int64_t)scaled * ((int64_t)1 << shift);
    int64_t mag = ((n < 0 ? -n : n) + p / 2) / p;
    return (int32_t)(n < 0 ? -mag : mag);
}

/* ============================================================================
 * READ / WRITE THE ORCHESTRATOR
 * ========================================================================== */

static int32_t read_value(const param_def_t *d)
{
    pid_params_t pid;
    alt_hold_config_t alt;
    orchestrator_get_rate_pid((orch_axis_t)d->axis, &pid);
    orchestrator_get_alt_hold_config(&alt);

    switch ((target_t)d->target)
    {
    case T_RATE_P:        return fixed_to_scaled(pid.kp, PID_GAIN_SHIFT, d->decimals);
    case T_RATE_I:        return fixed_to_scaled(pid.ki, PID_GAIN_SHIFT, d->decimals);
    case T_RATE_D:        return fixed_to_scaled(pid.kd, PID_GAIN_SHIFT, d->decimals);
    case T_RATE_IMAX:     return fixed_to_scaled(pid.i_limit, 16, d->decimals);
    case T_RATE_OMAX:     return fixed_to_scaled(pid.out_limit, 16, d->decimals);
    case T_RATE_DLPF:     return fixed_to_scaled(pid.dterm_cutoff_hz, 16, d->decimals);
    case T_ANGLE_P:       return fixed_to_scaled(orchestrator_get_angle_kp(), 16, d->decimals);
    case T_ANGLE_MAXRATE: return fixed_to_scaled(orchestrator_get_angle_max_rate(), 16, d->decimals);
    case T_GYRO_LPF:      return fixed_to_scaled(orchestrator_get_gyro_lpf_hz(), 16, d->decimals);
    case T_ITERM_TAKEOFF: return fixed_to_scaled(orchestrator_get_iterm_takeoff(), 16, d->decimals);
    case T_TRIM_ROLL:
    case T_TRIM_PITCH:
    {
        fix16_t r, p;
        orchestrator_get_level_trim(&r, &p);
        return fixed_to_scaled(d->target == T_TRIM_ROLL ? r : p, 16, d->decimals);
    }
    case T_ALT_POS_P:     return fixed_to_scaled(alt.pos_p, 16, d->decimals);
    case T_ALT_VEL_P:     return fixed_to_scaled(alt.vel_p, 16, d->decimals);
    case T_ALT_VEL_I:     return fixed_to_scaled(alt.vel_i, 16, d->decimals);
    case T_ALT_MAX_VS:    return fixed_to_scaled(alt.max_vs, 16, d->decimals);
    case T_ALT_MIN_THR:   return fixed_to_scaled(alt.min_thr, 16, d->decimals);
    case T_ALT_MAX_THR:   return fixed_to_scaled(alt.max_thr, 16, d->decimals);
    case T_BATT_DIVIDER:  return fixed_to_scaled(orchestrator_get_batt_divider(), 16, d->decimals);
    case T_BATT_ACTION:   return orchestrator_get_batt_action() ? 1 : 0;
    }
    return 0;
}

static void write_value(const param_def_t *d, int32_t scaled)
{
    pid_params_t pid;
    alt_hold_config_t alt;
    orch_axis_t axis = (orch_axis_t)d->axis;
    orchestrator_get_rate_pid(axis, &pid);
    orchestrator_get_alt_hold_config(&alt);

    switch ((target_t)d->target)
    {
    case T_RATE_P:    pid.kp = scaled_to_fixed(scaled, PID_GAIN_SHIFT, d->decimals); break;
    case T_RATE_I:    pid.ki = scaled_to_fixed(scaled, PID_GAIN_SHIFT, d->decimals); break;
    case T_RATE_D:    pid.kd = scaled_to_fixed(scaled, PID_GAIN_SHIFT, d->decimals); break;
    case T_RATE_IMAX: pid.i_limit = scaled_to_fixed(scaled, 16, d->decimals); break;
    case T_RATE_OMAX: pid.out_limit = scaled_to_fixed(scaled, 16, d->decimals); break;
    case T_RATE_DLPF: pid.dterm_cutoff_hz = scaled_to_fixed(scaled, 16, d->decimals); break;

    case T_ANGLE_P:
        orchestrator_set_angle(scaled_to_fixed(scaled, 16, d->decimals),
                               orchestrator_get_angle_max_rate());
        return;
    case T_ANGLE_MAXRATE:
        orchestrator_set_angle(orchestrator_get_angle_kp(),
                               scaled_to_fixed(scaled, 16, d->decimals));
        return;
    case T_GYRO_LPF:
        orchestrator_set_gyro_lpf_hz(scaled_to_fixed(scaled, 16, d->decimals));
        return;
    case T_ITERM_TAKEOFF:
        orchestrator_set_iterm_takeoff(scaled_to_fixed(scaled, 16, d->decimals));
        return;
    case T_TRIM_ROLL:
    case T_TRIM_PITCH:
    {
        fix16_t r, p;
        orchestrator_get_level_trim(&r, &p);
        if (d->target == T_TRIM_ROLL)
            r = scaled_to_fixed(scaled, 16, d->decimals);
        else
            p = scaled_to_fixed(scaled, 16, d->decimals);
        orchestrator_set_level_trim(r, p);
        return;
    }
    case T_ALT_POS_P:
        alt.pos_p = scaled_to_fixed(scaled, 16, d->decimals);
        orchestrator_set_alt_hold_config(&alt);
        return;
    case T_ALT_VEL_P:
        alt.vel_p = scaled_to_fixed(scaled, 16, d->decimals);
        orchestrator_set_alt_hold_config(&alt);
        return;
    case T_ALT_VEL_I:
        alt.vel_i = scaled_to_fixed(scaled, 16, d->decimals);
        orchestrator_set_alt_hold_config(&alt);
        return;
    case T_ALT_MAX_VS:
        alt.max_vs = scaled_to_fixed(scaled, 16, d->decimals);
        orchestrator_set_alt_hold_config(&alt);
        return;
    case T_ALT_MIN_THR:
        alt.min_thr = scaled_to_fixed(scaled, 16, d->decimals);
        orchestrator_set_alt_hold_config(&alt);
        return;
    case T_ALT_MAX_THR:
        alt.max_thr = scaled_to_fixed(scaled, 16, d->decimals);
        orchestrator_set_alt_hold_config(&alt);
        return;
    case T_BATT_DIVIDER:
        orchestrator_set_batt_divider(scaled_to_fixed(scaled, 16, d->decimals), g_loading);
        return;
    case T_BATT_ACTION:
        orchestrator_set_batt_action(scaled != 0, g_loading);
        return;
    }

    orchestrator_set_rate_pid(axis, &pid);
}

/* ============================================================================
 * PUBLIC
 * ========================================================================== */

void params_init(void)
{
    for (uint32_t i = 0; i < PARAM_COUNT; i++)
        g_default[i] = read_value(&g_defs[i]);
}

void params_loading(bool on)
{
    g_loading = on;
}

uint16_t params_count(void)
{
    return (uint16_t)PARAM_COUNT;
}

bool params_get(uint16_t id, param_info_t *info)
{
    if (id >= PARAM_COUNT || info == NULL)
        return false;

    const param_def_t *d = &g_defs[id];
    info->id       = id;
    info->count    = (uint16_t)PARAM_COUNT;
    info->value    = read_value(d);
    info->min      = d->min;
    info->max      = d->max;
    info->def      = g_default[id];
    info->decimals = d->decimals;
    info->flags    = d->flags;
    info->name     = d->name;
    return true;
}

param_status_t params_set(uint16_t id, int32_t value, int32_t *applied)
{
    if (id >= PARAM_COUNT)
        return PARAM_ERR_ID;

    const param_def_t *d = &g_defs[id];
    int32_t current = read_value(d);
    param_status_t status = PARAM_OK;

    if (value < d->min) value = d->min;
    if (value > d->max) value = d->max;

    if (orchestrator_is_armed())
    {
        if ((d->flags & PARAM_F_ARMED_OK) == 0U)
            status = PARAM_ERR_ARMED;
        else if (value > current && (current == 0 || value > 2 * current))
            status = PARAM_ERR_STEP;
    }

    if (status == PARAM_OK && value != current)
        write_value(d, value);

    if (applied != NULL)
        *applied = read_value(d);
    return status;
}

int32_t params_find(const char *name)
{
    for (uint32_t i = 0; i < PARAM_COUNT; i++)
    {
        const char *a = g_defs[i].name, *b = name;
        while (*a != '\0' && *a == *b) { a++; b++; }
        if (*a == '\0' && *b == '\0')
            return (int32_t)i;
    }
    return -1;
}

param_status_t params_reset_defaults(void)
{
    if (orchestrator_is_armed())
        return PARAM_ERR_ARMED;

    for (uint32_t i = 0; i < PARAM_COUNT; i++)
        write_value(&g_defs[i], g_default[i]);
    return PARAM_OK;
}
