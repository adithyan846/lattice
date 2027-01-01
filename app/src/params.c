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
#include "rc_cal.h"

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
    T_RC_CH,
    T_RC_MIN,
    T_RC_MID,
    T_RC_MAX,
    T_RC_REV,
} target_t;

typedef struct
{
    const char *name;
    uint8_t  target;        /* target_t */
    uint8_t  axis;          /* rate targets: orch_axis_t, receiver: rc_axis_t */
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

/* Receiver calibration (rc_cal.h), measured by Lattice GCS */
#define RC_ENDS(NAME, AX)                                                         \
    { "RC_" NAME "_CH",  T_RC_CH,  AX, 0, K, 1, RC_AXIS_COUNT },                  \
    { "RC_" NAME "_MIN", T_RC_MIN, AX, 0, K, RC_CAL_MIN_LO, RC_CAL_MIN_HI },      \
    { "RC_" NAME "_MAX", T_RC_MAX, AX, 0, K, RC_CAL_MAX_LO, RC_CAL_MAX_HI },      \
    { "RC_" NAME "_REV", T_RC_REV, AX, 0, K, 0, 1 }
#define RC_MID(NAME, AX)                                                          \
    { "RC_" NAME "_MID", T_RC_MID, AX, 0, K, RC_CAL_MID_LO, RC_CAL_MID_HI }
#define K   PARAM_F_KEEP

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
    RC_ENDS("ROLL",     RC_AXIS_ROLL),     RC_MID("ROLL",  RC_AXIS_ROLL),
    RC_ENDS("PITCH",    RC_AXIS_PITCH),    RC_MID("PITCH", RC_AXIS_PITCH),
    RC_ENDS("THROTTLE", RC_AXIS_THROTTLE),
    RC_ENDS("YAW",      RC_AXIS_YAW),      RC_MID("YAW",   RC_AXIS_YAW),
};

#undef A
#undef K
#undef RATE_AXIS
#undef RC_ENDS
#undef RC_MID

#define PARAM_COUNT     (sizeof(g_defs) / sizeof(g_defs[0]))

static int32_t g_default[PARAM_COUNT];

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

static bool is_rc(const param_def_t *d)
{
    return d->target >= T_RC_CH;
}

static int32_t read_rc(const param_def_t *d)
{
    rc_cal_axis_t c;
    rc_cal_get((rc_axis_t)d->axis, &c);

    switch ((target_t)d->target)
    {
    case T_RC_CH:  return c.ch;
    case T_RC_MIN: return c.min;
    case T_RC_MID: return c.mid;
    case T_RC_MAX: return c.max;
    default:       return c.rev;
    }
}

static void write_rc(const param_def_t *d, int32_t value)
{
    rc_cal_axis_t c;
    rc_cal_get((rc_axis_t)d->axis, &c);

    switch ((target_t)d->target)
    {
    case T_RC_CH:  c.ch  = (uint8_t)value;  break;
    case T_RC_MIN: c.min = (uint16_t)value; break;
    case T_RC_MID: c.mid = (uint16_t)value; break;
    case T_RC_MAX: c.max = (uint16_t)value; break;
    default:       c.rev = (uint8_t)value;  break;
    }
    rc_cal_set((rc_axis_t)d->axis, &c);
}

static int32_t read_value(const param_def_t *d)
{
    if (is_rc(d))               /* first: an rc_axis_t is not a PID axis */
        return read_rc(d);

    pid_params_t pid;
    orchestrator_get_rate_pid((orch_axis_t)d->axis, &pid);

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
    default:
        break;
    }
    return 0;
}

static void write_value(const param_def_t *d, int32_t scaled)
{
    if (is_rc(d))
    {
        write_rc(d, scaled);
        return;
    }

    pid_params_t pid;
    orch_axis_t axis = (orch_axis_t)d->axis;
    orchestrator_get_rate_pid(axis, &pid);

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
    default:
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
        if ((g_defs[i].flags & PARAM_F_KEEP) == 0U)
            write_value(&g_defs[i], g_default[i]);
    return PARAM_OK;
}
