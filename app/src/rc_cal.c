/***********************************************************************************
 * FILE ID         : rc_cal.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Receiver calibration (see rc_cal.h).  Integers only.
 ***********************************************************************************/

#include "rc_cal.h"

#include "ibus.h"

#include <stddef.h>

static const rc_cal_axis_t g_default[RC_AXIS_COUNT] =
{
    [RC_AXIS_ROLL]     = { IBUS_CH_ROLL + 1,     0, IBUS_US_MIN, IBUS_US_MID, IBUS_US_MAX },
    [RC_AXIS_PITCH]    = { IBUS_CH_PITCH + 1,    0, IBUS_US_MIN, IBUS_US_MID, IBUS_US_MAX },
    [RC_AXIS_THROTTLE] = { IBUS_CH_THROTTLE + 1, 0, IBUS_US_MIN, IBUS_US_MID, IBUS_US_MAX },
    [RC_AXIS_YAW]      = { IBUS_CH_YAW + 1,      0, IBUS_US_MIN, IBUS_US_MID, IBUS_US_MAX },
};

static rc_cal_axis_t g_cal[RC_AXIS_COUNT];
static bool     g_valid;
static bool     g_active;
static uint32_t g_active_ms;

void rc_cal_defaults(void)
{
    for (uint32_t a = 0; a < RC_AXIS_COUNT; a++)
        g_cal[a] = g_default[a];
    g_valid = true;
}

void rc_cal_get(rc_axis_t axis, rc_cal_axis_t *c)
{
    *c = g_cal[axis];
}

void rc_cal_set(rc_axis_t axis, const rc_cal_axis_t *c)
{
    g_cal[axis] = *c;
    g_valid = rc_cal_check(g_cal) == NULL;
}

static bool in_range(int32_t v, int32_t lo, int32_t hi)
{
    return v >= lo && v <= hi;
}

const char *rc_cal_check(const rc_cal_axis_t c[RC_AXIS_COUNT])
{
    uint32_t used = 0;

    for (uint32_t a = 0; a < RC_AXIS_COUNT; a++)
    {
        if (c[a].ch < 1U || c[a].ch > RC_AXIS_COUNT)
            return "a stick must be on channel 1 to 4";
        if (used & (1UL << c[a].ch))
            return "two sticks on one channel";
        used |= 1UL << c[a].ch;

        if (c[a].rev > 1U)
            return "direction must be 0 or 1";
        if (!in_range(c[a].min, RC_CAL_MIN_LO, RC_CAL_MIN_HI) ||
            !in_range(c[a].max, RC_CAL_MAX_LO, RC_CAL_MAX_HI))
            return "end points out of range";
        if (a == RC_AXIS_THROTTLE)
            continue;                       /* does not return to a centre */
        if (!in_range(c[a].mid, RC_CAL_MID_LO, RC_CAL_MID_HI) ||
            c[a].mid - c[a].min < RC_CAL_HALF_SPAN ||
            c[a].max - c[a].mid < RC_CAL_HALF_SPAN)
            return "centre out of range";
    }
    return NULL;
}

bool rc_cal_valid(void)
{
    return g_valid;
}

uint16_t rc_cal_apply(const rc_cal_axis_t *c, rc_axis_t axis, uint16_t raw)
{
    if (raw == 0U)
        return 0U;

    int32_t v = raw, out;
    if (v < c->min) v = c->min;
    if (v > c->max) v = c->max;

    if (axis == RC_AXIS_THROTTLE)
        out = 1000 + (v - c->min) * 1000 / (c->max - c->min);
    else if (v < c->mid)
        out = 1500 - (c->mid - v) * 500 / (c->mid - c->min);
    else
        out = 1500 + (v - c->mid) * 500 / (c->max - c->mid);

    return (uint16_t)(c->rev ? 3000 - out : out);
}

uint16_t rc_cal_read(rc_axis_t axis)
{
    const rc_cal_axis_t *c = g_valid ? &g_cal[axis] : &g_default[axis];

    return rc_cal_apply(c, axis, ibus_read_channel((uint8_t)(c->ch - 1U)));
}

void rc_cal_begin(uint32_t now_ms)
{
    g_active = true;
    g_active_ms = now_ms;
}

void rc_cal_end(void)
{
    g_active = false;
}

bool rc_cal_active(uint32_t now_ms)
{
    /* Signed: the caller's now_ms may be a moment older than the stamp. */
    if (g_active && (int32_t)(now_ms - g_active_ms) > (int32_t)RC_CAL_TIMEOUT_MS)
        g_active = false;
    return g_active;
}
