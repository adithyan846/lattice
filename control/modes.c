#include "modes.h"

#define STICK_DEG       F16(3.0)            /* the same limits as in nav.c     */
#define STICK_THR       F16(0.10)
#define ARM_TILT_DEG    F16(25.0)           /* as in the orchestrator          */
#define UNSTABLE_DEG    F16(45.0)           /* a full stick asks for 30        */
#define DT_MAX_MS       50U                 /* a stall must not end a wait     */

#define CMD_ABORT       1U
#define CMD_LAND        2U
#define CMD_RTL         4U

/* What must be valid to START a mode.  RTL, LAND and FAILSAFE_DESCENT work
 * without radio.  LAND may start on the ground: an abort must work there. */
#define NEEDS_PLACE     (MODE_NEEDS_ALTITUDE | MODE_NEEDS_POSITION | MODE_NEEDS_HEADING)
static const uint8_t NEEDS[MODE_COUNT] =
{
    [MODE_STABILISE]        = MODE_NEEDS_RADIO,
    [MODE_ALT_HOLD]         = MODE_NEEDS_RADIO | MODE_NEEDS_ALTITUDE | MODE_NEEDS_FLYING,
    [MODE_POS_HOLD]         = MODE_NEEDS_RADIO | NEEDS_PLACE | MODE_NEEDS_FLYING |
                              MODE_NEEDS_CENTRED,
    [MODE_MISSION]          = MODE_NEEDS_RADIO | NEEDS_PLACE | MODE_NEEDS_FLYING |
                              MODE_NEEDS_CENTRED | MODE_NEEDS_HOME | MODE_NEEDS_MISSION,
    [MODE_RTL]              = NEEDS_PLACE | MODE_NEEDS_FLYING | MODE_NEEDS_CENTRED |
                              MODE_NEEDS_HOME,
    [MODE_LAND]             = MODE_NEEDS_ALTITUDE | MODE_NEEDS_CENTRED,
    [MODE_FAILSAFE_DESCENT] = 0,
};

/* What must STAY valid.  The radio and the sticks have their own rules. */
#define KEEPS           (NEEDS_PLACE | MODE_NEEDS_HOME | MODE_NEEDS_MISSION)

/* ============================================================================
 * SMALL HELPERS
 * ========================================================================== */
static bool beyond(fix16_t v, fix16_t limit)
{
    return v > limit || v < -limit;
}

static void count_ms(uint32_t *t, uint32_t dt, bool runs)
{
    *t = !runs ? 0 : *t + dt > MODES_TIME_MAX ? MODES_TIME_MAX : *t + dt;
}

static bool radio_stable(const modes_t *m, const modes_input_t *in)
{
    return in->radio_ok && m->radio_ms >= MODES_RADIO_MS;
}

static bool coming_down(flight_mode_t mode)     /* or will, by itself */
{
    return mode == MODE_RTL || mode == MODE_LAND || mode == MODE_FAILSAFE_DESCENT;
}

static bool nav_flies(flight_mode_t mode)
{
    return mode == MODE_POS_HOLD || mode == MODE_MISSION || mode == MODE_RTL;
}

static fix16_t throttle_stick(const modes_input_t *in)
{
    return in->stick_throttle < 0 ? 0 :
           in->stick_throttle > FIX16_ONE ? FIX16_ONE : in->stick_throttle;
}

static bool centred(const modes_input_t *in)
{
    return !beyond(in->stick_roll_deg, STICK_DEG) && !beyond(in->stick_pitch_deg, STICK_DEG);
}

static uint8_t available(const modes_t *m, const modes_input_t *in)
{
    bool stable = radio_stable(m, in);
    return (uint8_t)((stable                    ? MODE_NEEDS_RADIO    : 0U) |
                     (in->altitude_ok           ? MODE_NEEDS_ALTITUDE : 0U) |
                     (in->position_ok           ? MODE_NEEDS_POSITION : 0U) |
                     (in->heading_ok            ? MODE_NEEDS_HEADING  : 0U) |
                     (in->home_ok               ? MODE_NEEDS_HOME     : 0U) |
                     (in->mission_ok            ? MODE_NEEDS_MISSION  : 0U) |
                     (!in->on_ground            ? MODE_NEEDS_FLYING   : 0U) |
                     (!stable || centred(in)    ? MODE_NEEDS_CENTRED  : 0U));
}

static uint8_t commands(const modes_input_t *in)
{
    return (uint8_t)((in->cmd_abort ? CMD_ABORT : 0U) | (in->cmd_land ? CMD_LAND : 0U) |
                     (in->cmd_rtl ? CMD_RTL : 0U));
}

/* ============================================================================
 * CHANGES
 * ========================================================================== */
static void start(modes_t *m, const modes_input_t *in, flight_mode_t mode, mode_reason_t why)
{
    m->out.mode = mode;
    m->out.reason = why;
    m->mode_ms = 0;
    m->throttle_ref = throttle_stick(in);
    m->cmd_waits = 0;                       /* older requests are over */
    m->switch_waits = false;
}

static void stop(modes_t *m, mode_reason_t why)
{
    m->out.stop_motors = true;
    m->out.reason = why;
}

static void refuse(modes_t *m, uint8_t missing)
{
    m->out.missing = missing;
    m->refused_ms = 0;
}

/* The best mode without position. */
static void fall_back(modes_t *m, const modes_input_t *in, mode_reason_t why)
{
    flight_mode_t to = MODE_FAILSAFE_DESCENT;

    if (m->out.mode == MODE_LAND)
        ;                                   /* goes down already: keep going down */
    else if (radio_stable(m, in) && in->altitude_ok)
        to = MODE_ALT_HOLD;
    else if (radio_stable(m, in) && !m->away)
        to = MODE_STABILISE;                /* only if somebody holds the sticks */
    start(m, in, to, why);
}

/* ============================================================================
 * RULES, in this order.  true = it has decided, the rest waits for next tick.
 * ========================================================================== */
static bool rule_stop(modes_t *m, const modes_input_t *in)
{
    if (in->radio_ok && !in->arm_switch)
        stop(m, MODE_WHY_ARM_SWITCH);
    /* mode_ms too: an abort on a wrong on_ground gets 1 s to prove it flies */
    else if (coming_down(m->out.mode) && m->ground_ms >= MODES_GROUND_MS &&
             m->mode_ms >= MODES_GROUND_MS)
        stop(m, MODE_WHY_LANDED);
    return m->out.stop_motors;
}

static bool rule_radio(modes_t *m, const modes_input_t *in, uint8_t have)
{
    if (in->radio_ok)
        return false;
    m->away = true;
    if (coming_down(m->out.mode))
        return false;                       /* goes on */
    if (m->ground_ms >= MODES_GROUND_MS)
        stop(m, MODE_WHY_RADIO_LOST);
    else
        start(m, in, (NEEDS[MODE_RTL] & ~have) == 0 ? MODE_RTL : MODE_FAILSAFE_DESCENT,
              MODE_WHY_RADIO_LOST);
    return true;
}

/* Notices a flip of the switch.  To STABILISE at once, the rest after 0.1 s. */
static void watch_switch(modes_t *m, const modes_input_t *in)
{
    if (in->mode_switch != m->switch_ref)
        m->switch_waits = false;
    if ((uint32_t)in->mode_switch > MODE_RTL || in->mode_switch == m->switch_ref ||
        (in->mode_switch != MODE_STABILISE && m->switch_ms < MODES_SWITCH_MS))
        return;
    m->rtl_off = m->switch_ref == MODE_RTL;
    m->switch_ref = in->mode_switch;
    m->switch_waits = true;
    m->away = false;
}

static bool rule_takeover(modes_t *m, const modes_input_t *in)
{
    if (!radio_stable(m, in))
    {
        m->throttle_ref = throttle_stick(in);
        return false;
    }
    watch_switch(m, in);
    if (m->switch_waits && m->switch_ref == MODE_STABILISE)
    {
        start(m, in, MODE_STABILISE, MODE_WHY_PILOT_SWITCH);
        return true;
    }
    if (centred(in) && !beyond(fix16_sub(throttle_stick(in), m->throttle_ref), STICK_THR))
        return false;
    m->away = false;
    if (m->out.mode == MODE_STABILISE || m->out.mode == MODE_ALT_HOLD)
        return false;                       /* sticks are normal here */
    bool waits = m->switch_waits;           /* it was flipped as well: goes on */
    start(m, in, MODE_STABILISE, MODE_WHY_PILOT_STICKS);
    m->switch_waits = waits;
    return true;
}

static bool rule_commands(modes_t *m, const modes_input_t *in, uint8_t have)
{
    uint8_t held = commands(in);
    m->cmd_waits = (uint8_t)((m->cmd_waits | (held & ~m->cmd_seen)) & held);
    m->cmd_seen = held;

    if (m->cmd_waits == 0)
        return false;
    if (!(have & MODE_NEEDS_CENTRED))
        return false;                       /* the pilot steers: it waits */

    uint8_t cmd = m->cmd_waits;
    m->cmd_waits = 0;
    bool landing = m->out.mode == MODE_LAND || m->out.mode == MODE_FAILSAFE_DESCENT;

    if (cmd & CMD_ABORT)
    {
        if (landing)
            return false;
        start(m, in, in->altitude_ok ? MODE_LAND : MODE_FAILSAFE_DESCENT, MODE_WHY_ABORT);
        return true;
    }

    bool land = (cmd & CMD_LAND) != 0;
    flight_mode_t to = land ? MODE_LAND : MODE_RTL;
    if (m->out.mode == to || (land && landing))
        return false;
    uint8_t missing = NEEDS[to] & (uint8_t)~have;
    if (missing != 0 || landing)            /* only the pilot ends a landing */
    {
        refuse(m, missing);
        return false;
    }
    start(m, in, to, land ? MODE_WHY_LAND_COMMAND : MODE_WHY_RTL_COMMAND);
    return true;
}

static bool rule_lost(modes_t *m, const modes_input_t *in, uint8_t have)
{
    uint8_t lost = NEEDS[m->out.mode] & KEEPS & (uint8_t)~have;

    if (lost == 0)
        return false;
    if (lost == MODE_NEEDS_MISSION)
        start(m, in, MODE_POS_HOLD, MODE_WHY_MISSION_LOST);
    else if (!(lost & MODE_NEEDS_ALTITUDE) && m->out.mode == MODE_RTL &&
             m->out.reason == MODE_WHY_BATTERY)
        start(m, in, MODE_LAND, MODE_WHY_BATTERY);  /* no energy to wait */
    else
        fall_back(m, in, lost & MODE_NEEDS_ALTITUDE ? MODE_WHY_ALTITUDE_LOST :
                         lost & MODE_NEEDS_POSITION ? MODE_WHY_POSITION_LOST :
                         lost & MODE_NEEDS_HEADING  ? MODE_WHY_HEADING_LOST :
                                                      MODE_WHY_HOME_LOST);
    return true;
}

static bool rule_nav(modes_t *m, const modes_input_t *in, uint8_t have)
{
    flight_mode_t mode = m->out.mode;

    if (!in->nav_failed || in->on_ground || m->mode_ms < MODES_NAV_MS ||
        !(nav_flies(mode) || mode == MODE_LAND))
        return false;
    if (mode == MODE_MISSION && (NEEDS[MODE_RTL] & ~have) == 0)
        start(m, in, MODE_RTL, MODE_WHY_NAV_FAILED);
    else if (mode == MODE_RTL)
        start(m, in, MODE_LAND, MODE_WHY_NAV_FAILED);
    else
        fall_back(m, in, MODE_WHY_NAV_FAILED);
    return true;
}

static bool rule_switch(modes_t *m, const modes_input_t *in, uint8_t have)
{
    if (!m->switch_waits || !radio_stable(m, in))
        return false;
    if (m->out.mode == m->switch_ref)
    {
        m->switch_waits = false;
        return false;
    }
    uint8_t missing = NEEDS[m->switch_ref] & (uint8_t)~have;
    if (missing == MODE_NEEDS_CENTRED)
        return false;                       /* waits for the sticks */
    if (missing != 0)
    {
        m->switch_waits = false;
        refuse(m, missing);
        if (!m->rtl_off || m->out.mode != MODE_RTL)
            return false;
        /* RTL was switched off: it must not go on.  It had position and height
         * until now, so it can stay here, or finish the landing if it touches
         * the ground. */
        start(m, in, (NEEDS[MODE_POS_HOLD] & ~have) == 0 ? MODE_POS_HOLD : MODE_LAND,
              MODE_WHY_PILOT_SWITCH);
        return true;
    }
    start(m, in, m->switch_ref, MODE_WHY_PILOT_SWITCH);
    return true;
}

/* Both rules are off by default. */
static bool rule_optional(modes_t *m, const modes_input_t *in, uint8_t have)
{
    if (m->cfg.unstable_action && m->tilt_ms >= MODES_TILT_MS &&
        (nav_flies(m->out.mode) || m->out.mode == MODE_LAND))
    {
        fall_back(m, in, MODE_WHY_UNSTABLE);
        return true;
    }
    if (m->cfg.battery_action && in->battery == MODE_BATT_CRITICAL && !m->battery_done &&
        !coming_down(m->out.mode) && !in->on_ground)
    {
        bool rtl = (NEEDS[MODE_RTL] & ~have) == 0;
        if (!rtl && (NEEDS[MODE_LAND] & ~have) != 0)
            return false;                   /* pilot steers, or no altitude */
        start(m, in, rtl ? MODE_RTL : MODE_LAND, MODE_WHY_BATTERY);
        m->battery_done = true;             /* once per flight */
        return true;
    }
    return false;
}

/* ============================================================================
 * OUTPUTS
 * ========================================================================== */
static mode_arm_t check_arming(const modes_t *m, const modes_input_t *in)
{
    if (in->armed)                          return MODE_ARM_OK;
    if (!radio_stable(m, in))               return MODE_ARM_RADIO;
    if (in->stick_throttle > 0)             return MODE_ARM_THROTTLE;
    if (beyond(in->roll_deg, ARM_TILT_DEG) || beyond(in->pitch_deg, ARM_TILT_DEG))
                                            return MODE_ARM_TILT;
    if (in->battery == MODE_BATT_CRITICAL)  return MODE_ARM_BATTERY;
    if (commands(in) != 0)                  return MODE_ARM_COMMAND;
    if (!in->switches_ok || in->mode_switch != MODE_STABILISE)
                                            return MODE_ARM_SWITCHES;
    return MODE_ARM_OK;
}

static mode_warning_t check_warning(const modes_t *m, const modes_input_t *in)
{
    flight_mode_t mode = m->out.mode;

    if (!in->radio_ok)                      return MODE_WARN_RADIO_LOST;
    if (m->tilt_ms >= MODES_TILT_MS)        return MODE_WARN_UNSTABLE;
    if (in->battery == MODE_BATT_CRITICAL)  return MODE_WARN_BATTERY_CRITICAL;
    if (m->refused_ms < MODES_REFUSED_MS)   return MODE_WARN_REFUSED;
    if (m->cmd_waits != 0 || m->switch_waits) return MODE_WARN_CENTRE_STICKS;
    if (m->away)                            return MODE_WARN_TAKE_OVER;
    if (in->armed && (mode == MODE_LAND || mode == MODE_FAILSAFE_DESCENT) &&
        !(mode == MODE_LAND && in->position_ok && in->heading_ok))
                                            return MODE_WARN_DRIFTING;
    if (in->battery == MODE_BATT_LOW)       return MODE_WARN_BATTERY_LOW;
    if (!coming_down(mode) && in->mode_switch != mode)
                                            return MODE_WARN_SWITCH_IGNORED;
    if (in->battery != MODE_BATT_OK)        return MODE_WARN_BATTERY_UNKNOWN;
    return MODE_WARN_NONE;
}

/* ============================================================================
 * EVERY TICK
 * ========================================================================== */
void modes_default_config(modes_config_t *cfg)
{
    cfg->battery_action = false;
    cfg->unstable_action = false;
}

void modes_init(modes_t *m, const modes_config_t *cfg)
{
    *m = (modes_t){0};
    m->cfg = *cfg;
    m->out.arm = MODE_ARM_RADIO;
    m->refused_ms = MODES_TIME_MAX;
}

/* What is set now does not count as a request later: a switch or a command
 * left on from before arming needs a new flip. */
static void on_the_ground(modes_t *m, const modes_input_t *in)
{
    m->out.stop_motors = false;
    m->out.missing = 0;
    start(m, in, MODE_STABILISE, MODE_WHY_DISARMED);
    m->switch_ref = m->switch_new = in->mode_switch;
    m->cmd_seen = commands(in);
    m->away = m->battery_done = false;
    m->refused_ms = MODES_TIME_MAX;
}

static void count_time(modes_t *m, const modes_input_t *in)
{
    uint32_t dt = in->now_ms - m->last_ms;
    if (!m->started) dt = 0;
    if (dt > DT_MAX_MS) dt = DT_MAX_MS;
    m->last_ms = in->now_ms;

    count_ms(&m->radio_ms, dt, in->radio_ok);
    count_ms(&m->ground_ms, dt, in->on_ground);
    count_ms(&m->tilt_ms, dt, in->armed && (beyond(in->roll_deg, UNSTABLE_DEG) ||
                                            beyond(in->pitch_deg, UNSTABLE_DEG)));
    count_ms(&m->mode_ms, dt, true);
    count_ms(&m->refused_ms, dt, true);
    count_ms(&m->switch_ms, dt, in->mode_switch == m->switch_new);
    m->switch_new = in->mode_switch;
}

void modes_update(modes_t *m, const modes_input_t *in, modes_output_t *out)
{
    count_time(m, in);
    if (!in->armed || !m->started)
        on_the_ground(m, in);
    m->started = true;

    if (in->armed && !m->out.stop_motors)
    {
        uint8_t have = available(m, in);
        (void)(rule_stop(m, in) ||
               rule_radio(m, in, have) ||
               rule_takeover(m, in) ||
               rule_commands(m, in, have) ||
               rule_lost(m, in, have) ||
               rule_nav(m, in, have) ||
               rule_switch(m, in, have) ||
               rule_optional(m, in, have));
    }

    m->out.switch_open = m->switch_waits || (in->mode_switch != m->switch_ref &&
                                             (uint32_t)in->mode_switch <= MODE_RTL);
    m->out.arm = check_arming(m, in);
    m->out.warning = check_warning(m, in);
    *out = m->out;
}
