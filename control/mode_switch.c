#include "mode_switch.h"

#define LOW         0
#define MIDDLE      1
#define HIGH        2
#define NOWHERE     (-1)

#define MOVED_MODE      1U                  /* a higher bit is a higher switch */
#define MOVED_MISSION   2U
#define MOVED_RTL       4U

#define FIRST_SWITCH_CHANNEL    5U          /* 1 to 4 are the sticks           */
#define MIRROR_US               3000U       /* 1000 <-> 2000                   */
#define DT_MAX_MS               50U         /* a stall must not end a wait     */
#define TIME_MAX_MS             10000U

/* ============================================================================
 * SETTINGS
 * ========================================================================== */
void mode_switch_default_config(mode_switch_config_t *cfg, uint8_t radio_channels)
{
    *cfg = (mode_switch_config_t){
        .arm     = { .channel = 5, .low_max_us = 1500, .high_min_us = 1501 },  /* as today */
        .mode    = { .channel = 6, .low_max_us = 1300, .high_min_us = 1700 },
        .mission = { .channel = 7, .low_max_us = 1300, .high_min_us = 1700 },
        .rtl     = { .channel = 8, .low_max_us = 1300, .high_min_us = 1700 },
        .mode_has_middle = true,
        .middle_min_us = 1400,
        .middle_max_us = 1600,
        .min_us = 900,
        .max_us = 2100,
        .motor_test_channel = 6,
    };
    if (radio_channels < 8U)
        cfg->mission.channel = cfg->rtl.channel = 0;
}

static bool switch_cfg_ok(const mode_switch_config_t *c, const mode_switch_cfg_t *sw)
{
    if (sw->channel < FIRST_SWITCH_CHANNEL || sw->channel > MODE_SWITCH_CHANNELS ||
        sw->low_max_us < c->min_us || sw->low_max_us >= sw->high_min_us ||
        sw->high_min_us > c->max_us)
        return false;
    /* The motor test spins above 1500: this switch must rest below that. */
    return sw->channel != c->motor_test_channel ||
           (!sw->reversed && sw->low_max_us <= MODE_SWITCH_MOTOR_TEST_US);
}

static bool config_ok(const mode_switch_config_t *c)
{
    const mode_switch_cfg_t *sw[4] = { &c->arm, &c->mode, &c->mission, &c->rtl };

    /* min and max are the same distance from 1500: reversing cannot leave them */
    if (c->min_us >= c->max_us || c->min_us + c->max_us != MIRROR_US)
        return false;
    for (int i = 0; i < 4; i++)
    {
        bool optional = i >= 2;
        if (optional && sw[i]->channel == 0U)
            continue;
        if (!switch_cfg_ok(c, sw[i]))
            return false;
        for (int k = 0; k < i; k++)
            if (sw[k]->channel == sw[i]->channel)
                return false;
    }
    if (c->arm.channel == c->motor_test_channel)
        return false;                       /* arming must never spin a test */
    return !c->mode_has_middle ||
           (c->middle_min_us > c->mode.low_max_us && c->middle_min_us <= c->middle_max_us &&
            c->middle_max_us < c->mode.high_min_us);
}

/* ============================================================================
 * ONE SWITCH
 * ========================================================================== */
static int8_t read_position(const mode_switch_config_t *c, const mode_switch_cfg_t *sw,
                            bool has_middle, const uint16_t *us)
{
    if (sw->channel == 0U)
        return LOW;                         /* does not exist: always off */
    uint32_t v = us[sw->channel - 1U];
    if (v < c->min_us || v > c->max_us)
        return NOWHERE;
    if (sw->reversed)
        v = MIRROR_US - v;
    if (v <= sw->low_max_us)
        return LOW;
    if (v >= sw->high_min_us)
        return HIGH;
    return has_middle && v >= c->middle_min_us && v <= c->middle_max_us ? MIDDLE : NOWHERE;
}

static bool steady(const mode_switch_pos_t *p, int8_t where)
{
    return p->now == where && p->ms >= MODE_SWITCH_MS;
}

/* true: a new position is accepted now. */
static bool follow(mode_switch_pos_t *p, int8_t now, uint32_t dt)
{
    if (now != p->now)
    {
        p->now = now;
        p->ms = 0;
    }
    else if (p->ms < TIME_MAX_MS)
        p->ms += dt;
    if (now == NOWHERE || now == p->pos || p->ms < MODE_SWITCH_MS)
        return false;
    p->pos = now;
    return true;
}

/* ============================================================================
 * WHICH MODE
 * ========================================================================== */

/* arm is above all this: modes.c handles it first. */
static flight_mode_t by_priority(const mode_switch_t *s, bool mission, bool rtl)
{
    if (rtl)
        return MODE_RTL;
    if (mission)
        return MODE_MISSION;
    return s->mode.pos == LOW    ? MODE_STABILISE :
           s->mode.pos == MIDDLE ? MODE_ALT_HOLD  : MODE_POS_HOLD;
}

/* A switch that has lost its mode is used up. */
static void use_up(mode_switch_t *s, const modes_output_t *modes)
{
    bool fell = modes->mode != s->last_mode && modes->mode != s->request;
    bool refused = !modes->switch_open && modes->mode != s->request;

    s->last_mode = modes->mode;
    /* One that still waits (for centred sticks) has lost nothing. */
    if (s->mission.pos == HIGH &&
        (s->request == MODE_MISSION ? refused || (fell && !modes->switch_open) : fell))
        s->mission_ready = false;
    if (s->request == MODE_RTL && refused)
        s->rtl_ready = false;
}

static void choose(mode_switch_t *s, const modes_output_t *modes)
{
    /* RTL that already flies stays above the others, whoever started it. */
    bool rtl = s->rtl.pos == HIGH && (s->rtl_ready || modes->mode == MODE_RTL);
    flight_mode_t was = s->request;

    s->request = by_priority(s, s->mission.pos == HIGH && s->mission_ready, rtl);
    /* A lower switch that moved gets its turn if the higher one is refused. */
    if (s->request < MODE_MISSION || (s->request == was && !modes->switch_open))
        s->moved = 0;                       /* decided */
    else
        s->moved &= s->request == MODE_RTL ? MOVED_MODE | MOVED_MISSION : MOVED_MODE;
}

/* ============================================================================
 * PUBLIC
 * ========================================================================== */
bool mode_switch_init(mode_switch_t *s, const mode_switch_config_t *cfg)
{
    *s = (mode_switch_t){0};
    s->cfg = *cfg;
    s->cfg_ok = config_ok(cfg);
    s->arm.now = s->mode.now = s->mission.now = s->rtl.now = NOWHERE;
    return s->cfg_ok;
}

static void read_switches(mode_switch_t *s, const uint16_t *us, uint32_t dt, flight_mode_t flies)
{
    const mode_switch_config_t *c = &s->cfg;
    int8_t arm = read_position(c, &c->arm, false, us);

    (void)follow(&s->arm, arm, dt);
    if (arm == LOW)
        s->arm.pos = LOW;                   /* off: at once */
    if (follow(&s->mode, read_position(c, &c->mode, c->mode_has_middle, us), dt))
        s->moved |= MOVED_MODE;
    if (follow(&s->mission, read_position(c, &c->mission, false, us), dt))
        s->moved |= MOVED_MISSION;
    if (follow(&s->rtl, read_position(c, &c->rtl, false, us), dt))
    {
        s->moved |= MOVED_RTL;
        /* RTL off never brings a mission back.  One that RTL did not interrupt
         * (RTL was refused) goes on. */
        if (s->rtl.pos == LOW && flies != MODE_MISSION)
            s->mission_ready = false;
    }
}

static mode_switch_warning_t check_warning(const mode_switch_t *s, const modes_output_t *modes)
{
    if (steady(&s->arm, NOWHERE) || steady(&s->mode, NOWHERE) ||
        steady(&s->mission, NOWHERE) || steady(&s->rtl, NOWHERE))
        return MODE_SWITCH_BAD_VALUE;
    if ((s->mission.pos == HIGH && !s->mission_ready) ||
        (s->rtl.pos == HIGH && !s->rtl_ready && modes->mode != MODE_RTL))
        return MODE_SWITCH_LEFT_ON;
    return MODE_SWITCH_OK;
}

void mode_switch_update(mode_switch_t *s, const uint16_t *us, uint32_t now_ms, bool radio_ok,
                        bool armed, const modes_output_t *modes, mode_switch_output_t *out)
{
    uint32_t dt = s->started ? now_ms - s->last_ms : 0U;
    if (dt > DT_MAX_MS) dt = DT_MAX_MS;
    s->last_ms = now_ms;
    s->started = true;

    *out = (mode_switch_output_t){ .mode_switch = MODE_STABILISE, .warning = MODE_SWITCH_BAD_CONFIG };
    if (!s->cfg_ok)
        return;                             /* arm_switch and switches_ok: false */

    if (armed)
        use_up(s, modes);
    s->last_mode = modes->mode;

    if (radio_ok)
    {
        read_switches(s, us, dt, modes->mode);
        if (steady(&s->mission, LOW)) s->mission_ready = true;
        if (steady(&s->rtl, LOW))     s->rtl_ready = true;
    }
    else
    {
        /* The values mean nothing now.  A switch found on afterwards, moved or
         * not, is not a new request. */
        s->arm.now = s->mode.now = s->mission.now = s->rtl.now = NOWHERE;
        s->arm.ms = s->mode.ms = s->mission.ms = s->rtl.ms = 0;
        s->mission_ready = s->rtl_ready = false;
        s->moved = 0;
    }

    if (!armed)
    {
        /* Show what is set: it blocks arming.  Nothing left on acts later. */
        s->request = by_priority(s, s->mission.pos == HIGH, s->rtl.pos == HIGH);
        if (s->mission.pos == HIGH) s->mission_ready = false;
        if (s->rtl.pos == HIGH)     s->rtl_ready = false;
        s->moved = 0;
    }
    else if (s->moved != 0)
        choose(s, modes);

    out->arm_switch = s->arm.pos == HIGH;
    out->mode_switch = s->request;
    out->switches_ok = steady(&s->mode, LOW) && steady(&s->mission, LOW) && steady(&s->rtl, LOW);
    out->warning = check_warning(s, modes);
}
