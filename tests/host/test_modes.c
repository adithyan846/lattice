/***********************************************************************************
 * FILE ID         : test_modes.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of control/modes.c: every input in every situation
 *
 * The big tests do not play flights.  They put the module into every internal
 * situation (more than can really happen) and give it every combination of
 * inputs.  If a rule holds for one step from everywhere, it holds always.
 * The rules here are written again from the task, not copied from modes.c.
 ***********************************************************************************/
#define _DEFAULT_SOURCE                 /* MAP_ANONYMOUS */
#include "test.h"
#include "modes.h"

#include <stdlib.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#define DT  2U

static modes_t M;
static modes_input_t I;
static modes_output_t O;

static const char *NAME[] = { "STAB", "ALT", "POS", "MISSION", "RTL", "LAND", "FAILSAFE" };

/* A failed rule would print millions of lines: count, and show the first. */
static long long n_steps;
static int shown;

static void show(const char *what, int line, const modes_t *m, const modes_input_t *i,
                 const modes_output_t *o)
{
    t_failed++;
    if (shown++ >= 10)
        return;
    printf("  FAIL line %d: %s\n    from %s why %d radio_ms %u ground_ms %u ref %d away %d"
           " -> %s why %d stop %d\n    radio %d arm %d sw %d roll %d alt %d pos %d hdg %d home %d"
           " mis %d nav_failed %d ground %d batt %d cmd %d%d%d\n",
           line, what, NAME[m->out.mode], m->out.reason, m->radio_ms, m->ground_ms,
           m->switch_ref, m->away, NAME[o->mode], o->reason, o->stop_motors,
           i->radio_ok, i->arm_switch, i->mode_switch, i->stick_roll_deg >> 16, i->altitude_ok,
           i->position_ok, i->heading_ok, i->home_ok, i->mission_ok, i->nav_failed, i->on_ground,
           i->battery, i->cmd_abort, i->cmd_land, i->cmd_rtl);
}
#define RULE(cond) do { if (!(cond)) show(#cond, __LINE__, &before, i, &o); } while (0)

/* ============================================================================
 * EVERY SITUATION x EVERY INPUT
 * ========================================================================== */
#define INPUTS      (5U << 15)              /* 5 switch positions, 15 bits */
static void make_input(uint32_t n, modes_input_t *i)
{
    memset(i, 0, sizeof(*i));
    i->now_ms = 1000;
    i->armed = true;
    i->stick_throttle = F16(0.5);
    i->radio_ok    = (n >> 0) & 1;
    i->arm_switch  = (n >> 1) & 1;
    i->altitude_ok = (n >> 2) & 1;
    i->position_ok = (n >> 3) & 1;
    i->heading_ok  = (n >> 4) & 1;
    i->home_ok     = (n >> 5) & 1;
    i->mission_ok  = (n >> 6) & 1;
    i->on_ground   = (n >> 7) & 1;
    i->nav_failed  = (n >> 8) & 1;
    i->cmd_abort   = (n >> 9) & 1;
    i->cmd_land    = (n >> 10) & 1;
    i->cmd_rtl     = (n >> 11) & 1;
    i->mode_switch = (flight_mode_t)(n >> 15);
    i->switches_ok = true;
    /* one stick at a time over its limit, or none */
    switch ((n >> 12) & 3)
    {
    case 1: i->stick_roll_deg = F16(-3.1); break;
    case 2: i->stick_pitch_deg = F16(3.1); break;
    case 3: i->stick_throttle = F16(0.61); break;
    default: break;
    }
    i->battery = (n >> 14) & 1 ? MODE_BATT_CRITICAL : MODE_BATT_OK;
}

#define STATES  (7 * 2 * 2 * 2 * 2 * 2 * 5)
static void make_state(uint32_t n, const modes_input_t *i, modes_t *m)
{
    modes_config_t cfg;
    modes_default_config(&cfg);
    modes_init(m, &cfg);
    m->started = true;
    m->last_ms = i->now_ms - DT;
    m->out.mode = (flight_mode_t)(n % 7);           n /= 7;
    m->out.reason = MODE_WHY_PILOT_SWITCH;
    m->away = n % 2;                                n /= 2;
    m->radio_ms = n % 2 ? MODES_TIME_MAX : 0;       n /= 2;
    m->ground_ms = n % 2 ? MODES_TIME_MAX : 0;      n /= 2;
    m->mode_ms = n % 2 ? MODES_TIME_MAX : 0;        n /= 2;
    m->cmd_seen = n % 2 ? 7 : 0;                    n /= 2;
    m->switch_ref = (flight_mode_t)(n % 5);
    m->switch_new = i->mode_switch;                 /* stable for long: debounce */
    m->switch_ms = MODES_TIME_MAX;                  /* has its own test          */
    m->tilt_ms = 0;
    m->throttle_ref = F16(0.5);
}

/* The needs, written again from the task. */
static bool place_ok(const modes_input_t *i)
{
    return i->altitude_ok && i->position_ok && i->heading_ok;
}
static bool rtl_ok(const modes_input_t *i)
{
    return place_ok(i) && i->home_ok && !i->on_ground;
}
static bool stays_ok(flight_mode_t mode, const modes_input_t *i)
{
    switch (mode)
    {
    case MODE_STABILISE:         return i->radio_ok;
    case MODE_ALT_HOLD:          return i->radio_ok && i->altitude_ok;
    case MODE_POS_HOLD:          return i->radio_ok && place_ok(i);
    case MODE_MISSION:           return i->radio_ok && place_ok(i) && i->home_ok && i->mission_ok;
    case MODE_RTL:               return place_ok(i) && i->home_ok;
    case MODE_LAND:              return i->altitude_ok;
    case MODE_FAILSAFE_DESCENT:  return true;
    default:                     return false;
    }
}

/* The big test runs in several processes; this is what they share. */
#define WORKERS 6
typedef struct
{
    bool      change[MODE_COUNT][MODE_COUNT];
    long long steps;
} result_t;
static result_t *results;               /* one per worker */
static bool (*seen_change)[MODE_COUNT];

static void check_step(uint32_t state, const modes_input_t *i)
{
    modes_t before, m;
    modes_output_t o;

    make_state(state, i, &before);
    flight_mode_t from = before.out.mode;
    bool stable = i->radio_ok && before.radio_ms >= MODES_RADIO_MS;
    /* Cannot happen: these end at the first tick without radio, and start only
     * with a stable one. */
    if (!stable && i->radio_ok && from <= MODE_MISSION)
        return;
    m = before;
    modes_update(&m, i, &o);
    n_steps++;

    bool centred   = i->stick_roll_deg == 0 && i->stick_pitch_deg == 0;
    bool moved     = !centred || i->stick_throttle != F16(0.5);
    bool automatic = from >= MODE_POS_HOLD;
    bool down      = from >= MODE_RTL;              /* RTL, LAND, FAILSAFE */
    bool flipped   = stable && i->mode_switch != before.switch_ref;
    bool long_ground = i->on_ground && before.ground_ms >= MODES_GROUND_MS;
    bool landed    = down && long_ground && before.mode_ms >= MODES_GROUND_MS;
    bool kill      = i->radio_ok && !i->arm_switch;
    bool fresh     = before.cmd_seen == 0;
    bool takeover  = (flipped && i->mode_switch == MODE_STABILISE) ||
                     (stable && automatic && moved);

    /* The motors: the arm switch always stops them, and nothing else does,
     * except long ground contact while coming down or without radio. */
    if (kill)                             RULE(o.stop_motors && o.reason == MODE_WHY_ARM_SWITCH);
    if (o.stop_motors)                    RULE(kill || landed || (!i->radio_ok && long_ground));
    if (landed)                           RULE(o.stop_motors);
    if (!i->radio_ok && long_ground && !down) RULE(o.stop_motors);
    RULE(o.arm == MODE_ARM_OK);                     /* armed: never "not allowed" */
    if (o.stop_motors)
    {
        RULE(o.mode == from);
        return;
    }

    /* The mode that runs has everything it needs, always. */
    RULE(stays_ok(o.mode, i));
    if (o.mode != from)
    {
        seen_change[from][o.mode] = true;
        if (o.mode == MODE_POS_HOLD && o.reason != MODE_WHY_MISSION_LOST)
            RULE(!i->on_ground && centred);
        if (o.mode == MODE_MISSION || o.mode == MODE_RTL)
            RULE(!i->on_ground);
        if (o.mode == MODE_MISSION)       RULE(centred);
        if (o.mode <= MODE_MISSION)       RULE(stable);
        if (o.mode == MODE_RTL && from >= MODE_LAND)
            RULE(flipped && i->mode_switch == MODE_RTL && o.reason == MODE_WHY_PILOT_SWITCH);
    }

    /* The pilot always gets STABILISE. */
    if (takeover)
    {
        RULE(o.mode == MODE_STABILISE);
        RULE(o.reason == MODE_WHY_PILOT_SWITCH || o.reason == MODE_WHY_PILOT_STICKS);
        return;
    }

    /* Radio lost */
    if (!i->radio_ok)
    {
        RULE(o.mode >= MODE_RTL);                   /* always on its way down */
        if (!down && !(i->cmd_abort && fresh))
            RULE(o.mode == (rtl_ok(i) ? MODE_RTL : MODE_FAILSAFE_DESCENT));
        RULE(o.warning == MODE_WARN_RADIO_LOST);
    }

    /* Abort: LAND.  While the pilot steers it waits. */
    if (i->cmd_abort && fresh && (centred || !stable) && (i->radio_ok || down))
    {
        if (from == MODE_FAILSAFE_DESCENT || !i->altitude_ok)
            RULE(o.mode == MODE_FAILSAFE_DESCENT ||
                 (flipped && from == MODE_FAILSAFE_DESCENT));
        else
            RULE(o.mode == MODE_LAND || (from == MODE_LAND && (flipped || i->nav_failed)));
    }

    /* RTL switched off: never RTL any more.  The mode asked for, else stay here,
     * else (ground contact) finish the landing. */
    if (from == MODE_RTL && before.switch_ref == MODE_RTL && flipped && stays_ok(from, i) &&
        !(i->nav_failed && !i->on_ground && before.mode_ms >= MODES_NAV_MS) &&
        !(fresh && (i->cmd_abort || i->cmd_land || i->cmd_rtl)))
    {
        bool refused = i->on_ground || (i->mode_switch == MODE_MISSION && !i->mission_ok);
        RULE(o.mode == (i->on_ground ? MODE_LAND : refused ? MODE_POS_HOLD : i->mode_switch));
        if (refused && i->battery == MODE_BATT_OK)
            RULE(o.warning == MODE_WARN_REFUSED);
    }

    /* RTL that no switch started: a refused request does not end it. */
    if (from == MODE_RTL && before.switch_ref != MODE_RTL && flipped && i->on_ground &&
        stays_ok(from, i) && !(fresh && (i->cmd_abort || i->cmd_land || i->cmd_rtl)))
        RULE(o.mode == MODE_RTL);

    bool request = flipped || (fresh && (i->cmd_abort || i->cmd_land || i->cmd_rtl));
    if (request || !i->radio_ok)
        return;

    /* Nobody asked for anything: it stays, or falls back as the task says. */
    bool failed = i->nav_failed && !i->on_ground && before.mode_ms >= MODES_NAV_MS;
    bool place = i->position_ok && i->heading_ok;
    if (stays_ok(from, i) && !failed)
        RULE(o.mode == from);
    if ((from == MODE_POS_HOLD || from == MODE_MISSION || from == MODE_RTL) &&
        !place && i->altitude_ok)                   /* GPS or compass lost */
        RULE(o.mode == (stable ? MODE_ALT_HOLD : MODE_FAILSAFE_DESCENT));
    if (from == MODE_ALT_HOLD && !i->altitude_ok)
        RULE(o.mode == (m.away ? MODE_FAILSAFE_DESCENT : MODE_STABILISE));
    if (from == MODE_LAND || from == MODE_FAILSAFE_DESCENT)
        RULE(o.mode == from || o.mode == MODE_FAILSAFE_DESCENT);
    if (failed && stays_ok(from, i))
    {
        if (from == MODE_RTL)             RULE(o.mode == MODE_LAND);
        if (from == MODE_LAND)            RULE(o.mode == MODE_FAILSAFE_DESCENT);
        if (from == MODE_POS_HOLD)        RULE(o.mode == MODE_ALT_HOLD);
        if (from == MODE_MISSION)         RULE(o.mode == MODE_RTL);
    }

    /* The same inputs again: it has settled in one step. */
    modes_input_t next = *i;
    next.now_ms += DT;
    modes_output_t o2;
    modes_update(&m, &next, &o2);
    RULE(o2.mode == o.mode);
}

static int worker(uint32_t w)
{
    seen_change = results[w].change;
    for (uint32_t n = w; n < INPUTS; n += WORKERS)
    {
        modes_input_t i;
        make_input(n, &i);
        for (uint32_t s = 0; s < STATES; s++)
            check_step(s, &i);
    }
    results[w].steps = n_steps;
    fflush(stdout);
    return t_failed ? 1 : 0;
}

/* All of them, less the ones check_step() skips: radio just back (1 of 4 of
 * radio x radio_ms) in the 4 pilot modes of 7. */
#define STEPS   ((long long)INPUTS * STATES * 6 / 7)

static void test_every_input_in_every_situation(void)
{
    pid_t pid[WORKERS];
    results = mmap(NULL, WORKERS * sizeof(result_t), PROT_READ | PROT_WRITE,
                   MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    CHECK(results != MAP_FAILED);
    if (results == MAP_FAILED)
        exit(1);
    fflush(stdout);
    for (uint32_t w = 0; w < WORKERS; w++)
    {
        pid[w] = fork();
        if (pid[w] == 0)
            _exit(worker(w));
    }
    for (uint32_t w = 0; w < WORKERS; w++)
    {
        int status = -1;                            /* a crash counts as failed */
        CHECK(pid[w] > 0 && waitpid(pid[w], &status, 0) == pid[w] && status == 0);
        n_steps += results[w].steps;
    }
    seen_change = results[0].change;
    for (uint32_t w = 1; w < WORKERS; w++)
        for (int a = 0; a < MODE_COUNT; a++)
            for (int b = 0; b < MODE_COUNT; b++)
                seen_change[a][b] |= results[w].change[a][b];
    CHECK_EQ(n_steps, STEPS);                   /* none was left out */
    printf("       %lld combinations\n", n_steps);
}

/* The complete list of changes that may ever happen (row = from). */
static void test_table_of_changes(void)
{
    static const bool may[MODE_COUNT][MODE_COUNT] =
    {   /*            STAB ALT  POS  MIS  RTL  LAND FAIL */
        /* STAB    */ { 0,  1,   1,   1,   1,   1,   1 },
        /* ALT     */ { 1,  0,   1,   1,   1,   1,   1 },
        /* POS     */ { 1,  1,   0,   1,   1,   1,   1 },
        /* MISSION */ { 1,  1,   1,   0,   1,   1,   1 },
        /* RTL     */ { 1,  1,   1,   1,   0,   1,   1 },
        /* LAND    */ { 1,  1,   1,   1,   1,   0,   1 },     /* up again: only */
        /* FAIL    */ { 1,  1,   1,   1,   1,   0,   0 },     /* by the pilot   */
    };
    for (int a = 0; a < MODE_COUNT; a++)
        for (int b = 0; b < MODE_COUNT; b++)
            if (seen_change[a][b] != may[a][b])
            {
                printf("  %s -> %s: seen %d\n", NAME[a], NAME[b], seen_change[a][b]);
                CHECK(false);
            }
    CHECK(true);
}

/* ============================================================================
 * NO DEAD END: hold any inputs for some seconds, from every mode
 * ========================================================================== */
static bool asked_for(mode_reason_t why)
{
    return why == MODE_WHY_PILOT_SWITCH || why == MODE_WHY_PILOT_STICKS || why == MODE_WHY_ABORT ||
           why == MODE_WHY_LAND_COMMAND || why == MODE_WHY_RTL_COMMAND;
}

/* *changes: the most changes in a row that nobody asked for. */
static void run(modes_t *m, modes_input_t *i, modes_output_t *o, uint32_t ms, int *changes)
{
    int in_a_row = 0;
    for (uint32_t t = 0; t < ms; t += 50)
    {
        flight_mode_t was = m->out.mode;
        i->now_ms += 50;
        modes_update(m, i, o);
        if (o->mode != was)
            in_a_row = asked_for(o->reason) ? 0 : in_a_row + 1;
        if (changes && in_a_row > *changes)
            *changes = in_a_row;
    }
}

static void test_there_is_always_a_way_out(void)
{
    int failed = t_failed;
    long long runs = 0;
    for (uint32_t k = 0; k < (5U << 12); k++)       /* sticks centred, battery ok */
        for (uint32_t s = 0; s < 7 * 2 * 2; s++)
        {
            modes_input_t in, *i = &in;
            modes_t before, m;
            modes_output_t o = {0};
            int changes = 0;
            make_input((k & 0xFFFU) | (k >> 12) << 15, i);
            make_state(s, i, &before);
            if (i->radio_ok && before.radio_ms < MODES_RADIO_MS && before.out.mode <= MODE_MISSION)
                continue;                           /* cannot happen, see check_step() */
            m = before;
            runs++;

            /* 1. it settles; at most MISSION -> RTL -> LAND -> FAILSAFE in a row */
            run(&m, i, &o, 2000, &changes);
            flight_mode_t settled = o.mode;
            RULE(changes <= 3);
            run(&m, i, &o, 1000, NULL);
            RULE(o.mode == settled);

            /* 2. without radio it is on its way down, and stops on the ground */
            modes_t alone = m;
            modes_input_t a = *i;
            if (!o.stop_motors)
            {
                a.radio_ok = false;
                run(&alone, &a, &o, 50, NULL);
                RULE(o.stop_motors || o.mode >= MODE_RTL);
                if (a.nav_failed)                   /* the worst case: no nav */
                {
                    a.on_ground = false;
                    run(&alone, &a, &o, 1000, NULL);
                    RULE(o.stop_motors || o.mode == MODE_FAILSAFE_DESCENT);
                }
                a.on_ground = true;
                run(&alone, &a, &o, 2100, NULL);
                RULE(o.stop_motors);
            }

            /* 3. with radio the pilot has it within 0.6 s, by stick or switch */
            if (m.out.stop_motors)
                continue;
            for (int by_stick = 0; by_stick < 2; by_stick++)
            {
                modes_t p = m;
                modes_input_t q = *i;
                q.radio_ok = q.arm_switch = true;
                q.on_ground = false;
                run(&p, &q, &o, 600, NULL);
                if (by_stick)
                    q.stick_roll_deg = F16(10.0);
                else
                {
                    q.mode_switch = p.switch_ref == MODE_ALT_HOLD ? MODE_POS_HOLD : MODE_ALT_HOLD;
                    run(&p, &q, &o, 200, NULL);
                    q.mode_switch = MODE_STABILISE;
                }
                run(&p, &q, &o, 50, NULL);
                RULE(o.mode == MODE_STABILISE ||
                     (by_stick && o.mode == MODE_ALT_HOLD));
                q.arm_switch = false;
                run(&p, &q, &o, 50, NULL);
                RULE(o.stop_motors);
            }
        }
    CHECK_EQ(t_failed, failed);
    CHECK(runs > 300000);
}

/* ============================================================================
 * SINGLE FLIGHTS
 * ========================================================================== */
static void step(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += DT)
    {
        I.now_ms += DT;
        modes_update(&M, &I, &O);
    }
}

/* Flying by hand, everything valid. */
static void fly_cfg(modes_config_t cfg, uint32_t now_ms)
{
    memset(&I, 0, sizeof(I));
    I.now_ms = now_ms;
    I.radio_ok = I.arm_switch = I.on_ground = I.switches_ok = true;
    I.altitude_ok = I.position_ok = I.heading_ok = I.home_ok = I.mission_ok = true;
    I.battery = MODE_BATT_OK;
    modes_init(&M, &cfg);
    step(1100);
    CHECK_EQ(O.arm, MODE_ARM_OK);
    I.armed = true;
    step(DT);
    I.stick_throttle = F16(0.5);
    I.on_ground = false;
    step(100);
    CHECK_EQ(O.mode, MODE_STABILISE);
}

static void fly(void)
{
    modes_config_t cfg;
    modes_default_config(&cfg);
    CHECK(!cfg.battery_action && !cfg.unstable_action);
    fly_cfg(cfg, 5000);
}

static void set_mode(flight_mode_t mode)
{
    I.mode_switch = mode;
    step(150);
    CHECK_EQ(O.mode, mode);
}

static void test_arming(void)
{
    modes_config_t cfg;
    modes_default_config(&cfg);
    memset(&I, 0, sizeof(I));
    modes_init(&M, &cfg);
    I.radio_ok = I.switches_ok = true;
    step(400);
    CHECK_EQ(O.arm, MODE_ARM_RADIO);
    step(200);
    CHECK_EQ(O.arm, MODE_ARM_OK);                   /* also with battery UNKNOWN */
    CHECK_EQ(O.warning, MODE_WARN_BATTERY_UNKNOWN);
    I.stick_throttle = 1;
    step(DT);
    CHECK_EQ(O.arm, MODE_ARM_THROTTLE);
    I.stick_throttle = 0;
    I.roll_deg = F16(-25.1);
    step(DT);
    CHECK_EQ(O.arm, MODE_ARM_TILT);
    I.roll_deg = 0;
    I.pitch_deg = FIX16_MIN;
    step(DT);
    CHECK_EQ(O.arm, MODE_ARM_TILT);
    I.pitch_deg = F16(25.0);
    step(DT);
    CHECK_EQ(O.arm, MODE_ARM_OK);
    I.battery = MODE_BATT_LOW;
    step(DT);
    CHECK_EQ(O.arm, MODE_ARM_OK);
    CHECK_EQ(O.warning, MODE_WARN_BATTERY_LOW);
    I.battery = MODE_BATT_CRITICAL;
    step(DT);
    CHECK_EQ(O.arm, MODE_ARM_BATTERY);
    I.battery = MODE_BATT_OK;
    I.cmd_rtl = true;
    step(DT);
    CHECK_EQ(O.arm, MODE_ARM_COMMAND);
    I.cmd_rtl = false;
    for (int sw = MODE_STABILISE; sw <= MODE_RTL; sw++)
    {
        I.mode_switch = (flight_mode_t)sw;
        step(DT);
        CHECK_EQ(O.arm, sw == MODE_STABILISE ? MODE_ARM_OK : MODE_ARM_SWITCHES);
    }
    I.mode_switch = MODE_STABILISE;
    I.switches_ok = false;
    step(DT);
    CHECK_EQ(O.arm, MODE_ARM_SWITCHES);
    I.radio_ok = false;
    step(DT);
    CHECK_EQ(O.arm, MODE_ARM_RADIO);
    CHECK(!O.stop_motors);
}

static void test_nothing_left_on_acts_after_arming(void)
{
    modes_config_t cfg;
    modes_default_config(&cfg);
    memset(&I, 0, sizeof(I));
    modes_init(&M, &cfg);
    I.radio_ok = I.arm_switch = I.altitude_ok = I.position_ok = I.heading_ok = true;
    I.home_ok = I.mission_ok = I.on_ground = I.cmd_land = true;
    I.mode_switch = MODE_MISSION;
    step(1500);
    I.armed = true;
    step(1000);
    I.on_ground = false;
    step(1000);
    CHECK_EQ(O.mode, MODE_STABILISE);
    CHECK_EQ(O.warning, MODE_WARN_SWITCH_IGNORED);
    I.mode_switch = MODE_STABILISE;
    step(10);
    set_mode(MODE_MISSION);
}

static void test_switch_passes_the_middle(void)
{
    fly();
    I.mode_switch = MODE_ALT_HOLD;
    step(60);
    I.mode_switch = MODE_POS_HOLD;
    step(90);
    CHECK_EQ(O.mode, MODE_STABILISE);               /* ALT_HOLD never started */
    step(20);
    CHECK_EQ(O.mode, MODE_POS_HOLD);
    I.mode_switch = MODE_STABILISE;
    step(DT);
    CHECK_EQ(O.mode, MODE_STABILISE);               /* this way at once */
    I.mode_switch = (flight_mode_t)99;
    step(500);
    CHECK_EQ(O.mode, MODE_STABILISE);
}

static void test_refused_does_not_start_later(void)
{
    fly();
    I.position_ok = false;
    I.mode_switch = MODE_POS_HOLD;
    step(200);
    CHECK_EQ(O.mode, MODE_STABILISE);
    CHECK_EQ(O.warning, MODE_WARN_REFUSED);
    CHECK_EQ(O.missing, MODE_NEEDS_POSITION);
    I.position_ok = true;
    step(4000);
    CHECK_EQ(O.mode, MODE_STABILISE);
    CHECK_EQ(O.warning, MODE_WARN_SWITCH_IGNORED);
}

/* RTL as a switch position: on starts it, off gives the next one down. */
static void test_rtl_on_the_switch(void)
{
    fly();
    set_mode(MODE_POS_HOLD);
    set_mode(MODE_RTL);
    CHECK_EQ(O.reason, MODE_WHY_PILOT_SWITCH);
    CHECK(!O.switch_open);
    set_mode(MODE_POS_HOLD);
    I.home_ok = false;
    I.mode_switch = MODE_RTL;
    step(50);
    CHECK(O.switch_open);
    step(150);
    CHECK_EQ(O.mode, MODE_POS_HOLD);                /* not available: stays, warns */
    CHECK_EQ(O.warning, MODE_WARN_REFUSED);
    CHECK_EQ(O.missing, MODE_NEEDS_HOME);
    CHECK(!O.switch_open);
}

static void test_requests_wait_for_the_sticks(void)
{
    fly();
    I.stick_roll_deg = F16(8.0);
    I.mode_switch = MODE_POS_HOLD;
    step(1000);
    CHECK_EQ(O.mode, MODE_STABILISE);
    CHECK_EQ(O.warning, MODE_WARN_CENTRE_STICKS);
    I.stick_roll_deg = F16(2.9);
    step(DT);
    CHECK_EQ(O.mode, MODE_POS_HOLD);

    fly();
    I.stick_pitch_deg = F16(-8.0);
    I.cmd_abort = true;
    step(1000);
    CHECK_EQ(O.mode, MODE_STABILISE);
    CHECK_EQ(O.warning, MODE_WARN_CENTRE_STICKS);
    I.stick_pitch_deg = 0;
    step(DT);
    CHECK_EQ(O.mode, MODE_LAND);
    CHECK_EQ(O.reason, MODE_WHY_ABORT);

    fly();                                          /* withdrawn in time */
    I.stick_pitch_deg = F16(-8.0);
    I.cmd_abort = true;
    step(100);
    I.cmd_abort = false;
    step(100);
    I.stick_pitch_deg = 0;
    step(100);
    CHECK_EQ(O.mode, MODE_STABILISE);
}

static void test_a_command_acts_once(void)
{
    fly();
    I.cmd_rtl = true;
    step(DT);
    CHECK_EQ(O.mode, MODE_RTL);
    I.stick_throttle = F16(0.62);                   /* the pilot wins ... */
    step(DT);
    CHECK_EQ(O.mode, MODE_STABILISE);
    step(5000);
    CHECK_EQ(O.mode, MODE_STABILISE);               /* ... although it is still on */
    I.cmd_rtl = false;
    step(DT);
    I.cmd_rtl = true;
    step(DT);
    CHECK_EQ(O.mode, MODE_RTL);
    I.cmd_abort = true;
    step(DT);
    CHECK_EQ(O.mode, MODE_LAND);
    I.cmd_rtl = false;
    step(DT);
    I.cmd_rtl = true;
    step(DT);
    CHECK_EQ(O.mode, MODE_LAND);                    /* no way up for a command */
    CHECK_EQ(O.warning, MODE_WARN_REFUSED);
}

static void test_radio_comes_back(void)
{
    fly();
    set_mode(MODE_POS_HOLD);
    I.radio_ok = false;
    step(DT);
    CHECK_EQ(O.mode, MODE_RTL);
    CHECK_EQ(O.reason, MODE_WHY_RADIO_LOST);
    I.stick_throttle = 0;                           /* moved meanwhile */
    step(3000);
    I.radio_ok = true;
    step(3000);
    CHECK_EQ(O.mode, MODE_RTL);                     /* nobody took over yet */
    CHECK_EQ(O.warning, MODE_WARN_TAKE_OVER);
    I.stick_roll_deg = F16(5.0);
    step(DT);
    CHECK_EQ(O.mode, MODE_STABILISE);

    fly();                                          /* switch turned meanwhile */
    set_mode(MODE_POS_HOLD);
    I.radio_ok = false;
    step(100);
    I.mode_switch = MODE_STABILISE;
    I.radio_ok = true;
    step(MODES_RADIO_MS - 20);
    CHECK_EQ(O.mode, MODE_RTL);
    step(40);
    CHECK_EQ(O.mode, MODE_STABILISE);

    fly();                                          /* the arm switch does not wait */
    I.radio_ok = false;
    step(100);
    I.arm_switch = false;
    step(100);
    CHECK(!O.stop_motors);                          /* no radio: means nothing */
    I.radio_ok = true;
    step(DT);
    CHECK(O.stop_motors);
}

/* Height lost in ALT_HOLD: STABILISE, but not with nobody at the sticks. */
static void test_nobody_at_the_sticks(void)
{
    fly();
    I.radio_ok = false;
    step(100);
    I.radio_ok = true;
    step(600);
    I.position_ok = false;
    step(DT);
    CHECK_EQ(O.mode, MODE_ALT_HOLD);                /* GPS lost, radio works */
    CHECK_EQ(O.reason, MODE_WHY_POSITION_LOST);
    modes_t m = M;
    I.altitude_ok = false;
    step(DT);
    CHECK_EQ(O.mode, MODE_FAILSAFE_DESCENT);
    M = m;
    I.altitude_ok = true;
    I.stick_roll_deg = F16(5.0);
    step(DT);
    I.altitude_ok = false;
    step(DT);
    CHECK_EQ(O.mode, MODE_STABILISE);

    fly();                                          /* the switch counts as well */
    I.radio_ok = false;
    step(100);
    I.radio_ok = true;
    step(600);
    set_mode(MODE_ALT_HOLD);
    I.altitude_ok = false;
    step(DT);
    CHECK_EQ(O.mode, MODE_STABILISE);
}

static void test_ground_contact(void)
{
    fly();                                          /* bumps are not a landing */
    I.cmd_land = true;
    step(3000);
    for (int k = 0; k < 20; k++)
    {
        I.on_ground = true;
        step(900);
        I.on_ground = false;
        step(DT);
    }
    CHECK(!O.stop_motors);
    I.on_ground = true;
    step(1100);
    CHECK(O.stop_motors);
    CHECK_EQ(O.reason, MODE_WHY_LANDED);
    I.on_ground = false;                            /* stays, until disarmed */
    step(100);
    CHECK(O.stop_motors);
    I.armed = false;
    step(DT);
    CHECK(!O.stop_motors);
    CHECK_EQ(O.mode, MODE_STABILISE);

    fly();                                          /* wrong on_ground, then abort */
    I.on_ground = true;
    step(5000);
    CHECK(!O.stop_motors);
    I.cmd_abort = true;
    step(900);
    CHECK_EQ(O.mode, MODE_LAND);
    CHECK(!O.stop_motors);
    step(200);
    CHECK(O.stop_motors);

    fly();                                          /* just taking off: no RTL */
    I.on_ground = true;
    step(500);
    I.radio_ok = false;
    step(DT);
    CHECK_EQ(O.mode, MODE_FAILSAFE_DESCENT);
    CHECK(!O.stop_motors);
}

static void test_nav_failed(void)
{
    fly();
    set_mode(MODE_MISSION);
    I.nav_failed = true;                            /* 50 ms after its start: too early */
    step(DT);
    CHECK_EQ(O.mode, MODE_MISSION);
    step(150);
    CHECK_EQ(O.mode, MODE_RTL);
    step(MODES_NAV_MS - 10);
    CHECK_EQ(O.mode, MODE_RTL);
    step(20);
    CHECK_EQ(O.mode, MODE_LAND);
    step(MODES_NAV_MS + 10);
    CHECK_EQ(O.mode, MODE_FAILSAFE_DESCENT);
}

static void test_battery_action(void)
{
    modes_config_t cfg = { .battery_action = true };

    fly();                                          /* off by default */
    I.battery = MODE_BATT_CRITICAL;
    step(9000);
    CHECK_EQ(O.mode, MODE_STABILISE);
    CHECK_EQ(O.warning, MODE_WARN_BATTERY_CRITICAL);

    for (int b = MODE_BATT_UNKNOWN; b <= MODE_BATT_LOW; b++)
    {
        fly_cfg(cfg, 5000);
        I.battery = (mode_battery_t)b;
        step(5000);
        CHECK_EQ(O.mode, MODE_STABILISE);
    }
    I.stick_roll_deg = F16(5.0);
    I.battery = MODE_BATT_CRITICAL;
    step(1000);
    CHECK_EQ(O.mode, MODE_STABILISE);               /* waits for the sticks */
    I.stick_roll_deg = 0;
    step(DT);
    CHECK_EQ(O.mode, MODE_RTL);
    modes_t m = M;
    I.heading_ok = false;                           /* lands, does not hover */
    step(DT);
    CHECK_EQ(O.mode, MODE_LAND);
    M = m;
    I.heading_ok = true;
    I.stick_roll_deg = F16(5.0);
    step(DT);
    I.stick_roll_deg = 0;
    step(9000);
    CHECK_EQ(O.mode, MODE_STABILISE);               /* once per flight */

    fly_cfg(cfg, 5000);
    I.position_ok = false;
    I.battery = MODE_BATT_CRITICAL;
    step(DT);
    CHECK_EQ(O.mode, MODE_LAND);
    fly_cfg(cfg, 5000);
    I.altitude_ok = false;
    I.battery = MODE_BATT_CRITICAL;
    step(5000);
    CHECK_EQ(O.mode, MODE_STABILISE);               /* the pilot is safer */
}

static void test_unstable_action(void)
{
    modes_config_t cfg = { .unstable_action = true };

    fly();                                          /* off by default */
    set_mode(MODE_POS_HOLD);
    I.roll_deg = F16(-50.0);
    step(5000);
    CHECK_EQ(O.mode, MODE_POS_HOLD);
    CHECK_EQ(O.warning, MODE_WARN_UNSTABLE);

    fly_cfg(cfg, 5000);
    I.pitch_deg = F16(50.0);                        /* never against the pilot */
    step(3000);
    CHECK_EQ(O.mode, MODE_STABILISE);
    I.pitch_deg = 0;
    set_mode(MODE_POS_HOLD);
    I.pitch_deg = F16(50.0);
    step(400);
    I.pitch_deg = F16(44.0);
    step(DT);
    I.pitch_deg = F16(50.0);
    step(400);
    CHECK_EQ(O.mode, MODE_POS_HOLD);                /* a short swing is no reason */
    step(200);
    CHECK_EQ(O.mode, MODE_ALT_HOLD);
    CHECK_EQ(O.reason, MODE_WHY_UNSTABLE);
    I.pitch_deg = 0;
    I.radio_ok = false;
    step(DT);
    CHECK_EQ(O.mode, MODE_RTL);
    I.pitch_deg = F16(-50.0);
    step(600);
    CHECK_EQ(O.mode, MODE_FAILSAFE_DESCENT);
    CHECK(!O.stop_motors);
}

/* ============================================================================
 * NO FAST SWITCHING
 * ========================================================================== */
static uint32_t rnd_state = 12345;
static uint32_t rnd(uint32_t n)
{
    rnd_state = rnd_state * 1664525U + 1013904223U;
    return (rnd_state >> 8) % n;
}

/* Sensors and radio flicker at random, the pilot does nothing.  Returns the
 * largest number of changes within any second. */
static int flicker(uint32_t seconds, uint32_t period_ms, bool radio_too)
{
    uint32_t when[4] = {0};
    int worst = 0, n = 0;
    for (uint32_t t = 0; t < seconds * 1000U; t += DT)
    {
        if (t % period_ms == 0)
        {
            I.altitude_ok = rnd(10) != 0;
            I.position_ok = rnd(2);
            I.heading_ok = rnd(4) != 0;
            I.nav_failed = rnd(8) == 0;
            I.mission_ok = rnd(2);
            if (radio_too)
                I.radio_ok = rnd(4) != 0;
        }
        flight_mode_t was = O.mode;
        step(DT);
        if (O.mode == was)
            continue;
        when[n++ % 4] = I.now_ms;
        int in_a_second = 0;
        for (int k = 0; k < 4; k++)
            in_a_second += when[k] != 0 && I.now_ms - when[k] < 1000U;
        worst = in_a_second > worst ? in_a_second : worst;
    }
    return worst;
}

static void test_no_fast_switching(void)
{
    static const uint32_t PERIOD[] = { 2, 10, 50, 300, 700, 2000 };
    int worst = 0, worst_total = 0;
    for (int k = 0; k < 6; k++)
        for (int mode = 0; mode <= MODE_MISSION; mode++)
            for (int seed = 0; seed < 20; seed++)
            {
                fly();
                set_mode((flight_mode_t)mode);
                /* sensors only: it can only fall, MISSION -> POS -> ALT -> STAB */
                int total = 0;
                for (int s = 0; s < 10; s++)
                {
                    flight_mode_t was = O.mode;
                    (void)flicker(1, PERIOD[k], false);
                    total += O.mode != was;
                    CHECK(O.mode <= was || O.mode >= MODE_RTL);
                }
                worst_total = total > worst_total ? total : worst_total;
                int c = flicker(10, PERIOD[k], true);
                worst = c > worst ? c : worst;
            }
    CHECK(worst_total <= 3);
    CHECK(worst <= 3);
    printf("       at most %d changes in one second\n", worst);
}

static void test_clock(void)
{
    modes_config_t cfg;
    modes_default_config(&cfg);
    fly_cfg(cfg, 0xFFFFFFFFU - 1150U);              /* wraps while flying */
    set_mode(MODE_POS_HOLD);
    step(2000);
    CHECK_EQ(O.mode, MODE_POS_HOLD);
    I.cmd_land = true;
    step(2000);
    I.on_ground = true;
    I.now_ms += 60000;                              /* a stall is no ground time */
    step(DT);
    CHECK(!O.stop_motors);
    step(1100);
    CHECK(O.stop_motors);
}

int main(void)
{
    RUN(test_every_input_in_every_situation);
    RUN(test_table_of_changes);
    RUN(test_there_is_always_a_way_out);
    RUN(test_arming);
    RUN(test_nothing_left_on_acts_after_arming);
    RUN(test_switch_passes_the_middle);
    RUN(test_refused_does_not_start_later);
    RUN(test_rtl_on_the_switch);
    RUN(test_requests_wait_for_the_sticks);
    RUN(test_a_command_acts_once);
    RUN(test_radio_comes_back);
    RUN(test_nobody_at_the_sticks);
    RUN(test_ground_contact);
    RUN(test_nav_failed);
    RUN(test_battery_action);
    RUN(test_unstable_action);
    RUN(test_no_fast_switching);
    RUN(test_clock);
    TEST_MAIN_END();
}
