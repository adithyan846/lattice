/***********************************************************************************
 * FILE ID         : test_mode_switch.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of control/mode_switch.c together with control/modes.c
 *
 * Channel values go in, the flight mode comes out: both real modules run, wired
 * as in notes/agents/NOTE_modes.md.  The expected results are written again
 * from the task, not copied from the module.
 ***********************************************************************************/
#include "test.h"
#include "mode_switch.h"

#define DT  2U

static mode_switch_t S;
static mode_switch_output_t SO;
static modes_t M;
static modes_input_t I;
static modes_output_t O;
static uint16_t us[MODE_SWITCH_CHANNELS];

/* One position of all switches: CH6 0..2, CH7, CH8. */
typedef struct { int mode, mission, rtl; } pos_t;
#define POSITIONS   12
static pos_t position(int n)
{
    return (pos_t){ n % 3, n / 3 % 2, n / 6 };
}

static void set(pos_t p)
{
    static const uint16_t VALUE[3] = { 1000, 1500, 2000 };
    us[5] = VALUE[p.mode];
    us[6] = p.mission ? 2000 : 1000;
    us[7] = p.rtl ? 2000 : 1000;
}

static void step(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += DT)
    {
        I.now_ms += DT;
        mode_switch_update(&S, us, I.now_ms, I.radio_ok, I.armed, &O, &SO);
        I.arm_switch = SO.arm_switch;
        I.mode_switch = SO.mode_switch;
        I.switches_ok = SO.switches_ok;
        modes_update(&M, &I, &O);
    }
}

static void power_on(const mode_switch_config_t *cfg)
{
    modes_config_t mc;
    modes_default_config(&mc);
    modes_init(&M, &mc);
    memset(&O, 0, sizeof(O));
    memset(&I, 0, sizeof(I));
    I.now_ms = 0xFFFFFFFFU - 1700U;                 /* the clock wraps in flight */
    I.radio_ok = I.on_ground = true;
    I.altitude_ok = I.position_ok = I.heading_ok = I.home_ok = I.mission_ok = true;
    I.battery = MODE_BATT_OK;
    for (int k = 0; k < (int)MODE_SWITCH_CHANNELS; k++)
        us[k] = 1000;
    CHECK(mode_switch_init(&S, cfg));
}

static void fly_cfg(const mode_switch_config_t *cfg)
{
    power_on(cfg);
    step(700);
    CHECK_EQ(O.arm, MODE_ARM_OK);
    us[4] = 2000;
    step(120);
    CHECK(SO.arm_switch);
    I.armed = true;
    step(DT);
    I.stick_throttle = F16(0.5);
    I.on_ground = false;
    step(20);
    CHECK_EQ(O.mode, MODE_STABILISE);
}

static void fly(void)
{
    mode_switch_config_t cfg;
    mode_switch_default_config(&cfg, 8);
    fly_cfg(&cfg);
}

static void put(int mode, int mission, int rtl)
{
    set((pos_t){ mode, mission, rtl });
    step(300);
}

/* ============================================================================
 * EVERY COMBINATION OF SWITCHES
 * ========================================================================== */
static bool can(flight_mode_t mode)
{
    switch (mode)
    {
    case MODE_STABILISE: return true;
    case MODE_ALT_HOLD:  return I.altitude_ok;
    case MODE_POS_HOLD:  return I.altitude_ok && I.position_ok;
    case MODE_MISSION:   return I.altitude_ok && I.position_ok && I.home_ok && I.mission_ok;
    default:             return I.altitude_ok && I.position_ok && I.home_ok;
    }
}

/* What the pilot must get, from the task: RTL, MISSION, CH6.  A refused switch
 * changes nothing and is out until it was off again.  So is CH7 when RTL is
 * switched off, unless the mission still flies. */
typedef struct { pos_t p; bool no_mission, no_rtl; flight_mode_t asked, mode; } expect_t;
static void expect(expect_t *e, pos_t p)
{
    bool ch6 = p.mode != e->p.mode, ch7 = p.mission != e->p.mission;
    if (!ch6 && !ch7 && p.rtl == e->p.rtl)
        return;
    if (e->p.rtl && !p.rtl && e->mode != MODE_MISSION) e->no_mission = true;
    if (!p.mission) e->no_mission = false;
    if (!p.rtl)     e->no_rtl = false;
    e->p = p;
    for (;;)
    {
        flight_mode_t ask = p.rtl && !e->no_rtl ? MODE_RTL :
                            p.mission && !e->no_mission ? MODE_MISSION : (flight_mode_t)p.mode;
        if (ask == e->asked)
            return;
        e->asked = ask;
        if (can(ask))
        {
            e->mode = ask;
            return;
        }
        if (ask == MODE_RTL)          e->no_rtl = true;
        else if (ask == MODE_MISSION) e->no_mission = true;
        else                          return;
        /* the next one only if it moved as well */
        if (!(ch6 || (ask == MODE_RTL && ch7)))
            return;
    }
}

/* 16 situations x 12 x 12 x 12: any three moves one after the other. */
static void test_every_sequence_of_three_moves(void)
{
    int runs = 0, wrong = 0;
    for (int w = 0; w < 16; w++)
    {
        fly();
        I.altitude_ok = w & 1;
        I.position_ok = w & 2;
        I.home_ok     = w & 4;
        I.mission_ok  = w & 8;
        mode_switch_t s0 = S;
        modes_t m0 = M;
        modes_output_t o0 = O;
        for (int n = 0; n < POSITIONS * POSITIONS * POSITIONS; n++)
        {
            const int move[3] = { n % 12, n / 12 % 12, n / 144 };
            expect_t e = {0};
            S = s0; M = m0; O = o0;
            I.now_ms = S.last_ms;
            for (int k = 0; k < 3; k++)
            {
                set(position(move[k]));
                step(500);
                expect(&e, position(move[k]));
                runs++;
                bool warned = O.warning == MODE_WARN_REFUSED ||
                              O.warning == MODE_WARN_SWITCH_IGNORED ||
                              SO.warning == MODE_SWITCH_LEFT_ON;
                flight_mode_t shown = move[k] >= 6 ? MODE_RTL : move[k] >= 3 ? MODE_MISSION
                                                   : (flight_mode_t)(move[k] % 3);
                if (O.mode != e.mode || (O.mode != shown && !warned))
                {
                    if (wrong++ < 10)
                        printf("  world %d moves %d %d %d, move %d: mode %d, expected %d,"
                               " warned %d\n", w, move[0], move[1], move[2], k, O.mode,
                               e.mode, warned);
                }
            }
        }
    }
    CHECK_EQ(wrong, 0);
    CHECK_EQ(runs, 16 * 1728 * 3);
    printf("       %d moves in %d sequences\n", runs, runs / 3);
}

/* Position before, during and after an outage: 12 x 12 x 12, for three outages. */
static void test_nothing_restarts_after_a_failsafe(void)
{
    int wrong = 0;
    for (int kind = 0; kind < 3; kind++)
        for (int n = 0; n < POSITIONS * POSITIONS * POSITIONS; n++)
        {
            pos_t before = position(n % 12), during = position(n / 12 % 12);
            pos_t after = position(n / 144);
            fly();
            set(before);
            step(500);
            flight_mode_t was = O.mode;
            if (kind == 0) I.radio_ok = false;
            if (kind == 1) I.position_ok = false;
            if (kind == 2) I.altitude_ok = false;
            step(500);
            flight_mode_t fell = O.mode;
            set(during);
            step(500);
            I.radio_ok = I.position_ok = I.altitude_ok = true;
            bool mission = false;
            for (int t = 0; t < 1500; t += 50)
            {
                step(50);
                mission = mission || O.mode == MODE_MISSION;
            }
            /* Switched off and on in the outage of a sensor is a new request, but
             * it was refused at that time.  So: never. */
            bool bad = mission;
            /* Nothing touched: the outage ending changes nothing. */
            if (n % 12 == n / 12 % 12 && O.mode != fell)
                bad = true;
            /* CH7 on before and never off: no mission, whatever else moves. */
            bool left_on = before.mission && during.mission && after.mission;
            set(after);
            step(500);
            bool lost_it = kind == 0 || was >= MODE_POS_HOLD;
            if (left_on && lost_it && O.mode == MODE_MISSION)
                bad = true;
            /* Off and on again: it starts, unless RTL is above it. */
            set((pos_t){ after.mode, 0, 0 });
            step(500);
            set((pos_t){ after.mode, 1, 0 });
            step(500);
            if (O.mode != MODE_MISSION)
                bad = true;
            if (bad && wrong++ < 10)
                printf("  outage %d, %d %d %d: fell to %d\n", kind, n % 12, n / 12 % 12,
                       n / 144, fell);
        }
    CHECK_EQ(wrong, 0);
}

/* Arming: 24 positions, for a radio with 8 channels, 6 channels, 2 positions. */
static void test_arming_positions(void)
{
    for (int kind = 0; kind < 3; kind++)
        for (int n = 0; n < 24; n++)
        {
            pos_t p = position(n % 12);
            mode_switch_config_t cfg;
            mode_switch_default_config(&cfg, kind == 1 ? 6 : 8);
            cfg.mode_has_middle = kind != 2;
            power_on(&cfg);
            set(p);
            us[4] = n >= 12 ? 2000 : 1000;
            step(700);
            bool safe = p.mode == 0 && (kind == 1 || (!p.mission && !p.rtl));
            CHECK_EQ(O.arm, safe ? MODE_ARM_OK : MODE_ARM_SWITCHES);

            /* Moved just now: refused at once, not after 0.1 s ... */
            set((pos_t){0});
            step(200);
            CHECK_EQ(O.arm, MODE_ARM_OK);
            set(p);
            step(DT);
            CHECK_EQ(O.arm, safe ? MODE_ARM_OK : MODE_ARM_SWITCHES);
            /* ... and allowed only after 0.1 s. */
            step(300);
            set((pos_t){0});
            step(90);
            CHECK_EQ(O.arm, safe ? MODE_ARM_OK : MODE_ARM_SWITCHES);
            step(20);
            CHECK_EQ(O.arm, MODE_ARM_OK);
        }
}

/* ============================================================================
 * SETTINGS AND VALUES
 * ========================================================================== */
static flight_mode_t mode_for(const mode_switch_config_t *cfg, uint16_t value)
{
    fly_cfg(cfg);
    us[cfg->mode.channel - 1] = value;
    step(300);
    return O.mode;
}

static void test_every_value(void)
{
    mode_switch_config_t three, two;
    mode_switch_default_config(&three, 6);
    two = three;
    two.mode_has_middle = false;
    for (uint32_t v = 0; v <= 4095; v += v % 100 == 99 || v % 100 == 0 ? 1 : 33)
    {
        bool real = v >= 900 && v <= 2100;
        flight_mode_t high = real && v >= 1700 ? MODE_POS_HOLD : MODE_STABILISE;
        CHECK_EQ(mode_for(&three, (uint16_t)v),
                 v >= 1400 && v <= 1600 ? MODE_ALT_HOLD : high);
        CHECK_EQ(mode_for(&two, (uint16_t)v), high);
        /* in no range: stays, warns */
        CHECK_EQ(SO.warning, !real || (v > 1300 && v < 1700) ? MODE_SWITCH_BAD_VALUE
                                                             : MODE_SWITCH_OK);
        CHECK(!O.stop_motors);
    }
    /* A value on no range keeps the mode that was set, also from POS_HOLD. */
    fly();
    put(2, 0, 0);
    us[5] = 1650;
    step(500);
    CHECK_EQ(O.mode, MODE_POS_HOLD);
    /* A channel that never leaves the middle blocks arming, it is not "off". */
    mode_switch_default_config(&three, 8);
    power_on(&three);
    us[6] = us[7] = 1500;
    step(700);
    CHECK_EQ(O.arm, MODE_ARM_SWITCHES);
    CHECK_EQ(SO.warning, MODE_SWITCH_BAD_VALUE);
}

static void test_channels_and_directions(void)
{
    mode_switch_config_t c;
    mode_switch_default_config(&c, 10);
    c.arm.channel = 7;      c.arm.reversed = true;
    c.mode.channel = 9;     c.mode.reversed = true;
    c.mission.channel = 5;
    c.rtl.channel = 10;     c.rtl.reversed = true;
    power_on(&c);
    us[6] = us[8] = us[9] = 2000;
    step(700);
    CHECK_EQ(O.arm, MODE_ARM_OK);
    CHECK(!SO.arm_switch);
    us[6] = 1000;
    step(120);
    CHECK(SO.arm_switch);
    I.armed = true;
    I.on_ground = false;
    us[8] = 1500;   step(300);  CHECK_EQ(O.mode, MODE_ALT_HOLD);
    us[8] = 1000;   step(300);  CHECK_EQ(O.mode, MODE_POS_HOLD);
    us[4] = 2000;   step(300);  CHECK_EQ(O.mode, MODE_MISSION);
    us[9] = 1000;   step(300);  CHECK_EQ(O.mode, MODE_RTL);
    us[6] = 2000;   step(DT);   CHECK(O.stop_motors);
}

static bool accepted(const mode_switch_config_t *c)
{
    mode_switch_t s;
    return mode_switch_init(&s, c);
}

static void test_bad_settings(void)
{
    mode_switch_config_t good, c;
    mode_switch_default_config(&good, 8);
    CHECK(accepted(&good));
#define BAD(change) do { c = good; change; CHECK(!accepted(&c)); } while (0)
    BAD(c.arm.channel = 0);
    BAD(c.mode.channel = 0);
    BAD(c.mode.channel = 3);                        /* a stick */
    BAD(c.rtl.channel = 15);
    BAD(c.rtl.channel = 7);                         /* twice */
    BAD(c.arm.channel = 6; c.mode.channel = 5);     /* the motor test */
    BAD(c.mode.reversed = true);
    BAD(c.mode.low_max_us = 1700);
    BAD(c.middle_max_us = 1700);
    BAD(c.middle_min_us = 1300);
    BAD(c.middle_min_us = 1601);
    BAD(c.max_us = 2200);
    BAD(c.min_us = 2100; c.max_us = 900);
    BAD(c.rtl.high_min_us = 2101);
    BAD(c.rtl.low_max_us = 899);

    c.arm.channel = 0;                              /* used anyway: no arming */
    power_on(&good);
    CHECK(!mode_switch_init(&S, &c));
    us[4] = 2000;
    step(700);
    CHECK_EQ(O.arm, MODE_ARM_SWITCHES);
    CHECK_EQ(SO.warning, MODE_SWITCH_BAD_CONFIG);
    CHECK(!SO.arm_switch);
}

/* The motor test of the self test: starts when its channel goes above 1500.
 * For every setting that is accepted, the position needed for arming must be
 * below that.  Then flipping to STABILISE can never start it. */
static void test_motor_test_cannot_clash(void)
{
    int ok = 0;
    for (int ch6 = 0; ch6 < 3; ch6++)               /* which switch is on CH6 */
        for (int bits = 0; bits < 16; bits++)
            for (uint16_t low = 1000; low <= 1900; low += 50)
            {
                mode_switch_config_t c;
                mode_switch_default_config(&c, 9);
                mode_switch_cfg_t *sw = ch6 == 0 ? &c.mode : ch6 == 1 ? &c.mission : &c.rtl;
                c.mode.channel = 9;
                sw->channel = 6;
                sw->low_max_us = low;
                sw->high_min_us = (uint16_t)(low + 100);
                c.mode_has_middle = false;
                c.mode.reversed = bits & 1;
                c.mission.reversed = bits & 2;
                c.rtl.reversed = bits & 4;
                c.arm.reversed = bits & 8;
                if (!accepted(&c))
                    continue;
                ok++;
                for (uint16_t v = 900; v <= 2100; v += 50)
                {
                    power_on(&c);
                    us[4] = c.arm.reversed ? 2000 : 1000;
                    us[c.mode.channel - 1] = c.mode.reversed ? 2000 : 1000;
                    if (c.mission.channel) us[c.mission.channel - 1] = c.mission.reversed ? 2000 : 1000;
                    if (c.rtl.channel)     us[c.rtl.channel - 1] = c.rtl.reversed ? 2000 : 1000;
                    us[5] = v;
                    step(700);
                    if (O.arm == MODE_ARM_OK)
                        CHECK(v <= MODE_SWITCH_MOTOR_TEST_US);
                    if (v > MODE_SWITCH_MOTOR_TEST_US)
                        CHECK_EQ(O.arm, MODE_ARM_SWITCHES);
                }
            }
    CHECK(ok > 50);

    /* The test has just ended and CH6 is still up: nothing happens until it is
     * down again, and then only what the pilot asks for. */
    mode_switch_config_t c;
    mode_switch_default_config(&c, 8);
    power_on(&c);
    us[5] = 2000;
    us[4] = 2000;
    step(3000);
    CHECK_EQ(O.mode, MODE_STABILISE);
    CHECK_EQ(O.arm, MODE_ARM_SWITCHES);
}

/* ============================================================================
 * SINGLE FLIGHTS
 * ========================================================================== */
static void test_a_tenth_of_a_second(void)
{
    fly();
    us[5] = 2000;                                   /* noise: nothing changes */
    for (int k = 0; k < 50; k++)
    {
        us[5] = k % 2 ? 2000 : 1000;
        us[7] = k % 2 ? 1000 : 2000;
        step(80);
        CHECK_EQ(SO.mode_switch, MODE_STABILISE);
    }
    us[5] = us[7] = 1000;
    step(200);
    us[5] = 1500;                                   /* passes the middle */
    step(60);
    us[5] = 2000;
    step(96);
    CHECK_EQ(SO.mode_switch, MODE_STABILISE);
    step(10);
    CHECK_EQ(SO.mode_switch, MODE_POS_HOLD);
    step(110);
    CHECK_EQ(O.mode, MODE_POS_HOLD);                /* modes.c waits 0.1 s too */
    us[5] = 1000;
    step(110);
    CHECK_EQ(O.mode, MODE_STABILISE);               /* but not on this way */

    I.now_ms += 60000;                              /* a stall is not 0.1 s */
    us[7] = 2000;
    step(DT);
    I.now_ms += 60000;
    step(DT);
    CHECK_EQ(SO.mode_switch, MODE_STABILISE);
}

static void test_arm_switch(void)
{
    fly();
    put(0, 1, 0);
    CHECK_EQ(O.mode, MODE_MISSION);
    put(0, 1, 1);
    CHECK_EQ(O.mode, MODE_RTL);
    us[4] = 0;                                      /* no value: not "off" */
    step(300);
    CHECK(!O.stop_motors);
    CHECK_EQ(SO.warning, MODE_SWITCH_BAD_VALUE);
    us[4] = 1500;
    step(DT);
    CHECK(O.stop_motors);                           /* above everything, at once */

    mode_switch_config_t cfg;
    mode_switch_default_config(&cfg, 8);
    power_on(&cfg);
    step(700);
    us[4] = 2000;
    step(90);
    CHECK(!SO.arm_switch);                          /* on: after 0.1 s */
    step(20);
    CHECK(SO.arm_switch);
}

static void test_take_over_and_go_on(void)
{
    fly();
    put(1, 1, 0);
    CHECK_EQ(O.mode, MODE_MISSION);
    put(0, 1, 0);
    CHECK_EQ(O.mode, MODE_MISSION);                 /* CH7 is above CH6 */
    I.stick_roll_deg = F16(5.0);
    step(100);
    I.stick_roll_deg = 0;
    step(3000);
    CHECK_EQ(O.mode, MODE_STABILISE);               /* a stick, and no way back */
    CHECK_EQ(SO.warning, MODE_SWITCH_LEFT_ON);
    put(1, 1, 0);
    CHECK_EQ(O.mode, MODE_ALT_HOLD);                /* CH6 works again */
    put(1, 1, 1);
    CHECK_EQ(O.mode, MODE_RTL);
    put(1, 1, 0);
    CHECK_EQ(O.mode, MODE_ALT_HOLD);                /* not the mission */
    put(1, 0, 0);
    put(1, 1, 0);
    CHECK_EQ(O.mode, MODE_MISSION);

    /* RTL off with CH7 still on: CH6 decides, with a warning, and no mission
     * until CH7 was off and on again. */
    for (int ch6 = 0; ch6 < 3; ch6++)
        for (int late = 0; late < 2; late++)        /* CH7 on before RTL, or during it */
        {
            fly();
            put(ch6, !late, 0);
            put(ch6, !late, 1);
            put(ch6, 1, 1);
            CHECK_EQ(O.mode, MODE_RTL);
            put(ch6, 1, 0);
            step(5000);
            CHECK_EQ(O.mode, ch6);
            CHECK_EQ(SO.warning, MODE_SWITCH_LEFT_ON);
            put(ch6, 1, 1);
            put(ch6, 1, 0);
            CHECK_EQ(O.mode, ch6);
            put(ch6, 0, 0);
            CHECK_EQ(SO.warning, MODE_SWITCH_OK);
            put(ch6, 1, 0);
            CHECK_EQ(O.mode, MODE_MISSION);
        }
    /* The CH6 mode is not available (RTL just touches the ground): not RTL. */
    fly();
    put(2, 1, 0);
    put(2, 1, 1);
    I.on_ground = true;
    put(2, 1, 0);
    CHECK_EQ(O.mode, MODE_LAND);
    CHECK_EQ(O.warning, MODE_WARN_REFUSED);
    CHECK_EQ(SO.warning, MODE_SWITCH_LEFT_ON);
    /* Both switched on together: RTL, and nothing to warn about yet. */
    fly();
    put(0, 1, 1);
    CHECK_EQ(O.mode, MODE_RTL);
    CHECK_EQ(SO.warning, MODE_SWITCH_OK);
    /* RTL refused in a mission: the mission was never interrupted. */
    fly();
    put(0, 1, 0);
    CHECK_EQ(O.mode, MODE_MISSION);
    I.on_ground = true;                             /* a bump: RTL needs "flying" */
    put(0, 1, 1);
    CHECK_EQ(O.mode, MODE_MISSION);
    CHECK_EQ(O.warning, MODE_WARN_REFUSED);
    I.on_ground = false;
    put(0, 1, 0);
    CHECK_EQ(O.mode, MODE_MISSION);

    /* Radio lost in RTL: it goes on.  CH8 is still on, so CH6 stays below it. */
    put(1, 1, 1);
    I.radio_ok = false;
    step(500);
    I.radio_ok = true;
    step(1000);
    put(2, 1, 1);
    CHECK_EQ(O.mode, MODE_RTL);
    CHECK_EQ(SO.warning, MODE_SWITCH_LEFT_ON);      /* CH7 */
    put(2, 1, 0);
    CHECK_EQ(O.mode, MODE_POS_HOLD);

    /* A command from the ground also uses CH7 up. */
    put(0, 0, 0);
    put(0, 1, 0);
    I.cmd_abort = true;
    step(500);
    CHECK_EQ(O.mode, MODE_LAND);
    put(0, 1, 1);
    put(0, 1, 0);
    CHECK_EQ(O.mode, MODE_STABILISE);
}

/* Cases that the long tests did not notice when I broke the module on purpose. */
static void test_rare_cases(void)
{
    /* Nav gives the mission up just when CH8 is flipped: still a failsafe. */
    fly();
    put(1, 1, 0);
    us[7] = 2000;
    step(150);
    CHECK_EQ(O.mode, MODE_MISSION);
    I.nav_failed = true;
    step(DT);
    CHECK_EQ(O.mode, MODE_RTL);
    CHECK_EQ(O.reason, MODE_WHY_NAV_FAILED);
    I.nav_failed = false;
    step(300);
    put(1, 1, 0);
    CHECK_EQ(O.mode, MODE_ALT_HOLD);

    /* CH7 switched off while RTL waits, then RTL is refused: CH6. */
    fly();
    put(1, 1, 0);
    I.stick_roll_deg = F16(8.0);
    put(1, 1, 1);
    CHECK_EQ(O.mode, MODE_STABILISE);
    put(1, 0, 1);
    I.home_ok = false;
    I.stick_roll_deg = 0;
    step(300);
    CHECK_EQ(O.mode, MODE_ALT_HOLD);

    /* No radio: the values say nothing, so no "bad value" either. */
    I.radio_ok = false;
    step(500);
    CHECK(SO.warning != MODE_SWITCH_BAD_VALUE);
    CHECK(!SO.switches_ok);

    /* Armed although it was not allowed: switches from before count for nothing. */
    mode_switch_config_t cfg;
    mode_switch_default_config(&cfg, 8);
    power_on(&cfg);
    step(200);
    us[4] = us[6] = us[7] = 2000;
    step(700);
    CHECK_EQ(O.arm, MODE_ARM_SWITCHES);
    I.armed = true;
    I.on_ground = false;
    step(500);
    CHECK_EQ(O.mode, MODE_STABILISE);
    put(1, 1, 1);
    CHECK_EQ(O.mode, MODE_ALT_HOLD);
    put(0, 1, 1);
    CHECK_EQ(O.mode, MODE_STABILISE);
    put(0, 1, 0);
    CHECK_EQ(O.mode, MODE_STABILISE);
    put(0, 1, 1);
    CHECK_EQ(O.mode, MODE_RTL);
    put(0, 1, 0);
    CHECK_EQ(O.mode, MODE_STABILISE);
}

/* RTL waits for centred sticks; CH6 must not push it aside meanwhile, but gets
 * its turn when RTL is refused after all. */
static void test_a_waiting_switch_keeps_its_place(void)
{
    for (int refused = 0; refused < 2; refused++)
    {
        fly();
        put(1, 0, 0);
        I.stick_roll_deg = F16(8.0);
        put(1, 0, 1);
        CHECK_EQ(O.warning, MODE_WARN_CENTRE_STICKS);
        put(0, 0, 1);
        CHECK_EQ(O.mode, MODE_ALT_HOLD);
        if (refused)
            I.home_ok = false;
        step(100);
        I.stick_roll_deg = 0;
        step(300);
        CHECK_EQ(O.mode, refused ? MODE_STABILISE : MODE_RTL);
    }
    /* A stick in POS_HOLD while it waits: STABILISE, then RTL, and CH6 below. */
    fly();
    put(2, 0, 0);
    I.stick_roll_deg = F16(8.0);
    set((pos_t){ 2, 0, 1 });
    step(300);
    CHECK_EQ(O.mode, MODE_STABILISE);
    I.stick_roll_deg = 0;
    step(300);
    CHECK_EQ(O.mode, MODE_RTL);
    put(1, 0, 1);
    CHECK_EQ(O.mode, MODE_RTL);
    fly();                                          /* the same with CH7 */
    put(2, 0, 0);
    I.stick_roll_deg = F16(8.0);
    put(2, 1, 0);
    CHECK_EQ(O.mode, MODE_STABILISE);
    I.stick_roll_deg = 0;
    step(300);
    CHECK_EQ(O.mode, MODE_MISSION);
}

/* ============================================================================
 * LONG RANDOM FLIGHTS: moves, noise, bad values, sensors and radio failing
 * ========================================================================== */
static uint32_t rnd_state = 4711;
static uint32_t rnd(uint32_t n)
{
    rnd_state = rnd_state * 1664525U + 1013904223U;
    return (rnd_state >> 8) % n;
}

static void test_random_flights(void)
{
    static const uint16_t ODD[] = { 0, 1350, 1650, 2500, 4095 };
    int missions = 0, wrong = 0;
    for (int flight = 0; flight < 100; flight++)
    {
        fly();
        uint32_t off_ms = 0, on_ms = 0, rtl_off_ms = 0, still_ms = 0;
        bool allowed = true;                        /* CH7 was off since a failsafe */
        for (uint32_t t = 0; t < 100000; t += DT)
        {
            uint16_t was_us[MODE_SWITCH_CHANNELS];
            memcpy(was_us, us, sizeof(us));
            if (rnd(500) == 0)
                us[5 + rnd(3)] = (uint16_t)(1000 + 500 * rnd(3));
            if (rnd(6000) == 0)
                us[5 + rnd(3)] = ODD[rnd(5)];
            if (rnd(800) == 0)  I.position_ok = rnd(8) != 0;
            if (rnd(2000) == 0) I.altitude_ok = rnd(4) != 0;
            if (rnd(2000) == 0) I.radio_ok = rnd(4) != 0;
            if (rnd(2000) == 0) I.mission_ok = rnd(4) != 0;
            if (rnd(1500) == 0) I.stick_roll_deg = rnd(3) ? 0 : F16(8.0);
            /* one that waits for the sticks may be refused, then the next has its turn */
            still_ms = memcmp(was_us, us, sizeof(us)) || !I.radio_ok || O.switch_open ?
                       0 : still_ms + DT;

            flight_mode_t was = O.mode, asked = SO.mode_switch;
            step(DT);

            /* written again from the task */
            off_ms = I.radio_ok && us[6] == 1000 ? off_ms + DT : 0;
            bool failsafe = !I.radio_ok ||
                            (was == MODE_MISSION && O.mode != was &&
                             O.reason != MODE_WHY_PILOT_SWITCH);
            if (failsafe)
                allowed = false;
            /* CH8 went off while CH7 was on already: no way back to a mission */
            on_ms = us[6] != 1000 ? on_ms + DT : 0;
            rtl_off_ms = I.radio_ok && us[7] == 1000 ? rtl_off_ms + DT : 0;
            if (was == MODE_RTL && rtl_off_ms >= 100 && on_ms > rtl_off_ms)
                allowed = false;
            if (off_ms >= 100)
                allowed = true;
            if (O.mode == MODE_MISSION && was != MODE_MISSION)
            {
                missions++;
                if (!allowed)
                {
                    printf("  flight %d t %u: mission after a failsafe\n", flight, t);
                    wrong++;
                }
            }
            /* hands off for a second: the request does not change */
            if (still_ms > 1000 &&
                SO.mode_switch != asked)
            {
                printf("  flight %d t %u: hands off, %d -> %d\n", flight, t, asked,
                       SO.mode_switch);
                wrong++;
            }
            if (O.stop_motors)
            {
                printf("  motors stopped, why %d\n", O.reason);
                wrong++;
                break;
            }
        }
        /* and at the end the pilot still gets STABILISE, and the motors off */
        I.radio_ok = true;
        I.stick_roll_deg = 0;
        put(1, 0, 0);
        step(600);
        put(0, 0, 0);
        if (O.mode != MODE_STABILISE)
        {
            printf("  end of flight %d: mode %d warning %d\n", flight, O.mode, O.warning);
            wrong++;
        }
        us[4] = 1000;
        step(DT);
        wrong += !O.stop_motors;
    }
    CHECK_EQ(wrong, 0);
    CHECK(missions > 100);
    printf("       %d mission starts, all asked for\n", missions);
}

int main(void)
{
    RUN(test_every_sequence_of_three_moves);
    RUN(test_nothing_restarts_after_a_failsafe);
    RUN(test_arming_positions);
    RUN(test_every_value);
    RUN(test_channels_and_directions);
    RUN(test_bad_settings);
    RUN(test_motor_test_cannot_clash);
    RUN(test_a_tenth_of_a_second);
    RUN(test_arm_switch);
    RUN(test_take_over_and_go_on);
    RUN(test_a_waiting_switch_keeps_its_place);
    RUN(test_rare_cases);
    RUN(test_random_flights);
    TEST_MAIN_END();
}
