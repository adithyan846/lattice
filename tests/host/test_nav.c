/***********************************************************************************
 * FILE ID         : test_nav.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of control/nav.c: directions, limits, bad inputs,
 *                   pilot takeover.  The real pos_est runs underneath.
 *
 * The drone here does not move by itself: S.pos is where the test puts it.
 * Flying (does it really hold, arrive, land?) is tested in the simulator:
 * sh sim/sitl/run/run_nav.sh
 ***********************************************************************************/
#include "test.h"
#include "nav.h"

#include <math.h>
#include <stdlib.h>

#define RAD     (3.14159265358979323846 / 180.0)
#define FX(x)   ((fix16_t)lround((x) * 65536.0))
#define D(x)    ((x) / 65536.0)
#define LAT0    129716000
#define LON0    775946000
#define E7_N(m) ((int32_t)lround((m) / 110651.0 * 1e7))     /* at 13 deg north */
#define E7_E(m) ((int32_t)lround((m) / 108499.0 * 1e7))
#define HOVER   0.57

static struct
{
    uint32_t     ms, itow;
    double       north, east, alt;
    bool         gps, heading, baro;
    bool         est_heading;       /* pos_est gets a good heading of its own */
    bool         att_bad;           /* pos_est has no attitude               */
    pos_est_t    est;
    nav_t        nav;
    nav_input_t  in;
    nav_output_t out;
} S;

static void ticks(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i += 2)
    {
        S.ms += 2;
        S.in.now_ms = S.ms;
        if (S.heading) S.in.heading_ms = S.ms;
        if (S.baro && S.ms % 46 == 0)
        {
            S.in.altitude_ms = S.ms;
            S.in.altitude_cm = 92000 + (int32_t)lround(S.alt * 100);
        }
        pos_est_input_t p = { .accel_mg = { 0, 0, -1000 }, .att_valid = !S.att_bad, .att_ms = S.ms,
                              .heading_deg = S.in.heading_deg,
                              .heading_valid = S.in.heading_valid || S.est_heading,
                              .heading_ms = S.est_heading ? S.ms : S.in.heading_ms };
        pos_est_predict(&S.est, &p, 2000, S.ms);
        S.itow += 2;
        if (S.gps && S.itow % 200 == 0)
        {
            gps_data_t g = { .fix = GPS_FIX_3D, .fix_ok = true, .num_sv = 12, .valid = true,
                             .h_acc_mm = 1000, .v_acc_mm = 1500,
                             .lat_e7 = LAT0 + E7_N(S.north), .lon_e7 = LON0 + E7_E(S.east),
                             .itow_ms = S.itow, .timestamp_ms = S.ms };
            pos_est_gps(&S.est, &g, S.ms);
        }
        nav_update(&S.nav, &S.in, &S.out);
        if (S.out.use_throttle) S.in.throttle = S.out.throttle;
    }
}

/* Armed, taken off, 10 m up, stick at hover. */
static void start(uint32_t ms0, bool fly)
{
    nav_config_t cfg;
    memset(&S, 0, sizeof(S));
    S.ms = ms0 & ~1U;                       /* the ticks are 2 ms apart */
    S.gps = S.heading = S.baro = true;
    S.in.est = &S.est;
    S.in.heading_valid = S.in.altitude_valid = S.in.stick_valid = true;
    S.in.accel_g[2] = -FIX16_ONE;
    pos_est_init(&S.est, 0);
    nav_default_config(&cfg);
    nav_init(&S.nav, &cfg);
    ticks(3000);
    S.in.armed = true;
    ticks(100);
    if (!fly) return;
    S.in.throttle = S.in.stick_throttle = FX(HOVER * 1.2);
    S.in.accel_g[2] = FX(-1.2);
    ticks(400);
    S.in.throttle = S.in.stick_throttle = FX(HOVER);
    S.in.accel_g[2] = -FIX16_ONE;
    S.alt = 10;
    ticks(4000);
}

/* Put the drone somewhere else; pos_est starts there again after 1 s. */
static void move_to(double north, double east)
{
    S.north = north;
    S.east = east;
    ticks(8000);
}

static nav_item_t item(double north, double east, int32_t alt_cm, uint16_t hold_s, uint16_t radius)
{
    return (nav_item_t){ .lat_e7 = LAT0 + E7_N(north), .lon_e7 = LON0 + E7_E(east),
                         .alt_cm = alt_cm, .hold_s = hold_s, .accept_radius_cm = radius };
}

/* The commanded lean as a push towards north and east, m/s^2. */
static void push(double *north, double *east)
{
    double r = D(S.out.roll_deg) * RAD, p = D(S.out.pitch_deg) * RAD;
    double y = D(S.in.heading_deg) * RAD;
    double fwd = -9.80665 * tan(p), right = 9.80665 * tan(r) / cos(p);
    *north = fwd * cos(y) - right * sin(y);
    *east  = fwd * sin(y) + right * cos(y);
}

/* ---------------- direction and size of the lean ---------------- */

static void test_leans_towards_the_waypoint(void)
{
    static const double way[4][2] = { { 60, 0 }, { 0, 60 }, { -60, 0 }, { 40, -45 } };
    for (int heading = 0; heading < 360; heading += 45)
        for (int k = 0; k < 4; k++)
        {
            double n, e, len = hypot(way[k][0], way[k][1]);
            start(5000, false);
            S.in.heading_deg = FX(heading);
            S.in.throttle = S.in.stick_throttle = FX(HOVER);
            S.in.accel_g[2] = FX(-1.2);
            ticks(400);
            S.in.accel_g[2] = -FIX16_ONE;
            S.alt = 10;
            ticks(2000);
            nav_item_t it = item(way[k][0], way[k][1], 1000, 5, 200);
            CHECK_EQ(nav_mission(&S.nav, &it, 1), NAV_OK);
            ticks(1500);
            push(&n, &e);
            CHECK(hypot(n, e) > 0.8);
            CHECK((n * way[k][0] + e * way[k][1]) / len / hypot(n, e) > 0.99);
        }
}

static void test_signs_by_hand(void)
{
    /* nose north, waypoint north: nose DOWN.  Waypoint east: RIGHT side down. */
    nav_item_t north = item(60, 0, 1000, 5, 200), east = item(0, 60, 1000, 5, 200);
    start(5000, true);
    CHECK_EQ(nav_mission(&S.nav, &north, 1), NAV_OK);
    ticks(1500);
    CHECK(S.out.pitch_deg < FX(-4) && abs(S.out.roll_deg) < FX(0.5));
    start(5000, true);
    CHECK_EQ(nav_mission(&S.nav, &east, 1), NAV_OK);
    ticks(1500);
    CHECK(S.out.roll_deg > FX(4) && abs(S.out.pitch_deg) < FX(0.5));
}

static void test_lean_limit(void)
{
    /* it never gets there: the wind-up must stop at 15 deg in total */
    nav_item_t it = item(340, 340, 1000, 5, 200);
    start(5000, true);
    S.in.heading_deg = FX(20);
    S.nav.cfg.rtl_max_m = 500;              /* far enough to stay at the limit */
    CHECK_EQ(nav_mission(&S.nav, &it, 1), NAV_OK);
    double most = 0;
    for (int i = 0; i < 3000; i++)
    {
        ticks(10);
        double c = cos(D(S.out.roll_deg) * RAD) * cos(D(S.out.pitch_deg) * RAD);
        most = fmax(most, acos(c) / RAD);
    }
    CHECK(most < 15.1);
    CHECK(most > 14.5);
}

/* ---------------- pilot ---------------- */

static void test_pilot_takes_over(void)
{
    for (int k = 0; k < 6; k++)
    {
        start(5000, true);
        CHECK_EQ(nav_hold(&S.nav), NAV_OK);
        ticks(3000);
        CHECK(S.out.use_attitude && S.out.use_throttle);
        S.in.stick_roll_deg = FX(2.9);
        S.in.stick_pitch_deg = FX(-2.9);
        ticks(100);
        CHECK(S.out.use_attitude);          /* a trim error is no takeover */
        S.in.stick_roll_deg = S.in.stick_pitch_deg = 0;
        if (k == 0) S.in.stick_roll_deg = FX(3.2);
        if (k == 1) S.in.stick_roll_deg = FX(-3.2);
        if (k == 2) S.in.stick_pitch_deg = FX(3.2);
        if (k == 3) S.in.stick_pitch_deg = FX(-3.2);
        if (k == 4) S.in.stick_throttle += FX(0.11);
        if (k == 5) S.in.stick_throttle -= FX(0.11);
        ticks(10);
        CHECK(!S.out.use_attitude);
        S.in.stick_roll_deg = S.in.stick_pitch_deg = 0;
        S.in.stick_throttle = S.out.throttle;
        ticks(20000);
        CHECK_EQ(S.out.mode, NAV_OFF);      /* and it never comes back */
        CHECK(!S.out.use_attitude && !S.out.use_throttle && !S.out.stop_motors);
    }
}

static void test_throttle_comes_back_without_a_jump(void)
{
    static const double to[] = { 0.0, 0.2, 0.9 };       /* the stick jumps there */
    for (unsigned k = 0; k < 3; k++)
    {
        start(5000, true);
        CHECK_EQ(nav_hold(&S.nav), NAV_OK);
        ticks(2000);
        double thr = D(S.out.throttle), most = 0;
        S.in.stick_throttle = FX(to[k]);
        uint32_t took = 0;
        while (S.out.use_throttle && took < 5000)
        {
            ticks(10);
            took += 10;
            double now = S.out.use_throttle ? D(S.out.throttle) : to[k];
            most = fmax(most, fabs(now - thr));
            thr = now;
        }
        CHECK(took < 1500);
        CHECK(most < 0.035);
    }
}

/* Stick at the bottom during the flight: raising it must not drop the drone. */
static void test_low_stick_is_met_from_below(void)
{
    start(5000, true);
    S.in.stick_throttle = 0;
    CHECK_EQ(nav_hold(&S.nav), NAV_OK);
    ticks(2000);
    S.in.stick_roll_deg = FX(10);
    ticks(1000);
    CHECK_EQ(S.out.mode, NAV_RELEASE);
    CHECK(S.out.throttle > FX(HOVER * 0.85));
    for (int i = 0; i < 100 && S.out.use_throttle; i++)
    {
        CHECK(S.out.throttle > FX(HOVER * 0.85));
        S.in.stick_throttle += FX(0.01);
        ticks(20);
    }
    CHECK_EQ(S.out.mode, NAV_OFF);
    CHECK(S.in.stick_throttle > FX(HOVER * 0.85));
}

static void test_link_loss(void)
{
    start(5000, true);
    CHECK_EQ(nav_rtl(&S.nav), NAV_OK);
    ticks(500);
    S.in.stick_valid = false;               /* RTL goes on without a radio */
    S.in.stick_roll_deg = FX(30);           /* and old stick data is ignored */
    ticks(1000);
    CHECK_EQ(S.out.mode, NAV_RTL);

    start(5000, true);                      /* pilot steers, then the link goes */
    S.in.stick_throttle = 0;
    CHECK_EQ(nav_hold(&S.nav), NAV_OK);
    ticks(500);
    S.in.stick_roll_deg = FX(10);
    ticks(500);
    CHECK_EQ(S.out.mode, NAV_RELEASE);
    S.in.roll_deg = FX(8);                  /* go on from the real lean */
    S.in.stick_valid = false;
    ticks(10);
    CHECK(abs(S.out.roll_deg - FX(8)) < FX(1));
    ticks(10);
    CHECK_EQ(S.out.mode, NAV_LAND);
    CHECK_EQ(S.out.fault, NAV_FAULT_LINK);
    CHECK(S.out.use_attitude);
}

typedef enum { L_HOLD, L_MISSION, L_ALT_HOLD } flown_t;

static void fly_as(flown_t what)            /* 40 m north of home */
{
    nav_item_t it = item(60, 0, 1000, 5, 200);
    start(5000, true);
    move_to(40, 0);
    S.in.mode_switch = 2;
    S.in.alt_hold = what == L_ALT_HOLD;
    if (what == L_HOLD) CHECK_EQ(nav_hold(&S.nav), NAV_OK);
    if (what == L_MISSION) CHECK_EQ(nav_mission(&S.nav, &it, 1), NAV_OK);
    ticks(3000);
    CHECK_EQ(S.out.mode, what == L_HOLD ? NAV_HOLD : what == L_MISSION ? NAV_MISSION : NAV_OFF);
}

static void link(bool ok)
{
    S.in.stick_valid = ok;
    if (!ok) S.in.alt_hold = false;         /* the orchestrator may drop it at once */
}

static void test_link_loss_flies_home(void)
{
    for (int k = 0; k < 3; k++)
    {
        fly_as((flown_t)k);
        link(false);
        ticks(10);
        CHECK_EQ(S.out.mode, NAV_RTL);
        CHECK_EQ(S.out.step, NAV_STEP_WAIT);
        CHECK_EQ(S.out.fault, NAV_FAULT_LINK);
        CHECK(S.out.use_attitude && S.out.use_throttle);
        ticks(500);
        CHECK(S.out.roll_deg == 0 && S.out.pitch_deg == 0);
        ticks(460);
        CHECK_EQ(S.out.step, NAV_STEP_WAIT);
        CHECK(S.out.roll_deg == 0 && S.out.pitch_deg == 0);
        ticks(60);
        CHECK_EQ(S.out.mode, NAV_RTL);
        CHECK_EQ(S.out.step, NAV_STEP_CLIMB);
        CHECK_EQ(S.out.fault, NAV_FAULT_LINK);
        S.alt = 15;
        ticks(100);
        CHECK_EQ(S.out.step, NAV_STEP_FLY);
        CHECK(fabs(D(S.out.target_m[0])) < 0.5);
    }
}

/* Flying by hand without altitude hold stays with the flight code. */
static void test_link_loss_by_hand_is_not_navs(void)
{
    start(5000, true);
    link(false);
    ticks(3000);
    CHECK_EQ(S.out.mode, NAV_OFF);

    start(5000, false);                     /* altitude hold, on the ground */
    S.in.alt_hold = true;
    ticks(100);
    link(false);
    ticks(3000);
    CHECK_EQ(S.out.mode, NAV_OFF);

    start(5000, true);                      /* switched off before the loss */
    S.in.alt_hold = true;
    ticks(100);
    S.in.alt_hold = false;
    ticks(100);
    link(false);
    ticks(100);
    CHECK_EQ(S.out.mode, NAV_OFF);
}

static void test_link_loss_without_rtl_goes_down(void)
{
    for (int k = 0; k < 3; k++)
        for (int what = 0; what < 5; what++)
        {
            fly_as((flown_t)k);
            if (what == 4) S.nav.home_pos_ok = false;
            link(false);
            ticks(20);
            if (what == 0) { S.gps = false; S.est.horiz.last_good_ms = S.ms - 990; }
            if (what == 1) S.in.heading_valid = false;
            if (what == 2) S.heading = false;
            if (what == 3) S.in.altitude_valid = false;
            ticks(950);                     /* level, whatever is missing */
            CHECK(S.out.roll_deg == 0 && S.out.pitch_deg == 0);
            ticks(150);
            CHECK_EQ(S.out.mode, NAV_LAND);
            CHECK_EQ(S.out.fault, what == 3 ? NAV_FAULT_ALTITUDE : NAV_FAULT_LINK);
            CHECK(S.out.step == NAV_STEP_DOWN || S.out.step == NAV_STEP_TOUCHDOWN);
            if (what < 3) CHECK(S.out.roll_deg == 0 && S.out.pitch_deg == 0);
        }
}

static void test_link_loss_lets_rtl_and_landing_go_on(void)
{
    fly_as(L_HOLD);
    CHECK_EQ(nav_rtl(&S.nav), NAV_OK);
    ticks(1000);
    link(false);
    ticks(2000);
    CHECK_EQ(S.out.mode, NAV_RTL);
    CHECK_EQ(S.out.step, NAV_STEP_CLIMB);
    CHECK_EQ(S.out.fault, NAV_FAULT_NONE);

    fly_as(L_HOLD);
    S.alt = 30;
    ticks(3000);
    CHECK_EQ(nav_land(&S.nav), NAV_OK);
    ticks(100);
    link(false);
    ticks(500);
    CHECK_EQ(S.out.mode, NAV_LAND);
    CHECK_EQ(S.out.step, NAV_STEP_DOWN);
    CHECK_EQ(S.out.fault, NAV_FAULT_NONE);
}

static void test_radio_back(void)
{
    for (int k = 0; k < 3; k++)
        for (int act = 0; act < 5; act++)
        {
            fly_as((flown_t)k);
            link(false);
            ticks(act == 4 ? 400 : 3000);   /* 4: back during the first second */
            if (act == 3) S.in.mode_switch = 1;     /* turned without radio */
            link(true);
            if (act == 3)
            {
                ticks(20);
                CHECK(!S.out.use_attitude);
                continue;
            }
            ticks(3000);
            CHECK_EQ(S.out.mode, NAV_RTL);
            CHECK_EQ(S.out.step, NAV_STEP_CLIMB);
            if (act == 0) S.in.mode_switch = 1;
            if (act == 1) S.in.stick_pitch_deg = FX(-4);
            if (act == 2) S.in.stick_throttle += FX(0.11);
            if (act == 4) continue;
            ticks(10);
            CHECK(!S.out.use_attitude);
        }
}

/* The switch that commanded RTL does not cancel it; the next turn does. */
static void test_mode_switch(void)
{
    fly_as(L_HOLD);
    S.in.mode_switch = 1;
    CHECK_EQ(nav_rtl(&S.nav), NAV_OK);
    ticks(1000);
    CHECK_EQ(S.out.mode, NAV_RTL);
    S.in.mode_switch = 0;
    ticks(10);
    CHECK(!S.out.use_attitude);
}

static void test_no_link_no_hold(void)
{
    nav_item_t it = item(60, 0, 1000, 5, 200);
    fly_as(L_HOLD);
    link(false);
    ticks(3000);
    CHECK_EQ(nav_hold(&S.nav), NAV_ERR_LINK);
    CHECK_EQ(nav_mission(&S.nav, &it, 1), NAV_ERR_LINK);
    CHECK_EQ(S.nav.out.mode, NAV_RTL);
}

/* 40 m and 5 m up: 60 + 40 + 10 s for climb and flight together. */
static void test_rtl_time_limit(void)
{
    fly_as(L_HOLD);
    link(false);
    ticks(1100);
    ticks(50000);
    S.alt = 15;
    ticks(57000);
    CHECK_EQ(S.out.mode, NAV_RTL);
    ticks(4000);
    CHECK_EQ(S.out.mode, NAV_LAND);
    CHECK_EQ(S.out.fault, NAV_FAULT_SLOW);
    CHECK_EQ(S.out.step, NAV_STEP_WAIT);
    CHECK(fabs(D(S.out.target_m[0]) - 40) < 0.5);       /* down here */
    ticks(5100);
    CHECK_EQ(S.out.step, NAV_STEP_DOWN);

    fly_as(L_HOLD);                         /* the configured limit is shorter */
    S.nav.cfg.rtl_max_s = 30;
    CHECK_EQ(nav_rtl(&S.nav), NAV_OK);
    ticks(29900);
    CHECK_EQ(S.out.mode, NAV_RTL);
    ticks(200);
    CHECK_EQ(S.out.mode, NAV_LAND);
}

static void test_rtl_distance_limit(void)
{
    nav_config_t cfg;
    nav_default_config(&cfg);
    CHECK_EQ(cfg.rtl_max_m, 100);           /* first flights */
    nav_item_t near = item(98, 0, 1000, 5, 200), far = item(102, 0, 1000, 5, 200);
    start(5000, true);
    CHECK_EQ(nav_mission(&S.nav, &far, 1), NAV_ERR_ITEMS);
    CHECK_EQ(nav_mission(&S.nav, &near, 1), NAV_OK);

    start(5000, true);
    move_to(66, 90);                        /* 112 m: 100 + 20 are allowed */
    CHECK_EQ(nav_rtl(&S.nav), NAV_OK);
    ticks(1000);
    CHECK_EQ(S.out.mode, NAV_RTL);

    start(5000, true);
    move_to(80, 95);                        /* 124 m */
    CHECK_EQ(nav_rtl(&S.nav), NAV_ERR_FAR);
    CHECK_EQ(S.nav.out.mode, NAV_OFF);
    CHECK_EQ(nav_hold(&S.nav), NAV_OK);
    ticks(3000);
    link(false);
    ticks(1200);
    CHECK_EQ(S.out.mode, NAV_LAND);
    CHECK_EQ(S.out.fault, NAV_FAULT_FAR);
    CHECK(fabs(D(S.out.target_m[0]) - 80) < 1);         /* down here */

    fly_as(L_HOLD);                         /* carried away during RTL */
    CHECK_EQ(nav_rtl(&S.nav), NAV_OK);
    ticks(1000);
    S.nav.cfg.rtl_max_m = 15;
    ticks(10);
    CHECK_EQ(S.out.mode, NAV_LAND);
    CHECK_EQ(S.out.fault, NAV_FAULT_FAR);
}

/* ---------------- lost inputs ---------------- */

typedef enum { GPS, HEADING_FLAG, HEADING_FROZEN, BARO_FLAG, BARO_FROZEN, EST_STOPS,
               HEADING_FROZEN_NAV_ONLY, ATTITUDE } lost_t;

static uint32_t lose(lost_t what)           /* -> ms until a fault is reported */
{
    uint32_t t = 0;
    if (what == GPS) S.gps = false;
    if (what == HEADING_FLAG) S.in.heading_valid = false;
    if (what == HEADING_FROZEN) S.heading = false;      /* the flag stays true! */
    if (what == HEADING_FROZEN_NAV_ONLY) { S.heading = false; S.est_heading = true; }
    if (what == ATTITUDE) S.att_bad = true;
    if (what == BARO_FLAG) S.in.altitude_valid = false;
    if (what == BARO_FROZEN) S.baro = false;
    while (S.out.fault == NAV_FAULT_NONE && t < 5000)
    {
        if (what == EST_STOPS)              /* nobody calls pos_est any more */
        {
            S.ms += 10;
            S.in.now_ms = S.in.heading_ms = S.in.altitude_ms = S.ms;
            nav_update(&S.nav, &S.in, &S.out);
        }
        else
            ticks(10);
        t += 10;
    }
    return t;
}

/* In the air the accelerometer follows the throttle.  Always 1 g would mean "on
 * the ground", and the blind descent would rightly stop the motors. */
static void falling(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i += 2)
    {
        S.in.accel_g[2] = FX(-D(S.in.throttle) / HOVER);
        ticks(2);
    }
}

static void test_old_data_is_never_used(void)
{
    static const struct { lost_t what; nav_fault_t fault; uint32_t limit; } L[] = {
        { GPS, NAV_FAULT_GPS, 1210 },
        { HEADING_FLAG, NAV_FAULT_HEADING, 220 }, { HEADING_FROZEN, NAV_FAULT_HEADING, 220 },
        { BARO_FLAG, NAV_FAULT_ALTITUDE, 560 }, { BARO_FROZEN, NAV_FAULT_ALTITUDE, 560 },
        { EST_STOPS, NAV_FAULT_GPS, 120 },
        { HEADING_FROZEN_NAV_ONLY, NAV_FAULT_HEADING, 220 }, { ATTITUDE, NAV_FAULT_HEADING, 270 },
    };
    for (unsigned k = 0; k < sizeof(L) / sizeof(L[0]); k++)
        for (int mode = 0; mode < 4; mode++)
        {
            nav_item_t it = item(60, 0, 1000, 5, 200);
            start(5000, true);
            nav_result_t r = mode == 0 ? nav_hold(&S.nav) : mode == 1 ? nav_mission(&S.nav, &it, 1)
                           : mode == 2 ? nav_rtl(&S.nav) : nav_land(&S.nav);
            CHECK_EQ(r, NAV_OK);
            ticks(1000);
            CHECK_EQ(S.out.fault, NAV_FAULT_NONE);
            CHECK(lose(L[k].what) <= L[k].limit);
            CHECK_EQ(S.out.fault, L[k].fault);
            CHECK_EQ(S.out.mode, NAV_LAND);
            if (L[k].what == EST_STOPS)
                continue;
            if (L[k].fault == NAV_FAULT_ALTITUDE)
            {
                CHECK_EQ(S.out.step, NAV_STEP_TOUCHDOWN);
                CHECK_EQ(S.nav.fs.mode, FS_DESCENT_BLIND);
                CHECK(fabs(D(S.out.target_m[0])) < 0.5);    /* stops here */
                falling(3000);
                S.nav.target_m[0] += FX(20);    /* pull hard: still at most 5 deg */
                S.nav.target_m[1] -= FX(20);
                falling(3000);
                CHECK(S.out.pitch_deg < FX(-4) && S.out.pitch_deg >= FX(-5));
                CHECK(S.out.roll_deg < FX(-4) && S.out.roll_deg >= FX(-5));
                continue;
            }
            ticks(600);
            for (int i = 0; i < 300; i++)
            {
                ticks(20);
                CHECK(S.out.roll_deg == 0 && S.out.pitch_deg == 0);
            }
            CHECK(S.out.step == NAV_STEP_DOWN || S.out.step == NAV_STEP_TOUCHDOWN ||
                  S.out.step == NAV_STEP_LANDED);   /* this drone never moves */
        }
}

static void test_sensor_back_does_not_restart_the_mission(void)
{
    nav_item_t it = item(60, 0, 1000, 5, 200);
    start(5000, true);
    CHECK_EQ(nav_mission(&S.nav, &it, 1), NAV_OK);
    ticks(1000);
    (void)lose(GPS);
    S.gps = true;
    ticks(3000);
    CHECK(S.out.gps_ok);
    CHECK_EQ(S.out.mode, NAV_LAND);
    CHECK_EQ(S.out.fault, NAV_FAULT_GPS);
    CHECK(fabs(D(S.out.target_m[0])) < 0.5);        /* here, not the waypoint */
    CHECK(abs(S.out.pitch_deg) < FX(0.5));          /* nothing kept from before */
}

/* 30 s against the lean limit must not fill the integral (its limit is 1.8). */
static void test_no_wind_up_at_the_limit(void)
{
    nav_item_t it = item(480, 0, 1000, 5, 200);
    start(5000, true);
    S.nav.cfg.rtl_max_m = 500;              /* far enough to stay at the limit */
    CHECK_EQ(nav_mission(&S.nav, &it, 1), NAV_OK);
    ticks(30000);
    CHECK(S.out.pitch_deg < FX(-14.5));
    CHECK(abs(S.nav.acc_i[0]) < FX(0.5));
}

/* Hovering with 15 deg of lean the accelerometer reads 1 / cos(15) g along the
 * body axis.  That is not a climb. */
static void test_a_lean_is_not_a_climb(void)
{
    start(5000, true);
    ticks(20000);                           /* the climb of start() is forgotten */
    S.in.roll_deg = FX(15);
    S.in.accel_g[2] = FX(-1 / cos(15 * RAD));
    double most = 0;
    for (int i = 0; i < 300; i++)
    {
        ticks(10);
        most = fmax(most, fabs(D(S.nav.fs.up_cm_s)));
    }
    CHECK(most < 5);
}

/* The estimate jumps by 6 m: the hold target must go along. */
static void test_reset_moves_the_hold_target(void)
{
    start(5000, true);
    CHECK_EQ(nav_hold(&S.nav), NAV_OK);
    ticks(3000);
    fix16_t before = S.out.target_m[0];
    S.est.pos_q32[0] += (int64_t)6 << 32;
    for (uint32_t i = 0; i < S.est.hist_count; i++) S.est.hist[i].pos[0] += FX(6);
    S.est.horiz.resets++;
    ticks(10);
    CHECK(abs(S.out.target_m[0] - before - FX(6)) < FX(0.1));
    CHECK(abs(S.out.pitch_deg) < FX(1));
}

/* ---------------- commands ---------------- */

static void test_refusals(void)
{
    nav_item_t it = item(20, 0, 1000, 5, 200);

    start(5000, false);                     /* on the ground */
    CHECK_EQ(nav_hold(&S.nav), NAV_ERR_NOT_FLYING);
    CHECK_EQ(nav_rtl(&S.nav), NAV_ERR_NOT_FLYING);
    CHECK_EQ(nav_land(&S.nav), NAV_ERR_NOT_FLYING);
    CHECK_EQ(nav_mission(&S.nav, &it, 1), NAV_ERR_NOT_FLYING);

    start(5000, true);
    S.in.stick_pitch_deg = FX(5);
    ticks(10);
    CHECK_EQ(nav_hold(&S.nav), NAV_ERR_STICKS);
    S.in.stick_pitch_deg = 0;
    S.in.heading_valid = false;
    ticks(300);
    CHECK_EQ(nav_hold(&S.nav), NAV_ERR_HEADING);
    S.in.heading_valid = true;
    S.in.altitude_valid = false;
    ticks(600);
    CHECK_EQ(nav_rtl(&S.nav), NAV_ERR_ALTITUDE);
    S.in.altitude_valid = true;
    S.gps = false;
    ticks(1300);
    CHECK_EQ(nav_hold(&S.nav), NAV_ERR_GPS);
    CHECK_EQ(S.nav.out.mode, NAV_OFF);
    CHECK_EQ(nav_land(&S.nav), NAV_OK);     /* landing needs no GPS */
}

static void test_no_home_no_rtl(void)
{
    start(5000, false);
    S.in.armed = false;
    S.gps = false;
    ticks(3000);
    S.in.armed = true;                      /* armed without GPS */
    S.in.throttle = S.in.stick_throttle = FX(HOVER);
    S.in.accel_g[2] = FX(-1.2);
    ticks(400);
    S.in.accel_g[2] = -FIX16_ONE;
    S.gps = true;
    ticks(4000);
    nav_item_t it = item(20, 0, 1000, 5, 200);
    CHECK(S.out.gps_ok && !S.out.home_ok);
    CHECK_EQ(nav_rtl(&S.nav), NAV_ERR_HOME);
    CHECK_EQ(nav_mission(&S.nav, &it, 1), NAV_ERR_HOME);
    CHECK_EQ(nav_hold(&S.nav), NAV_OK);
}

static void test_bad_items_change_nothing(void)
{
    nav_item_t good = item(30, 0, 1000, 5, 200);
    nav_item_t bad[11];
    nav_item_t many[NAV_MAX_ITEMS + 1];

    for (int i = 0; i < 11; i++) bad[i] = good;
    bad[0].alt_cm = 99;
    bad[1].alt_cm = 12001;
    bad[2].accept_radius_cm = 49;
    bad[3].accept_radius_cm = 5001;
    bad[4].lat_e7 = 900000001;
    bad[5].lon_e7 = INT32_MIN;
    bad[6].lat_e7 = bad[6].lon_e7 = 0;      /* 8600 km away */
    bad[7].lat_e7 += E7_N(2100);
    bad[8].lon_e7 = -LON0;
    bad[9].alt_cm = INT32_MIN;
    bad[10] = item(360, 360, 1000, 5, 200); /* 509 m: RTL could not come back */
    for (unsigned i = 0; i <= NAV_MAX_ITEMS; i++) many[i] = good;

    start(5000, true);
    CHECK_EQ(nav_mission(&S.nav, &good, 1), NAV_OK);
    ticks(500);
    fix16_t target = S.out.target_m[0];
    for (int i = 0; i < 11; i++)
    {
        nav_item_t two[2] = { item(-50, 0, 1000, 5, 200), bad[i] };
        CHECK_EQ(nav_mission(&S.nav, two, 2), NAV_ERR_ITEMS);
    }
    CHECK_EQ(nav_mission(&S.nav, many, NAV_MAX_ITEMS + 1), NAV_ERR_ITEMS);
    CHECK_EQ(nav_mission(&S.nav, many, 0), NAV_ERR_ITEMS);
    CHECK_EQ(nav_mission(&S.nav, NULL, 1), NAV_ERR_ITEMS);
    ticks(500);
    CHECK_EQ(S.out.mode, NAV_MISSION);
    CHECK_EQ(S.out.target_m[0], target);
    CHECK(fabs(D(target) - 30) < 0.2);      /* degrees -> metres */
    CHECK_EQ(nav_mission(&S.nav, many, NAV_MAX_ITEMS), NAV_OK);
}

/* The hold time counts only without a break inside the radius. */
static void test_hold_time_starts_again(void)
{
    nav_item_t it[2] = { item(0, 0, 1000, 5, 200), item(30, 0, 1000, 5, 200) };
    start(5000, true);
    CHECK_EQ(nav_mission(&S.nav, it, 2), NAV_OK);
    ticks(4000);
    CHECK_EQ(S.out.step, NAV_STEP_WAIT);
    CHECK_EQ(S.out.item, 0);
    S.alt = 13;                             /* 3 m too high */
    ticks(500);
    CHECK_EQ(S.out.step, NAV_STEP_FLY);
    S.alt = 10;
    ticks(4500);
    CHECK_EQ(S.out.item, 0);                /* 4 s + 4 s, but not in one piece */
    ticks(1500);
    CHECK_EQ(S.out.item, 1);
}

/* It cannot get there: RTL, and if that is stuck too, land here. */
static void test_stuck_does_not_fly_for_ever(void)
{
    nav_item_t it = item(60, 0, 1000, 5, 200);
    start(5000, true);
    CHECK_EQ(nav_mission(&S.nav, &it, 1), NAV_OK);
    ticks(120000);
    CHECK_EQ(S.out.mode, NAV_MISSION);
    ticks(10000);
    CHECK_EQ(S.out.mode, NAV_RTL);
    CHECK_EQ(S.out.fault, NAV_FAULT_SLOW);
    ticks(80000);
    CHECK_EQ(S.out.mode, NAV_LAND);
}

static void test_rtl_steps(void)
{
    start(5000, true);
    move_to(40, 0);
    CHECK_EQ(nav_rtl(&S.nav), NAV_OK);
    ticks(5000);
    CHECK_EQ(S.out.step, NAV_STEP_CLIMB);
    CHECK_EQ(S.out.target_alt_cm, 92000 + 1500);
    CHECK(fabs(D(S.out.target_m[0]) - 40) < 0.5);       /* straight up first */
    CHECK(S.out.throttle > FX(HOVER * 1.05));
    S.alt = 14.5;
    ticks(100);
    CHECK_EQ(S.out.step, NAV_STEP_FLY);
    CHECK(fabs(D(S.out.target_m[0])) < 0.5);

    start(5000, true);                      /* already higher: do not come down */
    S.alt = 40;
    ticks(3000);
    CHECK_EQ(nav_rtl(&S.nav), NAV_OK);
    ticks(10);
    CHECK_EQ(S.out.target_alt_cm, 92000 + 4000);
}

/* Home is where it was armed, not where pos_est got its first fix. */
static void test_home_is_the_arming_place(void)
{
    start(5000, false);
    S.in.armed = false;
    move_to(12, -7);
    S.in.armed = true;
    ticks(100);
    S.in.throttle = S.in.stick_throttle = FX(HOVER);
    S.in.accel_g[2] = FX(-1.2);
    ticks(400);
    S.in.accel_g[2] = -FIX16_ONE;
    S.alt = 20;
    move_to(40, 0);
    CHECK_EQ(nav_rtl(&S.nav), NAV_OK);
    ticks(100);
    CHECK_EQ(S.out.step, NAV_STEP_FLY);
    CHECK(fabs(D(S.out.target_m[0]) - 12) < 0.5);
    CHECK(fabs(D(S.out.target_m[1]) + 7) < 0.5);
}

/* Landing on a hill 30 m above home: it stops sinking far above 10 m. */
static void test_ground_higher_than_home(void)
{
    start(5000, true);
    S.alt = 30;
    ticks(3000);
    CHECK_EQ(nav_land(&S.nav), NAV_OK);
    ticks(1000);
    CHECK_EQ(S.out.step, NAV_STEP_DOWN);
    ticks(5000);
    CHECK(S.out.step == NAV_STEP_TOUCHDOWN || S.out.step == NAV_STEP_LANDED);
    ticks(15000);
    CHECK(S.out.stop_motors);
    CHECK_EQ(S.out.throttle, 0);
}

static void test_disarm_ends_everything(void)
{
    start(5000, true);
    CHECK_EQ(nav_hold(&S.nav), NAV_OK);
    ticks(1000);
    S.in.armed = false;
    ticks(10);
    CHECK_EQ(S.out.mode, NAV_OFF);
    CHECK(!S.out.use_attitude && !S.out.use_throttle && !S.out.home_ok);
    CHECK_EQ(nav_hold(&S.nav), NAV_ERR_NOT_FLYING);
}

/* ---------------- clock and garbage ---------------- */

static void test_clock_wraps(void)
{
    /* the 32-bit ms clock wraps 2 s after the command */
    nav_item_t it = item(60, 0, 1000, 5, 200);
    start(UINT32_MAX - 9500U, true);
    CHECK_EQ(nav_mission(&S.nav, &it, 1), NAV_OK);
    ticks(10000);
    CHECK(S.ms < 100000);
    CHECK_EQ(S.out.mode, NAV_MISSION);
    CHECK_EQ(S.out.fault, NAV_FAULT_NONE);
    CHECK(lose(GPS) <= 1210);
}

static uint32_t rnd(void)
{
    static uint32_t x = 2463534242U;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return x;
}

/* Any numbers: no overflow (UBSan), and the outputs stay inside their limits. */
static void test_garbage(void)
{
    uint32_t flying = 0;
    start(5000, true);
    for (int i = 0; i < 300000; i++)
    {
        if (i % 500 == 0)
        {
            start(rnd(), true);
            nav_item_t it[2] = { item(60, 0, 1000, 1, 200), item(0, 60, 1000, 1, 200) };
            switch (rnd() % 4)
            {
            case 0: (void)nav_hold(&S.nav); break;
            case 1: (void)nav_mission(&S.nav, it, 2); break;
            case 2: (void)nav_rtl(&S.nav); break;
            default: (void)nav_land(&S.nav); break;
            }
        }
        if (rnd() % 100 == 0)
        {
            fix16_t *v[] = { &S.in.heading_deg, &S.in.climb_cm_s, &S.in.accel_g[0], &S.in.accel_g[1],
                             &S.in.accel_g[2], &S.in.gyro_dps[0], &S.in.roll_deg, &S.in.pitch_deg,
                             &S.in.throttle, &S.in.stick_throttle };
            *v[rnd() % 10] = (rnd() & 1) ? (fix16_t)rnd() : (rnd() & 1) ? INT32_MIN : INT32_MAX;
        }
        if (rnd() % 400 == 0) S.in.altitude_cm = (int32_t)rnd();
        S.ms += 10;
        S.in.now_ms = S.in.heading_ms = S.ms;
        if (rnd() % 5 == 0) S.in.altitude_ms = S.ms;
        pos_est_input_t p = { .accel_mg = { 0, 0, -1000 }, .att_valid = true, .att_ms = S.ms,
                              .heading_deg = S.in.heading_deg, .heading_valid = true, .heading_ms = S.ms };
        pos_est_predict(&S.est, &p, 10000, S.ms);
        S.est.horiz.last_good_ms = S.ms;
        if (rnd() % 100 == 0)
            for (int k = 0; k < 2; k++)
            {
                S.est.pos_q32[k] = (int64_t)(int32_t)rnd() * 53687;
                S.est.vel_q32[k] = (int64_t)(int32_t)rnd() * 171;
            }
        nav_update(&S.nav, &S.in, &S.out);
        if (S.out.use_attitude) flying++;
        CHECK(abs(S.out.roll_deg) <= F16(15.0) && abs(S.out.pitch_deg) <= F16(15.0));
        CHECK(S.out.throttle >= 0 && S.out.throttle <= FIX16_ONE);
    }
    CHECK(flying > 50000);                  /* it was not switched off all the time */
}

int main(void)
{
    RUN(test_leans_towards_the_waypoint);
    RUN(test_signs_by_hand);
    RUN(test_lean_limit);
    RUN(test_pilot_takes_over);
    RUN(test_throttle_comes_back_without_a_jump);
    RUN(test_low_stick_is_met_from_below);
    RUN(test_link_loss);
    RUN(test_link_loss_flies_home);
    RUN(test_link_loss_by_hand_is_not_navs);
    RUN(test_link_loss_without_rtl_goes_down);
    RUN(test_link_loss_lets_rtl_and_landing_go_on);
    RUN(test_radio_back);
    RUN(test_mode_switch);
    RUN(test_no_link_no_hold);
    RUN(test_rtl_time_limit);
    RUN(test_rtl_distance_limit);
    RUN(test_old_data_is_never_used);
    RUN(test_sensor_back_does_not_restart_the_mission);
    RUN(test_reset_moves_the_hold_target);
    RUN(test_no_wind_up_at_the_limit);
    RUN(test_a_lean_is_not_a_climb);
    RUN(test_refusals);
    RUN(test_no_home_no_rtl);
    RUN(test_bad_items_change_nothing);
    RUN(test_hold_time_starts_again);
    RUN(test_stuck_does_not_fly_for_ever);
    RUN(test_rtl_steps);
    RUN(test_home_is_the_arming_place);
    RUN(test_ground_higher_than_home);
    RUN(test_disarm_ends_everything);
    RUN(test_clock_wraps);
    RUN(test_garbage);
    TEST_MAIN_END();
}
