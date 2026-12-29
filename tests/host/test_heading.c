/***********************************************************************************
 * FILE ID         : test_heading.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of control/heading.c with a simulated drone and field
 *
 * The truth is computed here in double precision with its own rotation matrix
 * (integrated from the body rates), so a sign error in heading.c cannot hide
 * in shared code.  The compass is simulated as it is read on the board: 20 Hz,
 * 3 mG steps, and each sample shows the field of 47 ms before.
 ***********************************************************************************/
#include "test.h"
#include "heading.h"

#include <math.h>

#define RAD     (3.14159265358979323846 / 180.0)
#define FIELD   450.0           /* mG */
#define DELAY   47              /* ms */

/* --- simulated drone ----------------------------------------------------- */
typedef struct
{
    double   R[3][3];           /* body -> true NED */
    double   w[3];              /* deg/s, body */
    double   gyro_bias[3];
    double   decl, dip, field;  /* the real field at this place */
    double   hard[3], soft[3];  /* sensor = truth / soft + hard */
    double   motor[3];          /* disturbance, body, mG */
    double   noise;             /* mG, 1 sigma */
    int      flip_z;            /* wrong axis mapping */
    int      mag_off;           /* no new samples */
    int      att_off;
    double   past_R[64][3][3];
    uint32_t tick, ms0;
    int32_t  mag[3];
    uint32_t mag_ms;
    int      used[HEADING_MAG_RESULTS];
    double   worst;             /* largest error while valid */
    heading_input_t in;
    heading_cfg_t cfg;
    heading_t h;
} sim_t;

static sim_t S;

static uint32_t now_ms(void) { return S.ms0 + S.tick * 2U; }

static double wrap180(double a)
{
    while (a > 180)   a -= 360;
    while (a <= -180) a += 360;
    return a;
}

static void set_attitude(double roll, double pitch, double yaw)
{
    double cr = cos(roll * RAD),  sr = sin(roll * RAD);
    double cp = cos(pitch * RAD), sp = sin(pitch * RAD);
    double cy = cos(yaw * RAD),   sy = sin(yaw * RAD);
    double R[3][3] = {
        { cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr },
        { sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr },
        { -sp,     cp * sr,                cp * cr },
    };
    memcpy(S.R, R, sizeof(R));
    for (int i = 0; i < 64; i++)
        memcpy(S.past_R[i], R, sizeof(R));
}

static double true_roll(void)  { return atan2(S.R[2][1], S.R[2][2]) / RAD; }
static double true_pitch(void) { return asin(-S.R[2][0]) / RAD; }
static double true_yaw(void)   { return atan2(S.R[1][0], S.R[0][0]) / RAD; }

/* R = R * exp(w dt), Rodrigues */
static void rotate(double dt)
{
    double v[3] = { S.w[0] * RAD * dt, S.w[1] * RAD * dt, S.w[2] * RAD * dt };
    double a = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (a < 1e-12)
        return;
    double x = v[0] / a, y = v[1] / a, z = v[2] / a, c = cos(a), s = sin(a), k = 1 - c;
    double D[3][3] = {
        { c + x * x * k,     x * y * k - z * s, x * z * k + y * s },
        { y * x * k + z * s, c + y * y * k,     y * z * k - x * s },
        { z * x * k - y * s, z * y * k + x * s, c + z * z * k },
    };
    double N[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            N[i][j] = S.R[i][0] * D[0][j] + S.R[i][1] * D[1][j] + S.R[i][2] * D[2][j];
    memcpy(S.R, N, sizeof(N));
}

/* standard normal random number, repeatable */
static uint32_t rand_state = 12345;
static double randn(void)
{
    double sum = 0;
    for (int i = 0; i < 12; i++)
    {
        rand_state = rand_state * 1664525U + 1013904223U;
        sum += (rand_state >> 8) / 16777216.0;
    }
    return sum - 6.0;
}

/* what the sensor shows when the drone has attitude R, in mG */
static void sense(double R[3][3], int32_t out[3])
{
    double ned[3] = {
        S.field * cos(S.dip * RAD) * cos(S.decl * RAD),
        S.field * cos(S.dip * RAD) * sin(S.decl * RAD),
        S.field * sin(S.dip * RAD),
    };
    for (int i = 0; i < 3; i++)
    {
        double b = R[0][i] * ned[0] + R[1][i] * ned[1] + R[2][i] * ned[2];
        b = (b + S.motor[i]) / S.soft[i] + S.hard[i] + S.noise * randn();
        if (i == 2 && S.flip_z)
            b = -b;
        out[i] = 3 * (int32_t)lround(b / 3.0);
    }
}

static fix16_t q16(double v) { return (fix16_t)lround(v * 65536.0); }

/* perfect calibration, correct place, drone level, on the ground, nose north */
static void sim_start(void)
{
    memset(&S, 0, sizeof(S));
    S.field = FIELD;
    S.dip = 60.0;
    S.noise = 2.0;
    S.ms0 = 1000;
    for (int i = 0; i < 3; i++)
        S.soft[i] = 1.0;
    S.cfg.calibrated = true;
    S.cfg.field_mg = (int32_t)FIELD;
    S.cfg.mag_delay_ms = DELAY;
    for (int i = 0; i < 3; i++)
        S.cfg.soft_iron[i] = FIX16_ONE;
    S.in.on_ground = true;
    set_attitude(0, 0, 0);
}

static void sim_init(void)
{
    S.cfg.dip_deg = q16(S.dip);
    S.cfg.declination_deg = q16(S.decl);
    CHECK(heading_init(&S.h, &S.cfg));
}

static heading_output_t get(void)
{
    heading_output_t o;
    heading_get(&S.h, now_ms(), &o);
    return o;
}

static double error(void)
{
    return fabs(wrap180(get().heading_deg / 65536.0 - true_yaw()));
}

static void sim_tick(void)
{
    rotate(0.002);
    S.tick++;
    memcpy(S.past_R[S.tick % 64], S.R, sizeof(S.R));

    for (int i = 0; i < 3; i++)
        S.in.gyro_dps[i] = q16(S.w[i] + S.gyro_bias[i]);
    S.in.roll_deg = q16(true_roll());
    S.in.pitch_deg = q16(true_pitch());
    S.in.att_valid = !S.att_off;
    heading_update(&S.h, &S.in, 2000, now_ms());

    if (S.tick % 25 == 0 && !S.mag_off)
    {
        /* 47 ms ago lies between two ticks: 23 and 24 ago; take the mean */
        int32_t a[3], b[3];
        sense(S.past_R[(S.tick + 64U - 23U) % 64U], a);
        sense(S.past_R[(S.tick + 64U - 24U) % 64U], b);
        for (int i = 0; i < 3; i++)
            S.mag[i] = (a[i] + b[i]) / 2;
        S.mag_ms = now_ms();
    }
    if (S.mag_ms != 0)
    {
        heading_mag_result_t r = heading_mag(&S.h, S.mag, S.mag_ms, now_ms());
        S.used[r]++;
    }
    if (get().valid && error() > S.worst)
        S.worst = error();
}

static void sim_run(double seconds)
{
    int n = (int)lround(seconds * 500);
    for (int i = 0; i < n; i++)
        sim_tick();
}

/* start, settle on the ground, take off */
static void sim_fly(void)
{
    sim_init();
    sim_run(3.0);
    CHECK(get().valid);
    S.in.on_ground = false;
    S.worst = 0;
    memset(S.used, 0, sizeof(S.used));
}

static int bad_samples(void)
{
    return S.used[HEADING_MAG_RANGE] + S.used[HEADING_MAG_TILT] +
           S.used[HEADING_MAG_STRENGTH] + S.used[HEADING_MAG_DIP] +
           S.used[HEADING_MAG_DISAGREES];
}

/* --- direction ----------------------------------------------------------- */

/* Written by hand, no simulator: level, north field only, sensor readings */
static double hand(int32_t x, int32_t y, int32_t z, double decl)
{
    static heading_t h;
    heading_cfg_t c = { .calibrated = true, .soft_iron = { FIX16_ONE, FIX16_ONE, FIX16_ONE },
                        .field_mg = 400, .declination_deg = q16(decl) };
    heading_input_t in = { .att_valid = true, .on_ground = true };
    heading_output_t o;
    int32_t m[3] = { x, y, z };

    CHECK(heading_init(&h, &c));
    for (uint32_t t = 0; t < 1000; t += 2)
    {
        heading_update(&h, &in, 2000, t);
        if (t % 50 == 0)
            (void)heading_mag(&h, m, t, t);
    }
    heading_get(&h, 998, &o);
    CHECK(o.valid);
    return o.heading_deg / 65536.0;
}

static void test_four_directions_by_hand(void)
{
    CHECK(fabs(wrap180(hand(400, 0, 0, 0))) < 0.01);        /* nose north      */
    CHECK(fabs(hand(0, -400, 0, 0) - 90) < 0.01);           /* east: north is  */
    CHECK(fabs(hand(-400, 0, 0, 0) - 180) < 0.01);          /*   on the left   */
    CHECK(fabs(hand(0, 400, 0, 0) - 270) < 0.01);           /* west            */
}

static void test_declination_sign(void)
{
    /* declination +10 (east): magnetic north is 10 deg right of true north */
    CHECK(fabs(hand(400, 0, 0, 10) - 10) < 0.01);
    CHECK(fabs(hand(400, 0, 0, -10) - 350) < 0.01);
    CHECK(fabs(hand(0, -400, 0, -100) - 350) < 0.01);
}

static void test_tilt_all_round(void)
{
    static const double dips[] = { -60, 0, 10, 60, 70 };
    for (int d = 0; d < 5; d++)
        for (int yaw = -180; yaw < 180; yaw += 45)
            for (int k = 0; k < 6; k++)
            {
                static const double tilt[6][2] = {
                    { 30, 0 }, { -30, 0 }, { 0, 30 }, { 0, -30 }, { 40, -20 }, { -25, 35 } };
                sim_start();
                S.noise = 0;
                S.dip = dips[d];
                S.decl = 12;
                set_attitude(tilt[k][0], tilt[k][1], yaw);
                sim_init();
                sim_run(2.0);
                CHECK(get().valid);
                CHECK(error() < 1.0);
            }
}

/* --- motion -------------------------------------------------------------- */

static void test_turn_level(void)
{
    sim_start();
    sim_fly();
    S.w[2] = 90;
    sim_run(20);
    CHECK_EQ(bad_samples(), 0);
    CHECK(get().valid);
    CHECK(S.worst < 2.0);
    printf("     90 deg/s, level: worst %.2f deg\n", S.worst);
}

/* The compass delay matters: without it the same turn is 4 deg wrong. */
static void test_delay_is_needed(void)
{
    sim_start();
    S.cfg.mag_delay_ms = 0;
    sim_fly();
    S.w[2] = 90;
    sim_run(20);
    CHECK(error() > 3.0);
}

static void test_turn_tilted(void)
{
    sim_start();
    S.decl = -8;
    set_attitude(25, 10, 100);
    sim_fly();
    /* turn about the vertical while tilted: all three gyros see it */
    for (int i = 0; i < 20 * 500; i++)
    {
        for (int j = 0; j < 3; j++)
            S.w[j] = 60 * S.R[2][j];
        sim_tick();
    }
    CHECK_EQ(bad_samples(), 0);
    CHECK(S.worst < 2.0);
    printf("     60 deg/s, tilted 25/10: worst %.2f deg\n", S.worst);
}

static void test_wobble(void)
{
    sim_start();
    sim_fly();
    for (int i = 0; i < 30 * 500; i++)
    {
        double t = i * 0.002;
        S.w[0] = 100 * cos(5 * t);
        S.w[1] = 80 * cos(4 * t + 1);
        S.w[2] = 60 * sin(0.7 * t);
        sim_tick();
    }
    CHECK(get().valid);
    CHECK(S.worst < 3.0);
    printf("     wobble 100/80/60 deg/s: worst %.2f deg\n", S.worst);
}

static void test_gyro_bias(void)
{
    sim_start();
    S.gyro_bias[2] = 1.0;
    sim_fly();
    sim_run(60);
    CHECK(get().valid);
    CHECK(S.worst < 2.0);               /* 1 deg/s x 0.8 s, plus noise */
    CHECK(error() > 0.3);
}

static void test_smooth(void)
{
    /* 10 mG noise is 2.5 deg on each sample; the output must be calmer */
    double sum = 0;
    sim_start();
    S.noise = 10;
    sim_fly();
    sim_run(5);
    for (int i = 0; i < 10000; i++)
    {
        sim_tick();
        sum += error() * error();
    }
    CHECK(sqrt(sum / 10000) < 1.0);
    CHECK(S.worst < 3.0);
}

/* --- calibration values -------------------------------------------------- */

static void test_hard_and_soft_iron_used(void)
{
    sim_start();
    static const double hard[3] = { 300, -210, 90 }, soft[3] = { 1.15, 0.9, 1.0 };
    for (int i = 0; i < 3; i++)
    {
        S.hard[i] = hard[i];
        S.soft[i] = soft[i];
        S.cfg.hard_iron_mg[i] = (int32_t)hard[i];
        S.cfg.soft_iron[i] = q16(soft[i]);
    }
    set_attitude(10, -10, 200);
    sim_fly();
    S.w[2] = 45;
    sim_run(16);
    CHECK_EQ(bad_samples(), 0);
    CHECK(S.worst < 2.0);
}

static void expect_never_valid(void)
{
    CHECK(!heading_init(&S.h, &S.cfg));
    sim_run(3);
    CHECK(!get().valid);
    CHECK_EQ(S.used[HEADING_MAG_USED], 0);
}

static void test_bad_config_never_valid(void)
{
    sim_start(); S.cfg.dip_deg = q16(60); S.cfg.calibrated = false; expect_never_valid();
    sim_start(); S.cfg.dip_deg = q16(60); S.cfg.field_mg = 0; expect_never_valid();
    sim_start(); S.cfg.dip_deg = q16(60); S.cfg.soft_iron[1] = 0; expect_never_valid();
    sim_start(); S.cfg.dip_deg = q16(60); S.cfg.hard_iron_mg[2] = INT32_MIN; expect_never_valid();
    sim_start(); S.cfg.dip_deg = q16(60); S.cfg.mag_delay_ms = 1000; expect_never_valid();
    sim_start(); S.dip = 88; S.cfg.dip_deg = q16(88); expect_never_valid();
    sim_start(); memset(&S.cfg, 0, sizeof(S.cfg)); expect_never_valid();
}

/* --- bad magnetic readings ------------------------------------------------ */

static void test_motor_interference_strong(void)
{
    /* throttle up: the wires add 200 mG sideways.  Whatever the gates let
     * through, the heading may not follow it, and it must end invalid. */
    sim_start();
    S.dip = 20;
    sim_fly();
    S.motor[1] = 200;
    sim_run(4);
    CHECK(get().valid);
    CHECK(get().coasting);
    CHECK(S.worst < 2.0);
    sim_run(60);
    CHECK(!get().valid);                /* and no restart in the air */
    CHECK(S.worst < 2.0);
    CHECK_EQ(S.used[HEADING_MAG_USED], 0);
}

static void test_interference_ends(void)
{
    sim_start();
    sim_fly();
    uint8_t resets = get().resets;
    S.motor[0] = 250; S.motor[2] = -200;
    sim_run(3);
    CHECK(get().coasting);
    S.motor[0] = S.motor[2] = 0;
    sim_run(1);
    CHECK(get().valid && !get().coasting);

    S.motor[0] = 250; S.motor[2] = -200;
    sim_run(10);
    CHECK(!get().valid);
    S.motor[0] = S.motor[2] = 0;        /* fits the gyro again: may return */
    sim_run(2);
    CHECK(get().valid);
    CHECK_EQ(get().resets, resets + 1);
    CHECK(S.worst < 2.0);
}

/* The result code says why. */
static void test_reject_reasons(void)
{
    sim_start(); sim_fly(); S.motor[2] = 200; sim_run(1);      /* along the field */
    CHECK(S.used[HEADING_MAG_STRENGTH] >= 18);

    /* same strength, wrong direction: only the dip can show it */
    sim_start(); sim_fly();
    S.motor[0] = FIELD * (cos(30 * RAD) - cos(60 * RAD));
    S.motor[2] = FIELD * (sin(30 * RAD) - sin(60 * RAD));
    sim_run(1);
    CHECK(S.used[HEADING_MAG_DIP] >= 18);

    /* same strength and dip, turned by 25 deg: only the gyro can show it */
    sim_start(); sim_fly();
    S.motor[0] = FIELD * cos(60 * RAD) * (cos(25 * RAD) - 1);
    S.motor[1] = FIELD * cos(60 * RAD) * sin(25 * RAD);
    sim_run(1);
    CHECK(S.used[HEADING_MAG_DISAGREES] >= 18);
}

/* KNOWN LIMIT, written down as a test: small and steady is not detected. */
static void test_small_steady_interference_is_followed(void)
{
    sim_start();
    sim_fly();
    S.motor[1] = 40;                    /* 10 deg at 225 mG horizontal */
    sim_run(20);
    CHECK(get().valid);
    CHECK_EQ(bad_samples(), 0);
    CHECK(error() > 8 && error() < 12);
}

static void test_garbage_values(void)
{
    static const int32_t bad[5][3] = {
        { 0, 0, 0 }, { INT32_MAX, INT32_MIN, INT32_MAX }, { INT32_MIN, 0, 0 },
        { 98301, 98301, 98301 }, { 9000, 0, 0 } };
    sim_start();
    sim_fly();
    S.mag_off = 1;
    for (int k = 0; k < 5; k++)
    {
        sim_run(0.05);
        CHECK_EQ(heading_mag(&S.h, bad[k], now_ms(), now_ms()), HEADING_MAG_RANGE);
    }
    CHECK(S.worst < 2.0);
}

static void test_wrong_z_sign_is_caught(void)
{
    /* The IST8310's axes are left-handed.  Mapped without a flip, z is wrong. */
    sim_start();
    S.flip_z = 1;
    sim_init();
    sim_run(5);
    CHECK(!get().valid);
    CHECK(S.used[HEADING_MAG_DIP] > 90);

    /* near the magnetic equator it only shows when tilted */
    sim_start();
    S.flip_z = 1;
    S.dip = 2;
    set_attitude(0, 20, 0);
    sim_init();
    sim_run(5);
    CHECK(!get().valid);
}

static void test_tilt_limit(void)
{
    sim_start();
    sim_fly();
    S.w[0] = 120; sim_run(0.5); S.w[0] = 0;     /* 60 deg of roll */
    memset(S.used, 0, sizeof(S.used));
    sim_run(1);
    CHECK_EQ(S.used[HEADING_MAG_USED], 0);      /* all measured at 60 deg */
    CHECK(get().valid && get().coasting);
    CHECK(S.worst < 2.0);
}

/* --- missing data -------------------------------------------------------- */

static void test_no_compass_at_all(void)
{
    sim_start();
    S.mag_off = 1;
    sim_init();
    sim_run(5);
    CHECK(!get().valid);
    CHECK_EQ(get().mag_age_ms, UINT32_MAX);
}

static void test_compass_stops(void)
{
    sim_start();
    sim_fly();
    S.w[2] = 30;
    S.mag_off = 1;
    sim_run(0.3);
    CHECK(get().valid && !get().coasting);
    sim_run(4.2);
    CHECK(get().valid && get().coasting);       /* turning on the gyro alone */
    CHECK(S.worst < 2.0);
    sim_run(1.0);
    CHECK(!get().valid);
    S.mag_off = 0;
    sim_run(2.0);
    CHECK(get().valid && !get().coasting);
    CHECK(S.worst < 2.0);
}

static void test_old_and_repeated_samples(void)
{
    sim_start();
    sim_fly();
    S.mag_off = 1;
    sim_run(0.2);
    CHECK_EQ(heading_mag(&S.h, S.mag, S.mag_ms, now_ms()), HEADING_MAG_DUPLICATE);
    CHECK_EQ(heading_mag(&S.h, S.mag, now_ms() - 60, now_ms()), HEADING_MAG_STALE);
    CHECK_EQ(heading_mag(&S.h, S.mag, now_ms() + 500, now_ms()), HEADING_MAG_STALE);
    CHECK_EQ(heading_mag(&S.h, S.mag, now_ms(), now_ms()), HEADING_MAG_USED);
}

static void test_attitude_missing(void)
{
    sim_start();
    sim_fly();
    S.w[2] = 60;
    S.att_off = 1; sim_run(0.05); S.att_off = 0;    /* short: catch up */
    sim_run(0.1);
    CHECK(get().valid);
    CHECK(S.worst < 4.0);                           /* 3 deg during the gap */
    CHECK(error() < 2.0);

    S.att_off = 1; sim_run(0.2); S.att_off = 0;     /* long: yaw is unknown */
    sim_run(5);
    CHECK(!get().valid);                            /* in the air: stays off */
    S.in.on_ground = true;
    sim_run(2);
    CHECK(get().valid);
    CHECK(error() < 2.0);
}

static void test_update_stops(void)
{
    heading_output_t o;
    sim_start();
    sim_fly();
    heading_get(&S.h, now_ms() + 90, &o);
    CHECK(o.valid);
    heading_get(&S.h, now_ms() + 200, &o);
    CHECK(!o.valid);
    CHECK_EQ(heading_mag(&S.h, S.mag, now_ms() + 200, now_ms() + 200), HEADING_MAG_NOT_READY);
    heading_update(&S.h, &S.in, 200000, now_ms() + 200);    /* loop stalled */
    heading_get(&S.h, now_ms() + 200, &o);
    CHECK(!o.valid);
}

/* The flight loop restarts after a pause with a normal dt.  The clock tells. */
static void test_pause_hidden_by_dt(void)
{
    heading_output_t o;
    sim_start();
    sim_fly();
    heading_update(&S.h, &S.in, 2000, now_ms() + 3000);
    heading_get(&S.h, now_ms() + 3000, &o);
    CHECK(!o.valid);
}

static void test_first_start_only_on_ground(void)
{
    sim_start();
    S.in.on_ground = false;
    sim_init();
    sim_run(5);
    CHECK(!get().valid);
    S.in.on_ground = true;
    sim_run(1);
    CHECK(get().valid);
}

static void test_moved_reference_on_ground(void)
{
    /* started next to iron, carried away: on the ground it starts again */
    sim_start();
    S.motor[0] = -14;                   /* strength and dip still pass */
    S.motor[1] = 78;
    sim_init();
    sim_run(3);
    CHECK(get().valid);
    CHECK(error() > 15);
    S.motor[0] = S.motor[1] = 0;
    sim_run(8);
    CHECK(get().valid);
    CHECK(error() < 2.0);
    CHECK_EQ(get().resets, 2);
}

static void test_clock_wrap(void)
{
    sim_start();
    S.ms0 = UINT32_MAX - 4000U;         /* wraps 1 s after take-off */
    sim_fly();
    S.w[2] = 90;
    sim_run(10);
    CHECK(get().valid);
    CHECK_EQ(bad_samples(), 0);
    CHECK(S.worst < 2.0);
}

/* --- calibration routine -------------------------------------------------- */

/* Tumble the drone; polar = how close to the z axis the turns come (0..1) */
static void tumble(heading_cal_t *c, double reach)
{
    for (int i = 0; i < 1200; i++)
    {
        /* spiral over the whole sphere of directions */
        double z = (1 - 2 * (i + 0.5) / 1200) * reach;
        double a = i * 2.399963, r = sqrt(1 - z * z);
        double f[3] = { r * cos(a), r * sin(a), z };
        int32_t m[3];
        for (int k = 0; k < 3; k++)
            m[k] = 3 * (int32_t)lround((S.field * f[k] / S.soft[k] + S.hard[k] +
                                        S.noise * randn()) / 3.0);
        heading_cal_add(c, m);
    }
}

static void test_calibration(void)
{
    heading_cal_t c;
    static const double hard[3] = { 300, -210, 90 }, soft[3] = { 1.15, 0.9, 1.05 };

    sim_start();
    memcpy(S.hard, hard, sizeof(hard));
    memcpy(S.soft, soft, sizeof(soft));
    S.decl = 5;
    memset(&S.cfg, 0, sizeof(S.cfg));
    S.cfg.mag_delay_ms = DELAY;

    heading_cal_start(&c, (int32_t)FIELD);
    tumble(&c, 1.0);
    CHECK_EQ(heading_cal_finish(&c, &S.cfg), HEADING_CAL_FEW_SAMPLES);  /* no check yet */
    CHECK(!S.cfg.calibrated);
    CHECK_EQ(heading_cal_solve(&c), HEADING_CAL_RUNNING);
    tumble(&c, 1.0);
    CHECK_EQ(heading_cal_finish(&c, &S.cfg), HEADING_CAL_OK);
    CHECK(S.cfg.calibrated);
    for (int i = 0; i < 3; i++)
    {
        CHECK(fabs(S.cfg.hard_iron_mg[i] - hard[i]) < 10);
        CHECK(fabs(S.cfg.soft_iron[i] / 65536.0 - soft[i]) < 0.03);
    }

    /* and the result gives a good heading */
    set_attitude(15, -10, 30);
    sim_fly();
    S.w[2] = 45;
    sim_run(16);
    CHECK_EQ(bad_samples(), 0);
    CHECK(S.worst < 5.0);
    printf("     after calibration: worst %.2f deg\n", S.worst);
}

static void test_calibration_refused(void)
{
    heading_cal_t c;
    int32_t up[3] = { 0, 0, (int32_t)FIELD };
    sim_start();
    memset(&S.cfg, 0, sizeof(S.cfg));

    heading_cal_start(&c, (int32_t)FIELD);                  /* too short */
    for (int i = 0; i < 100; i++) heading_cal_add(&c, up);
    CHECK_EQ(heading_cal_solve(&c), HEADING_CAL_FEW_SAMPLES);

    heading_cal_start(&c, (int32_t)FIELD);                  /* only turned flat */
    tumble(&c, 0.4);
    CHECK_EQ(heading_cal_solve(&c), HEADING_CAL_RADIUS);

    heading_cal_start(&c, 0);                               /* no field given */
    tumble(&c, 1.0);
    CHECK_EQ(heading_cal_solve(&c), HEADING_CAL_RADIUS);

    heading_cal_start(&c, (int32_t)FIELD);                  /* pass 2 not turned */
    tumble(&c, 1.0);
    CHECK_EQ(heading_cal_solve(&c), HEADING_CAL_RUNNING);
    for (int i = 0; i < 300; i++) heading_cal_add(&c, up);
    CHECK_EQ(heading_cal_finish(&c, &S.cfg), HEADING_CAL_SIDES);

    heading_cal_start(&c, (int32_t)FIELD);                  /* iron came near */
    tumble(&c, 1.0);
    CHECK_EQ(heading_cal_solve(&c), HEADING_CAL_RUNNING);
    S.hard[0] = 80;
    tumble(&c, 1.0);
    CHECK_EQ(heading_cal_finish(&c, &S.cfg), HEADING_CAL_UNEVEN);
    CHECK(!S.cfg.calibrated);
}

/* One side never reached in pass 1: the middle is wrong.  Pass 2 sees it. */
static void test_calibration_incomplete_turn(void)
{
    heading_cal_t c;
    sim_start();
    memset(&S.cfg, 0, sizeof(S.cfg));
    heading_cal_start(&c, (int32_t)FIELD);
    for (int i = 0; i < 1200; i++)
    {
        double z = 1 - 1.6 * (i + 0.5) / 1200;              /* +1 .. -0.6 */
        double a = i * 2.399963, r = sqrt(1 - z * z);
        int32_t m[3] = { (int32_t)(FIELD * r * cos(a)), (int32_t)(FIELD * r * sin(a)),
                         (int32_t)(FIELD * z) };
        heading_cal_add(&c, m);
    }
    CHECK_EQ(heading_cal_solve(&c), HEADING_CAL_RUNNING);
    CHECK(c.hard_iron_mg[2] > 80);                          /* wrong by 90 mG */
    tumble(&c, 1.0);
    CHECK_EQ(heading_cal_finish(&c, &S.cfg), HEADING_CAL_UNEVEN);
}

/* --- any input at all: no overflow (sanitizers), no valid nonsense -------- */
static void test_random_input(void)
{
    uint32_t t = 0;
    sim_start();
    sim_init();
    for (int i = 0; i < 200000; i++)
    {
        int32_t m[3];
        uint32_t dt = (rand_state >> 7) % 4000U;
        for (int k = 0; k < 3; k++)
        {
            (void)randn();
            S.in.gyro_dps[k] = (fix16_t)rand_state;
            (void)randn();
            m[k] = (int32_t)rand_state >> ((rand_state & 3U) * 7U);
        }
        S.in.roll_deg = (fix16_t)((int64_t)(int32_t)(rand_state * 7U) * 180 / 32768);
        S.in.pitch_deg = (fix16_t)((int64_t)(int32_t)(rand_state * 13U) * 90 / 32768);
        S.in.att_valid = (rand_state & 0xF00U) != 0;
        S.in.on_ground = (rand_state & 0x10000U) != 0;
        t += dt / 1000U;
        heading_update(&S.h, &S.in, dt, t);
        (void)heading_mag(&S.h, m, t, t);
        heading_output_t o;
        heading_get(&S.h, t, &o);
        if (o.heading_deg < 0 || o.heading_deg >= F16(360.0))
        {
            CHECK(!"heading outside 0..360");
            return;
        }
    }
}

int main(void)
{
    RUN(test_four_directions_by_hand);
    RUN(test_declination_sign);
    RUN(test_tilt_all_round);
    RUN(test_turn_level);
    RUN(test_delay_is_needed);
    RUN(test_turn_tilted);
    RUN(test_wobble);
    RUN(test_gyro_bias);
    RUN(test_smooth);
    RUN(test_hard_and_soft_iron_used);
    RUN(test_bad_config_never_valid);
    RUN(test_motor_interference_strong);
    RUN(test_interference_ends);
    RUN(test_reject_reasons);
    RUN(test_small_steady_interference_is_followed);
    RUN(test_garbage_values);
    RUN(test_wrong_z_sign_is_caught);
    RUN(test_tilt_limit);
    RUN(test_no_compass_at_all);
    RUN(test_compass_stops);
    RUN(test_old_and_repeated_samples);
    RUN(test_attitude_missing);
    RUN(test_update_stops);
    RUN(test_pause_hidden_by_dt);
    RUN(test_first_start_only_on_ground);
    RUN(test_moved_reference_on_ground);
    RUN(test_clock_wrap);
    RUN(test_calibration);
    RUN(test_calibration_refused);
    RUN(test_calibration_incomplete_turn);
    RUN(test_random_input);
    TEST_MAIN_END();
}
