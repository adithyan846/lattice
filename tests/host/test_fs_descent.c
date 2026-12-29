/***********************************************************************************
 * FILE ID         : test_fs_descent.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of control/fs_descent.c (descent after a lost radio
 *                   link: throttle, touchdown rule, limits, handing back)
 ***********************************************************************************/
#include "test.h"
#include "fs_descent.h"

#define DT      F16(0.002)
#define HOVER   F16(0.40)

static fs_descent_t fd;
static fs_descent_input_t in;

/* One tick of input: thrust/weight reading, climb rate, a barometer sample
 * every 44 ms. */
static void feel(fix16_t lift, fix16_t vs)
{
    in.now_ms += 2;
    in.accel_g[2] = -lift;
    in.vs_cm_s = vs;
    in.baro_new = in.baro_fresh && in.now_ms % 44U == 0;
}

/* Fly normally for ms: a drone that hovers at `hover`, at this throttle. */
static fix16_t speed;
static void fly(fix16_t hover, fix16_t throttle, uint32_t ms)
{
    fix16_t lift = fix16_div(throttle, hover);
    for (uint32_t t = 0; t < ms; t += 2)
    {
        speed += fix16_mul(fix16_mul(lift - FIX16_ONE, F16(980.7)), DT);
        feel(lift, speed);
        in.throttle = throttle;
        fs_descent_learn(&fd, &in);
    }
}

/* On the ground: 1 g whatever the throttle. */
static void sit(fix16_t throttle, uint32_t ms)
{
    speed = 0;
    for (uint32_t t = 0; t < ms; t += 2)
    {
        feel(FIX16_ONE, 0);
        in.throttle = throttle;
        fs_descent_learn(&fd, &in);
    }
}

static void prepare(void)
{
    fs_descent_init(&fd);
    in = (fs_descent_input_t){
        .now_ms = 1000, .dt_s = DT, .baro_fresh = true,
        .vel_p = F16(0.0009), .vel_i = F16(0.0002),
    };
    sit(0, 1000);
}

/* Took off, hovers at 0.40, descends as asked, then the link is lost. */
static void start(bool baro, fix16_t throttle)
{
    prepare();
    fly(HOVER, F16(0.44), 300);
    fly(HOVER, F16(0.36), 300);
    fly(HOVER, F16(0.36), 510);
    feel(FIX16_ONE, F16(-50.0));
    fd.up_cm_s = F16(-50.0);
    in.baro_fresh = baro;
    fs_descent_start(&fd, in.now_ms, throttle, in.vs_cm_s, baro);
}

/* Run for ms (2 ms ticks) with the inputs as they are; stops on a disarm. */
static fs_descent_result_t run(uint32_t ms)
{
    fs_descent_result_t r = FS_DESCENT_RUNNING;
    for (uint32_t t = 0; t < ms && r == FS_DESCENT_RUNNING; t += 2)
    {
        feel(-in.accel_g[2], in.vs_cm_s);
        r = fs_descent_update(&fd, &in);
    }
    return r;
}

/* Hold this climb rate whatever the throttle does; the accelerometer still
 * reads the thrust. */
static void run_at(fix16_t vs, uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += 2)
    {
        feel(fix16_div(fs_descent_throttle(&fd), HOVER), vs);
        fd.up_cm_s = vs;
        CHECK_EQ(fs_descent_update(&fd, &in), FS_DESCENT_RUNNING);
    }
}

static void test_off_does_nothing(void)
{
    fs_descent_init(&fd);
    in = (fs_descent_input_t){ .roll_deg = F16(90.0) };
    CHECK(!fs_descent_active(&fd));
    CHECK_EQ(fs_descent_update(&fd, &in), FS_DESCENT_RUNNING);
}

static void test_no_step_at_start(void)
{
    const fix16_t from[] = { F16(0.10), F16(0.40), F16(0.90) };
    for (int baro = 0; baro < 2; baro++)
        for (int k = 0; k < 3; k++)
        {
            start(baro, from[k]);
            fix16_t prev = from[k];
            CHECK_EQ(fs_descent_throttle(&fd), prev);
            for (int i = 0; i < 2000; i++)
            {
                run(2);
                fix16_t now = fs_descent_throttle(&fd);
                CHECK(now - prev <= F16(0.0011) && prev - now <= F16(0.0011));
                prev = now;
            }
        }
}

static fix16_t q16_of(int64_t q) { return (fix16_t)(q / 65536); }

static bool near(int64_t q, fix16_t want, fix16_t tol)
{
    return q / 65536 >= want - tol && q / 65536 <= want + tol;
}

/* Any drone, any takeoff: found within 0.3 s of leaving the ground, whatever
 * the throttle was while it still stood there. */
static void test_hover_is_measured(void)
{
    const fix16_t hover[] = { F16(0.15), F16(0.20), F16(0.33), F16(0.50), F16(0.70) };
    for (int k = 0; k < 5; k++)
    {
        fix16_t h = hover[k];
        prepare();
        sit(fix16_mul(h, F16(0.9)), 10000);
        CHECK(!fs_descent_flying(&fd));
        CHECK(near(fd.hover_q32, fix16_mul(h, F16(0.9)), F16(0.001)));
        fly(h, fix16_mul(h, F16(1.4)), 300);
        CHECK(fs_descent_flying(&fd));
        CHECK(near(fd.hover_q32, h, F16(0.01)));
        fly(h, h, 5000);
        CHECK(near(fd.hover_q32, h, F16(0.01)));
        sit(0, 10);                                     /* landed, throttle down */
        CHECK(!fs_descent_flying(&fd));
    }
}

/* So gentle that the accelerometer shows nothing: the height does. */
static void test_gentle_takeoff_is_noticed(void)
{
    prepare();
    fly(HOVER, F16(0.41), 1000);
    CHECK(!fs_descent_flying(&fd));
    in.altitude_cm = 110;
    fly(HOVER, F16(0.40), 200);
    CHECK(fs_descent_flying(&fd));
}

static void test_a_knock_is_not_a_takeoff(void)
{
    prepare();
    for (int i = 0; i < 20; i++)
    {
        sit(F16(0.20), 100);
        fly(HOVER, F16(0.60), 80);                      /* 1.5 g for 80 ms */
        CHECK(!fs_descent_flying(&fd));
    }
}

/* An accelerometer that reads 4% wrong is found out on the ground. */
static void test_accelerometer_error(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        prepare();
        for (int i = 0; i < 1500; i++)
        {
            feel(FIX16_ONE + sign * F16(0.04), 0);
            in.throttle = 0;
            fs_descent_learn(&fd, &in);
        }
        CHECK(near((int64_t)fd.acc_err * 65536, sign * F16(39.2), F16(2.0)));
    }
}

/* Leaning at a constant height: no climb, although body z reads more than 1 g.
 * With accel_is_body = false the caller has already done this (agent/nav). */
static void test_lean_is_not_a_climb(void)
{
    const fix16_t lean[][2] = { { F16(30.0), 0 }, { F16(-30.0), 0 },
                                { 0, F16(30.0) }, { F16(20.0), F16(-20.0) } };
    for (int body = 0; body < 2; body++)
        for (int k = 0; k < 4; k++)
        {
            prepare();
            fly(HOVER, F16(0.44), 300);
            fly(HOVER, F16(0.36), 300);
            fd.up_cm_s = 0;
            in.baro_fresh = false;
            in.roll_deg = lean[k][0];
            in.pitch_deg = lean[k][1];
            in.accel_is_body = body;
            fix16_t up = fix16_mul(fix16_cos(in.roll_deg), fix16_cos(in.pitch_deg));
            fix16_t lift = body ? fix16_div(FIX16_ONE, up) : FIX16_ONE;
            for (int i = 0; i < 1000; i++)              /* 2 s */
            {
                feel(lift, 0);
                /* no sideways force: thrust alone, along body z */
                in.throttle = fix16_mul(HOVER, lift);
                fs_descent_learn(&fd, &in);
            }
            CHECK(fd.up_cm_s > F16(-3.0) && fd.up_cm_s < F16(3.0));
            CHECK(near(fd.hover_q32, HOVER, F16(0.01)));
        }
}

static void test_baro_direction(void)
{
    start(true, HOVER);
    run_at(0, 300);                                     /* too slow: less throttle */
    CHECK(fs_descent_throttle(&fd) < HOVER);
    start(true, HOVER);
    run_at(F16(-150.0), 300);                           /* too fast: more throttle */
    CHECK(fs_descent_throttle(&fd) > HOVER);
}

static void test_baro_range_while_flying(void)
{
    start(true, HOVER);
    run_at(F16(2000.0), 5000);
    CHECK(fs_descent_throttle(&fd) >= F16(0.279) && fs_descent_throttle(&fd) < F16(0.285));
    run_at(F16(40.0), 5000);                            /* no longer climbing fast: gentler */
    CHECK(fs_descent_throttle(&fd) >= F16(0.351) && fs_descent_throttle(&fd) < F16(0.357));
    run_at(F16(-2000.0), 5000);
    CHECK(fs_descent_throttle(&fd) <= F16(0.501));
}

static void test_extreme_gains(void)
{
    start(true, HOVER);
    in.vel_p = F16(0.1);                                /* params.c allows 0..0.1 */
    in.vel_i = F16(0.1);
    for (int i = 0; i < 20; i++)
    {
        run_at((i & 1) ? F16(2000.0) : F16(-2000.0), 500);
        CHECK(fs_descent_throttle(&fd) >= F16(0.279));
        CHECK(fs_descent_throttle(&fd) <= F16(0.501));
    }
    CHECK(fd.i_q32 <= ((int64_t)F16(0.10) << 16) && fd.i_q32 >= -((int64_t)F16(0.10) << 16));
}

/* Throttle taken off for 40 cm/s too fast upwards, with this learned hover. */
static fix16_t correction(fix16_t learned)
{
    start(true, learned);
    fd.hover_q32 = (int64_t)learned * 65536;
    fd.flying = false;                                  /* keep that value */
    fd.vs_target = F16(-50.0);
    in.vel_i = 0;
    for (int i = 0; i < 100; i++)
    {
        feel(FIX16_ONE, F16(-10.0));
        fd.up_cm_s = F16(-10.0);
        fs_descent_update(&fd, &in);
    }
    return learned - fs_descent_throttle(&fd);
}

/* 40 cm/s x vel_p at hover 0.33, in proportion to hover, at most double. */
static void test_correction_scales_with_hover(void)
{
    const fix16_t t[][2] = { { F16(0.33), F16(1.0) }, { F16(0.57), F16(1.727) },
                             { F16(0.66), F16(2.0) }, { F16(0.90), F16(2.0) } };
    for (int k = 0; k < 4; k++)
    {
        fix16_t got = correction(t[k][0]);
        CHECK(near((int64_t)got * 65536, fix16_mul(40 * in.vel_p, t[k][1]), F16(0.0005)));
    }
}

/* Closed loop: the learned hover is 30% wrong when the link is lost, climbing
 * at 1 m/s.  It must come down, and never faster than 1 m/s. */
static void test_wrong_hover_at_the_loss(void)
{
    const fix16_t hover[] = { F16(0.20), F16(0.33), F16(0.57), F16(0.65) };
    const fix16_t wrong[] = { F16(0.7), F16(1.0), F16(1.3) };
    for (int k = 0; k < 4; k++)
        for (int w = 0; w < 3; w++)
        {
            prepare();
            fly(hover[k], fix16_mul(hover[k], F16(1.2)), 510);
            fly(hover[k], hover[k], 1000);
            fd.hover_q32 = (int64_t)fix16_mul(hover[k], wrong[w]) * 65536;
            fs_descent_start(&fd, in.now_ms, hover[k], speed, true);
            fix16_t lift = FIX16_ONE, lowest = 0;
            for (int i = 0; i < 5000; i++)              /* 10 s */
            {
                lift += (fix16_div(fs_descent_throttle(&fd), hover[k]) - lift) / 25;
                speed += fix16_mul(fix16_mul(lift - FIX16_ONE, F16(980.7)), DT);
                feel(lift, speed);
                CHECK_EQ(fs_descent_update(&fd, &in), FS_DESCENT_RUNNING);
                if (speed < lowest) lowest = speed;
            }
            CHECK(lowest > F16(-100.0));
            CHECK(speed > F16(-65.0) && speed < F16(-35.0));
        }
}

/* In the air: the accelerometer follows the throttle (plus drag, in g). */
static fs_descent_result_t fall(uint32_t ms, fix16_t drag)
{
    fs_descent_result_t r = FS_DESCENT_RUNNING;
    for (uint32_t t = 0; t < ms && r == FS_DESCENT_RUNNING; t += 2)
    {
        feel(fix16_div(fs_descent_throttle(&fd), HOVER) + drag, 0);
        r = fs_descent_update(&fd, &in);
    }
    return r;
}

/* 0.70 x hover at once (0.5 per s), then 0.03 per s down to 0.5 x hover. */
static void test_blind_ramp_rate(void)
{
    start(false, HOVER);
    CHECK_EQ(fall(500, 0), FS_DESCENT_RUNNING);
    CHECK(near(fd.out_q32, F16(0.280 - 0.015), F16(0.002)));
    fix16_t from = q16_of(fd.blind_q32);
    CHECK_EQ(fall(190, 0), FS_DESCENT_RUNNING);         /* before the first probe */
    CHECK(near(fd.blind_q32, from - F16(0.0057), F16(0.0003)));
    CHECK_EQ(fall(14000, 0), FS_DESCENT_RUNNING);
    CHECK(near(fd.blind_q32, F16(0.20), F16(0.001)));
}

/* Learned hover up to 30% too high: the thrust stays below the weight from the
 * first half second on, whatever the probes do. */
static void test_blind_never_climbs(void)
{
    const fix16_t wrong[] = { F16(0.7), F16(1.0), F16(1.3) };
    for (int w = 0; w < 3; w++)
    {
        start(false, HOVER);
        fd.hover_q32 = (int64_t)fix16_mul(HOVER, wrong[w]) * 65536;
        fs_descent_start(&fd, in.now_ms, HOVER, 0, false);
        for (int i = 0; i < 7000; i++)
        {
            CHECK_EQ(fall(2, 0), FS_DESCENT_RUNNING);
            CHECK(fs_descent_throttle(&fd) <= HOVER);
            if (i > 250) CHECK(fs_descent_throttle(&fd) <= F16(0.365));
        }
    }
}

static void test_blind_does_not_keep_climbing(void)
{
    start(false, F16(0.90));
    run(1100);                                          /* 0.5 down at 0.5 per s */
    CHECK(fs_descent_throttle(&fd) <= HOVER);
}

static void test_stale_baro_goes_blind_for_good(void)
{
    start(true, HOVER);
    run(100);
    in.baro_fresh = false;
    run(2);
    CHECK_EQ(fd.mode, FS_DESCENT_BLIND);
    CHECK(near(fd.blind_q32, fix16_mul(q16_of(fd.hover_q32), F16(0.70)), F16(0.001)));
    in.baro_fresh = true;
    run(1000);
    CHECK_EQ(fd.mode, FS_DESCENT_BLIND);
}

/* On the ground: the barometer sees no movement, the accelerometer 1 g. */
static void test_touchdown_baro(void)
{
    start(true, HOVER);
    CHECK_EQ(run(3000), FS_DESCENT_RUNNING);            /* still descending */
    in.vs_cm_s = 0;
    uint32_t t0 = in.now_ms;
    CHECK_EQ(run(10000), FS_DESCENT_TOUCHDOWN);
    CHECK(in.now_ms - t0 >= 2000U && in.now_ms - t0 < 5000U);
    CHECK(fs_descent_throttle(&fd) <= F16(0.24));
}

/* No barometer, on the ground: two probes, so it takes at least 3.4 s. */
static void test_touchdown_blind(void)
{
    start(false, HOVER);
    uint32_t t0 = in.now_ms;
    in.accel_g[2] = F16(-1.0);
    CHECK_EQ(run(10000), FS_DESCENT_TOUCHDOWN);
    CHECK(in.now_ms - t0 >= 3400U && in.now_ms - t0 < 5000U);
}

/* Falling so fast that drag makes up for the missing thrust: reads 1 g. */
static void test_fast_fall_is_not_touchdown(void)
{
    start(false, HOVER);
    fs_descent_result_t r = FS_DESCENT_RUNNING;
    for (int i = 0; i < 7400 && r == FS_DESCENT_RUNNING; i++)
    {
        /* drag that fills up to 1 g for the ramp, not for the quick probe */
        fix16_t drag = FIX16_ONE - fix16_div(q16_of(fd.blind_q32), HOVER);
        r = fall(2, drag);
    }
    CHECK_EQ(r, FS_DESCENT_RUNNING);
    /* and drag that still grows, 0.3 g per second: hides most of one step */
    start(false, HOVER);
    for (int i = 0; i < 7400 && r == FS_DESCENT_RUNNING; i++)
        r = fall(2, (fix16_t)(i * 39));                 /* 0.0006 g per tick */
    CHECK_EQ(r, FS_DESCENT_RUNNING);
}

static void test_blind_time_limit(void)
{
    start(false, HOVER);
    CHECK_EQ(fall(14990, 0), FS_DESCENT_RUNNING);
    CHECK_EQ(fall(20, 0), FS_DESCENT_TIME_LIMIT);
}

/* agent/nav levels the drone while testing or ground_timing is set: in blind
 * descent that may only happen when a probe said "ground". */
static void test_blind_flags_in_the_air(void)
{
    start(false, HOVER);
    for (int i = 0; i < 7000; i++)
    {
        fall(2, 0);
        CHECK(!fd.testing && !fd.ground_timing);
    }
}

/* Barometer stuck at one height, drone in the air: as soon as the test lowers
 * the thrust the accelerometer drops, and the throttle must come back. */
static void test_stuck_baro_in_the_air(void)
{
    start(true, HOVER);
    in.vs_cm_s = 0;
    for (uint32_t t = 0; t < 50000U; t += 2)
    {
        in.accel_g[2] = -fix16_div(fs_descent_throttle(&fd), HOVER);
        CHECK_EQ(run(2), FS_DESCENT_RUNNING);
        CHECK(fs_descent_throttle(&fd) > F16(0.24));
    }
}

/* Each touchdown condition on its own must be able to refuse. */
static void test_touchdown_needs_every_condition(void)
{
    start(true, HOVER);                                 /* flying: accel 0.6 g */
    in.vs_cm_s = 0;
    in.accel_g[2] = F16(-0.6);
    CHECK_EQ(run(50000), FS_DESCENT_RUNNING);

    for (int axis = 0; axis < 3; axis++)                /* turning */
    {
        start(true, HOVER);
        in.vs_cm_s = 0;
        in.gyro_dps[axis] = F16(-25.0);
        CHECK_EQ(run(50000), FS_DESCENT_RUNNING);
    }

    start(true, HOVER);                                 /* barometer: going up */
    in.vs_cm_s = F16(40.0);
    CHECK_EQ(run(50000), FS_DESCENT_RUNNING);

    start(true, HOVER);                                 /* a gap restarts the 1 s */
    in.vs_cm_s = 0;
    while (!fd.ground_timing && in.now_ms < 60000U)
        CHECK_EQ(run(2), FS_DESCENT_RUNNING);
    for (int i = 0; i < 10; i++)
    {
        CHECK_EQ(run(900), FS_DESCENT_RUNNING);
        in.gyro_dps[0] = F16(25.0);
        CHECK_EQ(run(2), FS_DESCENT_RUNNING);
        in.gyro_dps[0] = 0;
    }
    CHECK_EQ(run(1100), FS_DESCENT_TOUCHDOWN);
}

/* Blind, on the ground, but something moves: only the 15 s limit stops it. */
static void test_blind_touchdown_needs_quiet_gyros(void)
{
    for (int axis = 0; axis < 3; axis++)
    {
        start(false, HOVER);
        in.gyro_dps[axis] = F16(-25.0);
        CHECK_EQ(run(14990), FS_DESCENT_RUNNING);
        CHECK_EQ(run(20), FS_DESCENT_TIME_LIMIT);
    }
    start(false, HOVER);                                /* a jolt during each probe */
    for (int i = 0; i < 14; i++)
    {
        in.gyro_dps[0] = 0;
        CHECK_EQ(run(998), FS_DESCENT_RUNNING);
        in.gyro_dps[0] = F16(25.0);
        CHECK_EQ(run(2), FS_DESCENT_RUNNING);
    }
}

static void test_tilt(void)
{
    const fix16_t tilt[4][2] = { { F16(61.0), 0 }, { F16(-61.0), 0 },
                                 { 0, F16(61.0) }, { 0, F16(-61.0) } };
    for (int i = 0; i < 4; i++)
    {
        start(true, HOVER);
        in.roll_deg = F16(59.0);
        CHECK_EQ(run(2), FS_DESCENT_RUNNING);
        in.roll_deg = tilt[i][0];
        in.pitch_deg = tilt[i][1];
        CHECK_EQ(run(2), FS_DESCENT_TILT);
    }
}

static void test_time_limit_across_the_clock_wrap(void)
{
    start(true, HOVER);
    in.now_ms = 0xFFFFFFFFU - 5000U;
    fs_descent_start(&fd, in.now_ms, HOVER, in.vs_cm_s, true);
    CHECK_EQ(run(59990), FS_DESCENT_RUNNING);
    CHECK_EQ(run(20), FS_DESCENT_TIME_LIMIT);
}

static void test_stick_handover(void)
{
    start(false, HOVER);
    fs_descent_link_back(&fd);
    CHECK(!fs_descent_stick_matches(&fd, 0));
    CHECK(!fs_descent_stick_matches(&fd, F16(0.36)));
    CHECK(fs_descent_stick_matches(&fd, F16(0.38)));

    fs_descent_link_back(&fd);                          /* fast move across it */
    CHECK(!fs_descent_stick_matches(&fd, F16(0.30)));
    CHECK(fs_descent_stick_matches(&fd, F16(0.50)));

    fs_descent_link_back(&fd);
    CHECK(!fs_descent_stick_matches(&fd, F16(0.50)));
    CHECK(fs_descent_stick_matches(&fd, F16(0.30)));

    fs_descent_link_back(&fd);                          /* an old value is not a move */
    CHECK(!fs_descent_stick_matches(&fd, F16(0.30)));
    fs_descent_link_back(&fd);
    CHECK(!fs_descent_stick_matches(&fd, F16(0.50)));
}

int main(void)
{
    RUN(test_off_does_nothing);
    RUN(test_no_step_at_start);
    RUN(test_hover_is_measured);
    RUN(test_gentle_takeoff_is_noticed);
    RUN(test_a_knock_is_not_a_takeoff);
    RUN(test_accelerometer_error);
    RUN(test_lean_is_not_a_climb);
    RUN(test_baro_direction);
    RUN(test_baro_range_while_flying);
    RUN(test_extreme_gains);
    RUN(test_correction_scales_with_hover);
    RUN(test_wrong_hover_at_the_loss);
    RUN(test_blind_ramp_rate);
    RUN(test_blind_never_climbs);
    RUN(test_blind_does_not_keep_climbing);
    RUN(test_stale_baro_goes_blind_for_good);
    RUN(test_touchdown_baro);
    RUN(test_touchdown_blind);
    RUN(test_fast_fall_is_not_touchdown);
    RUN(test_blind_time_limit);
    RUN(test_blind_flags_in_the_air);
    RUN(test_stuck_baro_in_the_air);
    RUN(test_touchdown_needs_every_condition);
    RUN(test_blind_touchdown_needs_quiet_gyros);
    RUN(test_tilt);
    RUN(test_time_limit_across_the_clock_wrap);
    RUN(test_stick_handover);
    TEST_MAIN_END();
}
