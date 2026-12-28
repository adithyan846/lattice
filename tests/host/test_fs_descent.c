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

/* Hovering at 0.40, descending as asked, then the link is lost. */
static void start(bool baro, fix16_t throttle)
{
    const fix16_t hover_acc[3] = { 0, 0, F16(-1.0) };

    fs_descent_init(&fd);
    for (int i = 0; i < 10; i++)
        fs_descent_learn(&fd, HOVER, hover_acc, DT);

    in = (fs_descent_input_t){
        .now_ms = 1000, .dt_s = DT, .baro_fresh = baro, .vs_cm_s = F16(-50.0),
        .vel_p = F16(0.0009), .vel_i = F16(0.0002),
        .accel_g = { 0, 0, F16(-1.0) },
    };
    fs_descent_start(&fd, in.now_ms, throttle, in.vs_cm_s, baro);
}

/* Run for ms (2 ms ticks); stops early on a disarm. */
static fs_descent_result_t run(uint32_t ms)
{
    fs_descent_result_t r = FS_DESCENT_RUNNING;
    for (uint32_t t = 0; t < ms && r == FS_DESCENT_RUNNING; t += 2)
    {
        in.now_ms += 2;
        r = fs_descent_update(&fd, &in);
    }
    return r;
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

static void test_hover_ignores_a_climb(void)
{
    const fix16_t climb[3] = { 0, 0, F16(-1.5) };
    start(true, HOVER);
    for (int i = 0; i < 1000; i++)
        fs_descent_learn(&fd, F16(0.60), climb, DT);
    CHECK_EQ(fd.hover_q32 / 65536, HOVER);
}

static void test_hover_follows_a_steady_throttle(void)
{
    const fix16_t acc[3] = { 0, 0, F16(-1.0) };
    start(true, HOVER);
    for (int i = 0; i < 7500; i++)                      /* 15 s = 5 time constants */
        fs_descent_learn(&fd, F16(0.50), acc, DT);
    CHECK(fd.hover_q32 / 65536 > F16(0.495) && fd.hover_q32 / 65536 <= F16(0.50));
}

static void test_baro_direction(void)
{
    start(true, HOVER);
    in.vs_cm_s = 0;                                     /* too slow: less throttle */
    run(300);
    CHECK(fs_descent_throttle(&fd) < HOVER);
    start(true, HOVER);
    in.vs_cm_s = F16(-150.0);                           /* too fast: more throttle */
    run(300);
    CHECK(fs_descent_throttle(&fd) > HOVER);
}

static void test_baro_range_while_flying(void)
{
    start(true, HOVER);
    in.vs_cm_s = F16(2000.0);
    in.accel_g[2] = F16(-0.7);                          /* slowing down: flying */
    run(5000);
    CHECK(fs_descent_throttle(&fd) >= F16(0.279) && fs_descent_throttle(&fd) < F16(0.285));
    in.vs_cm_s = 0;                                     /* no longer climbing: gentler */
    run(5000);
    CHECK(fs_descent_throttle(&fd) >= F16(0.351) && fs_descent_throttle(&fd) < F16(0.357));
    in.vs_cm_s = F16(-2000.0);
    run(5000);
    CHECK(fs_descent_throttle(&fd) <= F16(0.501));
}

static void test_extreme_gains(void)
{
    start(true, HOVER);
    in.vel_p = F16(0.1);                                /* params.c allows 0..0.1 */
    in.vel_i = F16(0.1);
    in.accel_g[2] = F16(-0.7);
    for (int i = 0; i < 20; i++)
    {
        in.vs_cm_s = (i & 1) ? F16(2000.0) : F16(-2000.0);
        run(500);
        CHECK(fs_descent_throttle(&fd) >= F16(0.279));
        CHECK(fs_descent_throttle(&fd) <= F16(0.501));
    }
    CHECK(fd.i_q32 <= ((int64_t)F16(0.10) << 16) && fd.i_q32 >= -((int64_t)F16(0.10) << 16));
}

static void test_blind_ramp_rate(void)
{
    start(false, HOVER);
    run(10000);                                         /* 10 s at 0.01 per s */
    CHECK(fs_descent_throttle(&fd) > F16(0.297) && fs_descent_throttle(&fd) < F16(0.303));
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
    CHECK(fd.blind_q32 / 65536 >= F16(0.359));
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

    start(false, HOVER);                                /* only the accel refuses */
    in.accel_g[2] = F16(-0.6);
    CHECK_EQ(run(50000), FS_DESCENT_RUNNING);
    CHECK(fs_descent_throttle(&fd) <= F16(0.24));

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

    start(false, HOVER);                                /* throttle still high */
    CHECK_EQ(run(15000), FS_DESCENT_RUNNING);

    start(false, HOVER);                                /* a gap restarts the 1 s */
    run(16000);
    for (int i = 0; i < 10; i++)
    {
        in.accel_g[2] = F16(-1.0);
        CHECK_EQ(run(900), FS_DESCENT_RUNNING);
        in.accel_g[2] = F16(-1.3);
        CHECK_EQ(run(2), FS_DESCENT_RUNNING);
    }
    in.accel_g[2] = F16(-1.0);
    CHECK_EQ(run(1100), FS_DESCENT_TOUCHDOWN);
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
    RUN(test_hover_ignores_a_climb);
    RUN(test_hover_follows_a_steady_throttle);
    RUN(test_baro_direction);
    RUN(test_baro_range_while_flying);
    RUN(test_extreme_gains);
    RUN(test_blind_ramp_rate);
    RUN(test_blind_does_not_keep_climbing);
    RUN(test_stale_baro_goes_blind_for_good);
    RUN(test_touchdown_baro);
    RUN(test_stuck_baro_in_the_air);
    RUN(test_touchdown_needs_every_condition);
    RUN(test_tilt);
    RUN(test_time_limit_across_the_clock_wrap);
    RUN(test_stick_handover);
    TEST_MAIN_END();
}
