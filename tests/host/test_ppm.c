/***********************************************************************************
 * FILE ID         : test_ppm.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of the PPM decoder (devices/ppm): what it accepts,
 *                   what it throws away, and when the link counts as good or lost.
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "ppm.h"
#include "hal_errno.h"
#include "hal_timer.h"

#include <stdlib.h>

static const uint16_t STICKS[8] = { 1500, 1400, 1100, 1600, 1000, 1500, 1900, 1010 };
static uint32_t g_t;                    /* time of the last edge sent, us */

static uint32_t now_ms(void) { return (uint32_t)hal_time_ms(); }

/* The clock follows the edges; the decoder is called every 2 ms like in flight. */
static void run_to(uint32_t t_us)
{
    while ((int32_t)(t_us - hal_time_us()) > 0)
    {
        uint32_t left = t_us - hal_time_us();
        uint32_t step = left < 2000U ? left : 2000U;
        fake_time_set_us((uint64_t)hal_time_us() + step);
        (void)ppm_update();
    }
}

static void pulse(uint32_t after_us, bool glitch)
{
    g_t += after_us;
    fake_edge_push(g_t, glitch);
    run_to(g_t);
}

/* n channels, then the gap to the next frame's first edge. */
static void frame_n(const uint16_t *ch, int n, uint32_t gap)
{
    for (int i = 0; i < n; i++)
        pulse(ch[i], false);
    pulse(gap, false);
}
static void good(int frames)
{
    while (frames-- > 0)
        frame_n(STICKS, 8, 8000);
}

static void quiet_ms(uint32_t ms)
{
    g_t += ms * 1000U;
    run_to(g_t);
}

/* A new receiver, on air: the first edge and one gap, so a frame can start. */
static void fresh(void)
{
    fake_edge_reset();
    CHECK_EQ(ppm_init(3), PPM_OK);
    g_t = hal_time_us() + 1000U;
    pulse(0, false);
    pulse(8000, false);
}

static uint32_t bad(void)
{
    static uint32_t last;
    uint32_t n = ppm_bad_count(), d = n - last;
    last = n;
    return d;
}

static void test_not_started(void)
{
    CHECK_EQ(ppm_update(), PPM_ERR_NOT_READY);
    CHECK(!ppm_link_ok(0));
    CHECK_EQ(ppm_read_channel(0), 0);
    fake_edge_fail(-EINVAL, 0);
    CHECK_EQ(ppm_init(3), -EINVAL);
    CHECK_EQ(ppm_update(), PPM_ERR_NOT_READY);
}

static void test_link_needs_good_frames(void)
{
    fresh();
    for (uint32_t i = 1; i <= PPM_GOOD_FRAMES; i++)
    {
        CHECK(!ppm_link_ok(now_ms()));
        good(1);
        CHECK_EQ(ppm_frame_count(), i);
    }
    CHECK(ppm_link_ok(now_ms()));
    for (uint8_t c = 0; c < 8; c++)
        CHECK_EQ(ppm_read_channel(c), STICKS[c]);
    CHECK_EQ(ppm_read_channel(8), 0);
    CHECK_EQ(ppm_bad_count(), 0);
}

/* One bad frame before the link is up: count from the start again. */
static void test_good_frames_must_be_in_a_row(void)
{
    fresh();
    good((int)PPM_GOOD_FRAMES - 1);
    frame_n(STICKS, 7, 8000);
    good((int)PPM_GOOD_FRAMES - 1);
    CHECK(!ppm_link_ok(now_ms()));
    good(1);
    CHECK(ppm_link_ok(now_ms()));
}

/* The whole frame is thrown away: no channel of it is used, not even the good
 * ones, and the next good frame counts again. */
static void rejects(const char *what, const uint16_t *ch, int n, uint32_t gap)
{
    fresh();
    good(10);
    uint32_t frames = ppm_frame_count();
    (void)bad();
    frame_n(ch, n, gap);
    run_to(g_t + 200U);                         /* the last edge is handed over late */
    uint32_t faults = bad();
    if (ppm_frame_count() != frames || faults == 0U)
        printf("       not rejected: %s\n", what);
    CHECK_EQ(ppm_frame_count(), frames);
    CHECK(faults >= 1U);
    for (uint8_t c = 0; c < 8; c++)
        CHECK_EQ(ppm_read_channel(c), STICKS[c]);
    CHECK(ppm_link_ok(now_ms()));               /* one bad frame is no loss */
    good(2);
    CHECK(ppm_frame_count() > frames);
}

static void test_rejects_bad_frames(void)
{
    uint16_t f[12];
    for (int i = 0; i < 12; i++) f[i] = 1300;
    rejects("7 channels", f, 7, 8000);
    rejects("9 channels", f, 9, 8000);
    rejects("12 channels", f, 12, 8000);
    rejects("1 channel", f, 1, 8000);
    f[3] = 799;
    rejects("width 799", f, 8, 8000);
    f[3] = 2201;
    rejects("width 2201", f, 8, 8000);
    f[3] = 2999;
    rejects("width 2999, neither channel nor gap", f, 8, 8000);
    f[3] = 1300; f[7] = 100;
    rejects("last width 100", f, 8, 8000);
    f[7] = 1300;
    rejects("gap 2500", f, 8, 2500);
}

static void test_limits_are_accepted(void)
{
    static const uint16_t edge[8] = { 800, 2200, 800, 2200, 800, 2200, 800, 2200 };
    fresh();
    for (int i = 0; i < 5; i++)
        frame_n(edge, 8, i & 1 ? 3400 : 19990);
    CHECK(ppm_link_ok(now_ms()));
    CHECK_EQ(ppm_read_channel(0), 800);
    CHECK_EQ(ppm_read_channel(7), 2200);
    CHECK_EQ(ppm_bad_count(), 0);
}

/* Noise anywhere in a frame.  The rest of the times could still look right. */
static void test_noise_pulse(void)
{
    for (int at = 0; at < 8; at++)
    {
        fresh();
        good(10);
        uint32_t frames = ppm_frame_count();
        for (int i = 0; i < 8; i++)
        {
            if (i == at) { pulse(400, true); pulse(STICKS[i] - 400U, false); }
            else           pulse(STICKS[i], false);
        }
        pulse(8000, false);
        CHECK_EQ(ppm_frame_count(), frames);
        good(2);
        CHECK(ppm_frame_count() >= frames + 1U);
    }
    /* and one long enough to look like a real pulse */
    fresh();
    good(10);
    uint32_t frames = ppm_frame_count();
    pulse(700, false);
    pulse(800, false);
    frame_n(STICKS + 1, 7, 8000);
    CHECK_EQ(ppm_frame_count(), frames);
}

/* Pure noise for a long time never becomes a link. */
static void test_random_noise_gives_no_link(void)
{
    uint32_t links = 0, frames = 0;
    for (int kind = 0; kind < 3; kind++)
    {
        fresh();
        for (int i = 0; i < 300000; i++)
        {
            uint32_t dt = kind == 0 ? 100U + (uint32_t)rand() % 3000U
                        : kind == 1 ? 100U + (uint32_t)rand() % 12000U
                                    : 700U + (uint32_t)rand() % 1700U;
            pulse(dt, rand() % 4 == 0);
            links += ppm_link_ok(now_ms());
        }
        frames += ppm_frame_count();
    }
    printf("       900000 noise pulses: %u passed as a frame, link good %u times\n", frames, links);
    CHECK_EQ(links, 0);
}

/* Transmitter off, pulses stop: lost within 0.5 s, last pulse to lost link. */
static void test_silence(void)
{
    fresh();
    good(10);
    uint32_t last = g_t;
    while (ppm_link_ok(now_ms()) && g_t - last < 2000000U)
        quiet_ms(1);
    uint32_t took = (g_t - last) / 1000U;
    printf("       silence: link lost after %u ms\n", took);
    CHECK(took >= 350U && took <= 500U);
    CHECK(!ppm_pulses_alive(now_ms()));         /* cause: silence */

    /* back: again PPM_GOOD_FRAMES good ones */
    pulse(0, false);
    pulse(8000, false);
    good((int)PPM_GOOD_FRAMES - 1);
    CHECK(!ppm_link_ok(now_ms()));
    good(1);
    CHECK(ppm_link_ok(now_ms()));
}

/* Pulses go on but make no frame: also lost, with the other cause. */
static void test_bad_pulses_are_a_loss(void)
{
    fresh();
    good(10);
    uint32_t last = g_t;
    while (ppm_link_ok(now_ms()) && g_t - last < 2000000U)
        frame_n(STICKS, 5, 8000);
    CHECK((g_t - last) / 1000U <= 500U);
    CHECK(ppm_pulses_alive(now_ms()));
}

static void test_short_dropout_is_no_loss(void)
{
    fresh();
    good(10);
    quiet_ms(300);
    CHECK(ppm_link_ok(now_ms()));
    pulse(0, false);
    pulse(8000, false);
    good(1);
    CHECK(ppm_link_ok(now_ms()));
}

/* The last frame counts as soon as the gap is long enough. */
static void test_frame_needs_no_next_frame(void)
{
    uint16_t f[8];
    memcpy(f, STICKS, sizeof(f));
    fresh();
    good(10);
    f[4] = 2000;
    for (int i = 0; i < 8; i++)
        pulse(f[i], false);
    CHECK_EQ(ppm_read_channel(4), 1000);
    quiet_ms(6);
    CHECK_EQ(ppm_read_channel(4), 2000);
    CHECK_EQ(ppm_last_frame_ms(), (g_t - 6000U) / 1000U);
}

/* The main loop stood still for a moment: no false loss if the pulses went on,
 * and a real pause is seen even if nobody looked. */
static void test_main_loop_stall(void)
{
    fresh();
    good(10);
    for (int f = 0; f < 10; f++)                /* 210 ms unseen */
        for (int i = 0; i <= 8; i++)
        {
            g_t += i < 8 ? STICKS[i] : 8000U;
            fake_edge_push(g_t, false);
        }
    fake_time_set_us(g_t + 200U);
    CHECK_EQ(ppm_update(), 10);
    CHECK(ppm_link_ok(now_ms()));

    g_t += 600000U;                             /* pause, then two frames */
    for (int f = 0; f < 3; f++)
        for (int i = 0; i <= 8; i++)
        {
            g_t += i < 8 ? STICKS[i] : 8000U;
            fake_edge_push(g_t, false);
        }
    fake_time_set_us(g_t + 200U);
    (void)ppm_update();
    CHECK(!ppm_link_ok(now_ms()));
}

static void test_clock_wrap(void)
{
    fake_time_set_us(0xFFFFFFFFULL - 300000U);
    fake_edge_reset();
    CHECK_EQ(ppm_init(3), PPM_OK);
    uint64_t t = 0xFFFFFFFFULL - 299000U;
    int seen = 0;
    for (int f = 0; f < 60; f++)
        for (int i = 0; i <= 8; i++)
        {
            t += i < 8 ? STICKS[i] : 8000U;
            fake_edge_push((uint32_t)t, false);
            fake_time_set_us(t + 150U);
            (void)ppm_update();
            if (f > 8)
                seen += !ppm_link_ok(now_ms());
        }
    CHECK_EQ(seen, 0);
    CHECK_EQ(ppm_bad_count(), 0);
}

static void test_capture_gives_up(void)
{
    fake_time_set_us(5000000);
    fresh();
    good(10);
    CHECK(ppm_link_ok(now_ms()));
    fake_edge_fail(0, -EIO);
    CHECK_EQ(ppm_update(), PPM_ERR_CAPTURE);
    CHECK(!ppm_link_ok(now_ms()));
    CHECK_EQ(ppm_update(), PPM_ERR_NOT_READY);
}

int main(void)
{
    srand(1);
    fake_time_set_us(1000000);
    RUN(test_not_started);
    RUN(test_link_needs_good_frames);
    RUN(test_good_frames_must_be_in_a_row);
    RUN(test_rejects_bad_frames);
    RUN(test_limits_are_accepted);
    RUN(test_noise_pulse);
    RUN(test_silence);
    RUN(test_bad_pulses_are_a_loss);
    RUN(test_short_dropout_is_no_loss);
    RUN(test_frame_needs_no_next_frame);
    RUN(test_main_loop_stall);
    RUN(test_random_noise_gives_no_link);
    RUN(test_clock_wrap);
    RUN(test_capture_gives_up);
    TEST_MAIN_END();
}
