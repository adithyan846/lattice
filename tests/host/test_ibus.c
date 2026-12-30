/***********************************************************************************
 * FILE ID         : test_ibus.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of devices/ibus/ibus.c (FlySky iBUS parser):
 *                   frames, checksum, resync after garbage, link timeout and
 *                   the FS-iA6B failsafe frames (flag bits in the top nibble).
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "ibus.h"

#define RC  HAL_UART_1

static void frame(uint8_t out[32], const uint16_t ch[14])
{
    out[0] = 0x20; out[1] = 0x40;
    for (int i = 0; i < 14; i++) { out[2 + 2 * i] = (uint8_t)ch[i]; out[3 + 2 * i] = (uint8_t)(ch[i] >> 8); }
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 30; i++) sum = (uint16_t)(sum - out[i]);
    out[30] = (uint8_t)sum; out[31] = (uint8_t)(sum >> 8);
}

static const uint16_t STICKS[14] = { 1500, 1510, 1000, 1490, 1000, 1000, 1500, 1500,
                                     1500, 1500, 1500, 1500, 1500, 1500 };

static void test_not_ready(void)
{
    CHECK_EQ(ibus_update(), IBUS_ERR_NOT_READY);
    CHECK_EQ(ibus_read_channel(0), 0);
    CHECK(!ibus_link_ok(0));
}

static void test_good_frame(void)
{
    fake_uart_reset();
    fake_time_set_us(1000000);
    CHECK_EQ(ibus_init(RC), IBUS_OK);
    uint8_t f[32];
    frame(f, STICKS);
    fake_uart_push_rx(RC, f, 32);
    CHECK_EQ(ibus_update(), 1);
    CHECK_EQ(ibus_read_channel(IBUS_CH_ROLL), 1500);
    CHECK_EQ(ibus_read_channel(IBUS_CH_PITCH), 1510);
    CHECK_EQ(ibus_read_channel(IBUS_CH_THROTTLE), 1000);
    CHECK_EQ(ibus_read_channel(IBUS_CH_YAW), 1490);
    CHECK_EQ(ibus_read_channel(14), 0);                  /* out of range */
    CHECK(ibus_link_ok(1000));
    CHECK(!ibus_in_failsafe());
}

static void test_resync_after_garbage(void)
{
    uint8_t junk[7] = { 0x20, 0x40, 0x11, 0x20, 0x55, 0x40, 0x20 };
    fake_uart_push_rx(RC, junk, 7);
    uint8_t f[32];
    uint16_t ch[14]; memcpy(ch, STICKS, sizeof(ch)); ch[2] = 1400;
    frame(f, ch);
    fake_uart_push_rx(RC, f, 32);
    uint32_t frames = ibus_frame_count();
    for (int i = 0; i < 4; i++) ibus_update();           /* 64 bytes per update */
    CHECK_EQ(ibus_frame_count(), frames + 1);
    CHECK_EQ(ibus_read_channel(IBUS_CH_THROTTLE), 1400);
}

static void test_bad_checksum_rejected(void)
{
    uint8_t f[32];
    uint16_t ch[14]; memcpy(ch, STICKS, sizeof(ch)); ch[2] = 1900;
    frame(f, ch);
    f[10] ^= 0x01;                                       /* corrupt */
    uint32_t bad = ibus_bad_checksum_count();
    fake_uart_push_rx(RC, f, 32);
    ibus_update();
    CHECK(ibus_bad_checksum_count() > bad);
    CHECK_EQ(ibus_read_channel(IBUS_CH_THROTTLE), 1400); /* old value kept */
}

static void test_link_timeout(void)
{
    uint8_t f[32];
    frame(f, STICKS);
    fake_time_set_us(2000000);
    fake_uart_push_rx(RC, f, 32);
    ibus_update();
    CHECK(ibus_link_ok(2000));
    CHECK(ibus_link_ok(2000 + IBUS_LINK_TIMEOUT_MS - 1));
    CHECK(!ibus_link_ok(2000 + IBUS_LINK_TIMEOUT_MS));
}

static void test_failsafe_frames(void)
{
    /* Seen on hardware with the transmitter off (see ibus.c) */
    const uint16_t fs[14] = { 0xC5DB, 0xB5DD, 0x23E8, 0xC5DC, 0xF3E8, 0x8414, 1500, 1500,
                              1500, 1500, 1500, 1500, 1500, 1500 };
    uint8_t f[32];
    frame(f, fs);
    fake_time_set_us(3000000);
    fake_uart_push_rx(RC, f, 32);
    ibus_update();
    CHECK(ibus_in_failsafe());
    CHECK(!ibus_link_ok(3000));                          /* lost, even though frames arrive */
    CHECK_EQ(ibus_read_channel(IBUS_CH_THROTTLE), 1000); /* masked: never "full throttle" */
    CHECK_EQ(ibus_read_channel(IBUS_CH_AUX1), 1000);     /* never "armed" */
    CHECK(ibus_failsafe_frame_count() >= 1);
    /* implausible stick value also counts as failsafe */
    uint16_t odd[14]; memcpy(odd, STICKS, sizeof(odd)); odd[0] = 3000;
    frame(f, odd);
    fake_uart_push_rx(RC, f, 32);
    ibus_update();
    CHECK(ibus_in_failsafe());
    /* transmitter back: live again */
    frame(f, STICKS);
    fake_uart_push_rx(RC, f, 32);
    ibus_update();
    CHECK(!ibus_in_failsafe());
    CHECK(ibus_link_ok(3000));
}

/* The receiver's own failsafe frame, as seen on hardware (see ibus.c). */
static const uint16_t NO_SIGNAL[14] = { 0xC5DB, 0xB5DD, 0x23E8, 0xC5DC, 0xF3E8, 0x8414, 1500, 1500,
                                        1500, 1500, 1500, 1500, 1500, 1500 };

static void receive(const uint16_t ch[14], uint32_t at_ms)
{
    uint8_t f[32];
    frame(f, ch);
    fake_time_set_us((uint64_t)at_ms * 1000U);
    fake_uart_push_rx(RC, f, 32);
    ibus_update();
}

/* A good frame at t = 0 (armed, 60% throttle), then "no signal" frames every
 * 7 ms from 7 ms for `ms`.  Returns the ms after the first of them at which the
 * link was reported lost, or -1. */
static int no_signal_for(uint32_t t0, uint32_t ms)
{
    uint16_t fly[14]; memcpy(fly, STICKS, sizeof(fly)); fly[2] = 1600; fly[4] = 2000;
    receive(fly, t0);
    CHECK(ibus_link_ok(t0));
    for (uint32_t t = 0; t < ms; t += 7)
    {
        receive(NO_SIGNAL, t0 + 7 + t);
        CHECK(ibus_in_failsafe());
        if (!ibus_link_ok(t0 + 7 + t))
            return (int)t;
        CHECK_EQ(ibus_read_channel(IBUS_CH_THROTTLE), 1600);    /* held */
        CHECK_EQ(ibus_read_channel(IBUS_CH_AUX1), 2000);
    }
    return -1;
}

static void test_one_no_signal_frame(void)
{
    CHECK_EQ(no_signal_for(10000, 1), -1);
    CHECK(!ibus_no_signal());
    receive(STICKS, 10014);
    CHECK(ibus_link_ok(10014));
    CHECK_EQ(ibus_read_channel(IBUS_CH_AUX1), 1000);     /* a good frame counts at once */
}

static void test_50_ms_no_signal(void)
{
    CHECK_EQ(no_signal_for(20000, 50), -1);
    receive(STICKS, 20060);
    CHECK_EQ(no_signal_for(20067, 60), -1);              /* the 100 ms start again */
}

static void test_200_ms_no_signal(void)
{
    int lost = no_signal_for(30000, 200);
    CHECK(lost >= (int)IBUS_NO_SIGNAL_MS && lost < (int)IBUS_NO_SIGNAL_MS + 7);
    CHECK(ibus_no_signal());
    CHECK_EQ(ibus_read_channel(IBUS_CH_THROTTLE), 1000); /* the preset, not the held value */
    CHECK_EQ(ibus_read_channel(IBUS_CH_AUX1), 1000);
    receive(STICKS, 30300);
    CHECK(ibus_link_ok(30300));
    CHECK(!ibus_no_signal());
}

static void test_real_silence(void)
{
    receive(STICKS, 40000);
    CHECK(ibus_link_ok(40000 + 499));
    CHECK(!ibus_link_ok(40000 + 500));
    CHECK(!ibus_no_signal());                            /* cause: silence */

    /* one "no signal" frame and then silence: 500 ms from the last GOOD frame */
    CHECK_EQ(no_signal_for(50000, 1), -1);
    CHECK(ibus_link_ok(50000 + 499));
    CHECK(!ibus_link_ok(50000 + 500));
    CHECK(!ibus_no_signal());
}

/* Transmitter off from the start: never a link, whatever the receiver sends. */
static void test_no_signal_before_any_good_frame(void)
{
    CHECK_EQ(ibus_init(RC), IBUS_OK);
    receive(NO_SIGNAL, 60000);
    CHECK(!ibus_link_ok(60000));
    CHECK(ibus_no_signal());
}

int main(void)
{
    RUN(test_not_ready);
    RUN(test_good_frame);
    RUN(test_resync_after_garbage);
    RUN(test_bad_checksum_rejected);
    RUN(test_link_timeout);
    RUN(test_failsafe_frames);
    RUN(test_one_no_signal_frame);
    RUN(test_50_ms_no_signal);
    RUN(test_200_ms_no_signal);
    RUN(test_real_silence);
    RUN(test_no_signal_before_any_good_frame);
    TEST_MAIN_END();
}
