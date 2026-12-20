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

int main(void)
{
    RUN(test_not_ready);
    RUN(test_good_frame);
    RUN(test_resync_after_garbage);
    RUN(test_bad_checksum_rejected);
    RUN(test_link_timeout);
    RUN(test_failsafe_frames);
    TEST_MAIN_END();
}
