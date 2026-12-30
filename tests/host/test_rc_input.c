/***********************************************************************************
 * FILE ID         : test_rc_input.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of the receiver interface: channel order and
 *                   directions.  Built twice: iBUS with the standard order, and
 *                   (test_rc_input_ppm.c) PPM with another order and three
 *                   channels turned round.
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "rc_input.h"
#include "rc_config.h"
#include "hal_timer.h"
#include "board.h"

static uint32_t now_ms(void) { return (uint32_t)hal_time_ms(); }

/* CH1..CH8 as the receiver sends them */
static const uint16_t RX[8] = { 1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800 };

static void send(void)
{
#if RC_PPM
    static uint32_t t;
    if (t == 0U)
    {
        t = hal_time_us();
        fake_edge_push(t, false);
        fake_edge_push(t += 8000U, false);
    }
    for (int i = 0; i <= 8; i++)
        fake_edge_push(t += i < 8 ? RX[i] : 8000U, false);
    fake_time_set_us(t + 200U);
#else
    uint8_t f[32] = { 0x20, 0x40 };
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 14; i++)
    {
        uint16_t v = i < 8 ? RX[i] : 1500U;
        f[2 + 2 * i] = (uint8_t)v;
        f[3 + 2 * i] = (uint8_t)(v >> 8);
    }
    for (int i = 0; i < 30; i++) sum = (uint16_t)(sum - f[i]);
    f[30] = (uint8_t)sum;
    f[31] = (uint8_t)(sum >> 8);
    fake_uart_push_rx(HAL_UART_1, f, 32);
#endif
}

static void test_before_any_frame(void)
{
    CHECK_EQ(rc_input_init(), 0);
    CHECK(!rc_input_link_ok(now_ms()));
    /* 0 also when a channel is turned round: 3000 would be "full on" */
    for (uint8_t c = 0; c < RC_CHANNELS; c++)
        CHECK_EQ(rc_input_channel(c), 0);
}

static void test_order_and_direction(void)
{
    static const int MAP[RC_CHANNELS][2] = {
        { RC_MAP_ROLL, RC_REV_ROLL }, { RC_MAP_PITCH, RC_REV_PITCH },
        { RC_MAP_THROTTLE, RC_REV_THROTTLE }, { RC_MAP_YAW, RC_REV_YAW },
        { RC_MAP_ARM, RC_REV_ARM }, { RC_MAP_MODE, RC_REV_MODE },
        { RC_MAP_MISSION, RC_REV_MISSION }, { RC_MAP_RTL, RC_REV_RTL } };
    for (int i = 0; i < 6; i++)
    {
        send();
        (void)rc_input_update();
    }
    CHECK(rc_input_link_ok(now_ms()));
    CHECK_EQ(rc_input_frame_count(), 6);
    for (uint8_t c = 0; c < RC_CHANNELS; c++)
    {
        uint16_t raw = RX[MAP[c][0] - 1];
        CHECK_EQ(rc_input_channel(c), MAP[c][1] ? 3000 - raw : raw);
    }
    CHECK_EQ(rc_input_channel(RC_CHANNELS), 0);
#if RC_PPM
    CHECK_EQ(rc_input_channel(RC_CH_THROTTLE), 1100);       /* CH1 */
    CHECK_EQ(rc_input_channel(RC_CH_ROLL), 1700);           /* CH3, turned round */
    CHECK_EQ(rc_input_channel(RC_CH_ARM), 1500);
#else
    CHECK_EQ(rc_input_channel(RC_CH_ROLL), 1100);
    CHECK_EQ(rc_input_channel(RC_CH_ARM), 1500);
    CHECK_EQ(rc_input_channel(RC_CH_RTL), 1800);
#endif
}

static void test_the_right_port_is_used(void)
{
#if RC_PPM
    CHECK_EQ(fake_edge_pin(), 3);
    CHECK_EQ(fake_uart_init_count(HAL_UART_1), 0);          /* left to the GPS */
#else
    CHECK_EQ(fake_edge_pin(), -1);
    CHECK_EQ(fake_uart_init_count(HAL_UART_1), 1);
#endif
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), 0);
}

int main(void)
{
    fake_uart_reset();
    fake_edge_reset();
    fake_time_set_us(1000000);
    RUN(test_before_any_frame);
    RUN(test_order_and_direction);
    RUN(test_the_right_port_is_used);
    TEST_MAIN_END();
}
