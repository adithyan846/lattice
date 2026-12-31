/***********************************************************************************
 * FILE ID         : test_esc.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of devices/esc/esc.c (4 ESC outputs on hal_pwm):
 *                   start at 1000 us, clamp 1000..2000, one frame for all four,
 *                   hang guard setting.  The real timing is in tests/esc_hang_guard.c.
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "esc.h"

static void test_not_ready(void)
{
    uint16_t f[4] = { 1100, 1100, 1100, 1100 };
    CHECK_EQ(esc_write(f), ESC_ERR_NOT_READY);
    CHECK(!esc_is_ready());
}

static void test_init_motors_stopped(void)
{
    fake_pwm_reset();
    CHECK_EQ(esc_init(), ESC_OK);
    CHECK(esc_is_ready());
    for (uint32_t m = 0; m < 4; m++)
        CHECK_EQ(fake_pwm_pulse(m), ESC_MIN_US);
    CHECK_EQ(fake_pwm_write_count(), 1);                 /* all four in one frame */
}

static void test_clamp(void)
{
    uint16_t f[4] = { 0, 999, 2001, 65535 };
    CHECK_EQ(esc_write(f), ESC_OK);
    CHECK_EQ(fake_pwm_pulse(0), 1000);
    CHECK_EQ(fake_pwm_pulse(1), 1000);
    CHECK_EQ(fake_pwm_pulse(2), 2000);
    CHECK_EQ(fake_pwm_pulse(3), 2000);
    uint16_t p;
    CHECK_EQ(esc_get_pulse_us(3, &p), ESC_OK);
    CHECK_EQ(p, 2000);
    CHECK_EQ(esc_write(NULL), ESC_ERR_INVALID);
}

static void test_single_motor_and_disarm(void)
{
    CHECK_EQ(esc_write_all(1200), ESC_OK);
    CHECK_EQ(esc_set_pulse_us(1, 1500), ESC_OK);
    CHECK_EQ(fake_pwm_pulse(0), 1200);
    CHECK_EQ(fake_pwm_pulse(1), 1500);
    CHECK_EQ(esc_set_pulse_us(4, 1500), ESC_ERR_INVALID);
    CHECK_EQ(esc_disarm(), ESC_OK);
    for (uint32_t m = 0; m < 4; m++)
        CHECK_EQ(fake_pwm_pulse(m), ESC_MIN_US);
}

static void test_hang_guard(void)
{
    CHECK_EQ(esc_set_hang_guard(true), ESC_OK);
    CHECK_EQ(fake_pwm_auto_stop(), ESC_HANG_GUARD_FRAMES);
    CHECK_EQ(esc_set_hang_guard(false), ESC_OK);
    CHECK_EQ(fake_pwm_auto_stop(), 0);
}

static void test_guard_lock(void)
{
    uint16_t f[4] = { 1300, 1000, 1000, 1000 };

    /* guard off, as at start-up and in the motor test: a long gap is no cut */
    CHECK_EQ(esc_disarm(), ESC_OK);
    fake_time_advance_ms(5000);
    CHECK_EQ(esc_guard_cut_ms(), 0);
    CHECK_EQ(esc_set_pulse_us(2, 1150), ESC_OK);
    CHECK_EQ(fake_pwm_pulse(2), 1150);

    /* guard on: 194 ms is no cut, 195 ms is */
    CHECK_EQ(esc_set_hang_guard(true), ESC_OK);
    CHECK_EQ(esc_write(f), ESC_OK);
    fake_time_advance_ms(194);
    CHECK_EQ(esc_guard_cut_ms(), 0);
    CHECK_EQ(esc_write(f), ESC_OK);
    fake_time_advance_ms(195);
    CHECK_EQ(esc_write(f), ESC_ERR_GUARD);      /* found by the write itself */
    CHECK_EQ(esc_guard_cut_ms(), 195);

    /* locked: nothing gets through, with the guard off too */
    CHECK_EQ(esc_set_hang_guard(false), ESC_OK);
    CHECK_EQ(esc_write_all(1500), ESC_ERR_GUARD);
    CHECK_EQ(esc_set_pulse_us(1, 1200), ESC_ERR_GUARD);
    for (uint32_t m = 0; m < 4; m++)
        CHECK_EQ(fake_pwm_pulse(m), ESC_MIN_US);
    CHECK_EQ(esc_disarm(), ESC_OK);

    esc_guard_clear();
    CHECK_EQ(esc_write(f), ESC_OK);
    CHECK_EQ(fake_pwm_pulse(0), 1300);
    CHECK_EQ(esc_disarm(), ESC_OK);
}

int main(void)
{
    RUN(test_not_ready);
    RUN(test_init_motors_stopped);
    RUN(test_clamp);
    RUN(test_single_motor_and_disarm);
    RUN(test_hang_guard);
    RUN(test_guard_lock);
    TEST_MAIN_END();
}
