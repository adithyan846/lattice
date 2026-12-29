/***********************************************************************************
 * FILE ID         : test_preflight_radio.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of the radio build from power-on: the real self
 *                   test, then the real flight loop, with UART2 given to the
 *                   telemetry radio.  (test_preflight_uart2.c does the same for
 *                   the ESP32 build.)
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "fake_sensors.h"
#include "mav_link.h"
#include "orchestrator.h"
#include "params.h"
#include "preflight.h"
#include "tune_link.h"

/* Whole MAVLink v2 packets only; counts the heartbeats and keeps the last
 * system_status byte.  Returns -1 when anything else was sent. */
static int heartbeats(uint8_t *status)
{
    const uint8_t *b = fake_uart_tx(HAL_UART_2);
    uint32_t n = fake_uart_tx_len(HAL_UART_2), i = 0;
    int found = 0;
    while (i < n)
    {
        if (b[i] != 0xFD || i + 12U + b[i + 1U] > n)
            return -1;
        if (b[i + 7U] == 0U && b[i + 8U] == 0U)
        {
            found++;
            *status = b[i + 10U + 7U];
        }
        i += 12U + b[i + 1U];
    }
    return found;
}

static void test_radio_talks_during_the_self_test(void)
{
    preflight_result_t r;
    uint8_t status = 0;
    preflight_run(&r);

    CHECK_EQ(fake_uart_baud(HAL_UART_2), 57600);
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), 1);
    CHECK_EQ(r.gps, PREFLIGHT_SKIP);
    CHECK(heartbeats(&status) >= 5);
    CHECK_EQ(status, 1);                        /* MAV_STATE_BOOT */
}

static void run_s(uint32_t s)
{
    uint64_t end = hal_time_ms() + s * 1000U;
    while (hal_time_ms() < end)
    {
        orchestrator_step();
        tune_link_service();
        mav_link_service();
    }
}

static void test_radio_talks_in_the_flight_loop(void)
{
    uint8_t status = 0;
    g_imu_there = true;
    (void)orchestrator_init();
    params_init();
    tune_link_set_running();
    run_s(5);                                   /* gyro calibration */
    fake_uart_tx_clear(HAL_UART_2);
    run_s(30);
    int n = heartbeats(&status);
    CHECK(n >= 27 && n <= 31);
    CHECK_EQ(status, 3);                        /* MAV_STATE_STANDBY */
    CHECK_EQ(orchestrator_state(), ORCH_STATE_DISARMED);
    CHECK_EQ(fake_uart_baud(HAL_UART_2), 57600);
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), 1);
}

int main(void)
{
    fake_uart_reset();
    fake_flash_reset();
    fake_pwm_reset();
    fake_time_set_us(1000000);
    fake_time_auto_us(20);
    RUN(test_radio_talks_during_the_self_test);
    RUN(test_radio_talks_in_the_flight_loop);
    TEST_MAIN_END();
}
