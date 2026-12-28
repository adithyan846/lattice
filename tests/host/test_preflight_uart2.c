/***********************************************************************************
 * FILE ID         : test_preflight_uart2.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test: the start-up self-test must leave UART2 to the
 *                   ESP32 link when the GPS is off.
 *
 * Runs the real preflight.c, tune_link.c, gps.c and m10q.c.  The sensors
 * answer "not found" and there is no receiver, so the self-test ends in
 * NOT_SAFE; every check still runs, which is all this test needs.
 *
 * The bug: gps_init() searched for the GPS on UART2 at four baud rates and
 * left the port at 57600, so the 250000 baud ESP32 link died at check 3b.
 ***********************************************************************************/
#include "tune_link_helpers.h"
#include "fake_orchestrator.h"
#include "preflight.h"
#include "gps.h"
#include "imu.h"
#include "barometer.h"
#include "bmp280.h"
#include "compass.h"
#include "board.h"

#include <stdlib.h>

/* ---- sensors: nothing connected ---- */
int board_init(void)                            { return 0; }
int imu_init(void)                              { return -1; }
int imu_update(void)                            { return -1; }
bool imu_get_latest(imu_data_t *d)              { (void)d; return false; }
const char *imu_device_name(void)               { return "none"; }
uint8_t imu_last_device_id(void)                { return 0; }
int barometer_init(void)                        { return -1; }
int barometer_update(void)                      { return -1; }
bool barometer_get_latest(barometer_data_t *d)  { (void)d; return false; }
uint8_t bmp280_last_chip_id(void)               { return 0; }
bool bmp280_is_bme280(void)                     { return false; }
int compass_init(void)                          { return COMPASS_ERR_NOT_FOUND; }
int compass_update(void)                        { return COMPASS_ERR_BUS; }
bool compass_get_latest(compass_data_t *d)      { (void)d; return false; }
const char *compass_device_name(void)           { return "none"; }
uint8_t compass_last_device_id(void)            { return 0; }

static frame_t F[2000];

static bool console_has(const char *s)
{
    static char text[FAKE_UART_BUF + 1U];
    uint32_t n = fake_uart_tx_len(HAL_UART_0);
    memcpy(text, fake_uart_tx(HAL_UART_0), n);
    text[n] = '\0';
    return strstr(text, s) != NULL;
}

static void test_uart2_kept_through_self_test(void)
{
    preflight_result_t r;
    preflight_run(&r);

    CHECK_EQ(fake_uart_baud(HAL_UART_2), 250000);
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), 1);  /* set once, never touched again */

    CHECK_EQ(r.gps, PREFLIGHT_SKIP);
    CHECK(console_has("GPS off (UART2 used by ESP32)"));
    CHECK(!console_has("GPS TX"));                  /* no wiring advice */

    /* Nothing but link frames went out: no u-blox set-up bytes. */
    int junk = -1;
    int n = h_frames(UART_ESP, F, 2000, &junk);
    CHECK(n > 0);
    CHECK_EQ(junk, 0);
}

/* The orchestrator calls gps_init() at start and again every 15 s. */
static void test_uart2_kept_after_retries(void)
{
    for (int i = 0; i < 3; i++)
    {
        CHECK(gps_init() < 0);
        CHECK(gps_update() < 0);
    }
    CHECK_EQ(fake_uart_baud(HAL_UART_2), 250000);
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), 1);
}

/* The link still works both ways after the self-test. */
static void test_link_alive_after_self_test(void)
{
    fake_time_auto_us(0);
    tune_link_set_not_safe(0);
    fake_uart_tx_clear(UART_ESP);
    h_send(UART_ESP, C_PING, NULL, 0);
    h_pump(5);
    int n = h_frames(UART_ESP, F, 2000, NULL);
    CHECK(h_find_ack(F, n, C_PING) != NULL);
}

int main(void)
{
    fake_uart_reset();
    fake_flash_reset();
    fake_pwm_reset();
    fake_orch_reset();
    fake_time_set_us(1000000);
    fake_time_auto_us(20);
    RUN(test_uart2_kept_through_self_test);
    RUN(test_uart2_kept_after_retries);
    RUN(test_link_alive_after_self_test);
    TEST_MAIN_END();
}
