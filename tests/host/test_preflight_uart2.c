/***********************************************************************************
 * FILE ID         : test_preflight_uart2.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test: the start-up self-test must leave UART2 to the
 *                   ESP32 link when the GPS is off, and so must the flight
 *                   loop afterwards.
 *
 * Runs the real preflight.c, orchestrator.c, tune_link.c, gps.c and m10q.c.
 * In the self-test the sensors answer "not found" and there is no receiver,
 * so it ends in NOT_SAFE; every check still runs, which is all this test
 * needs.  For the flight loop a flat, still IMU is "plugged in", so the
 * orchestrator calibrates and waits DISARMED as on the bench.
 *
 * The bug: gps_init() searched for the GPS on UART2 at four baud rates and
 * left the port at 57600, so the 250000 baud ESP32 link died at check 3b.
 ***********************************************************************************/
#include "tune_link_helpers.h"
#include "orchestrator.h"
#include "params.h"
#include "preflight.h"
#include "gps.h"
#include "imu.h"
#include "barometer.h"
#include "bmp280.h"
#include "compass.h"
#include "hal_timer.h"
#include "board.h"

#include <stdlib.h>

/* ---- sensors: nothing connected, except the IMU once g_imu_there is set ---- */
static bool g_imu_there;
int board_init(void)                            { return 0; }
int imu_init(void)                              { return g_imu_there ? 0 : -1; }
int imu_update(void)                            { return g_imu_there ? 0 : -1; }
int imu_calibrate(void)                         { return 0; }
imu_device_t imu_device_selected(void)
{
    return g_imu_there ? IMU_DEVICE_LSM6DSO : IMU_DEVICE_NONE;
}
bool imu_get_latest(imu_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->accel_mg[2] = -1000;                     /* flat and still, FRD */
    d->timestamp_ms = (uint32_t)hal_time_ms();
    d->valid = g_imu_there;
    return g_imu_there;
}
const char *imu_device_name(void)               { return "none"; }
uint8_t imu_last_device_id(void)                { return 0; }
int barometer_init(void)                        { return -1; }
int barometer_update(void)                      { return -1; }
int barometer_start_continuous(void)            { return -1; }
int barometer_poll(void)                        { return -1; }
bool barometer_get_latest(barometer_data_t *d)  { (void)d; return false; }
uint8_t bmp280_last_chip_id(void)               { return 0; }
bool bmp280_is_bme280(void)                     { return false; }
int compass_init(void)                          { return COMPASS_ERR_NOT_FOUND; }
int compass_update(void)                        { return COMPASS_ERR_BUS; }
bool compass_can_background(void)               { return false; }
int compass_bg_start(void)                      { return COMPASS_ERR_BUS; }
int compass_bg_poll(void)                       { return COMPASS_ERR_BUS; }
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

static int console_count(const char *s)
{
    const uint8_t *text = fake_uart_tx(HAL_UART_0);
    uint32_t n = fake_uart_tx_len(HAL_UART_0), len = (uint32_t)strlen(s);
    int found = 0;
    for (uint32_t i = 0; i + len <= n; i++)
        found += memcmp(&text[i], s, len) == 0;
    return found;
}

/* 60 s on the bench, disarmed, with the main loop's own calls.  The GPS retry
 * comes every 15 s: it must neither touch UART2 nor print its line. */
static void test_uart2_kept_for_60_s_disarmed(void)
{
    orchestrator_status_t st;
    uint32_t ticks = 0;
    int junk_total = 0, silent = 0, gps_lines = 0, not_disarmed = 0;

    g_imu_there = true;
    fake_uart_tx_clear(HAL_UART_0);
    (void)orchestrator_init();
    params_init();
    tune_link_set_running();
    CHECK_EQ(console_count("GPS not available"), 1);        /* said once, at start */

    for (int32_t s = -5; s < 60; s++)       /* 5 s first for the gyro calibration */
    {
        fake_uart_tx_clear(HAL_UART_0);
        fake_uart_tx_clear(UART_ESP);
        h_send(UART_ESP, C_PING, NULL, 0);
        uint64_t end = hal_time_ms() + 1000U;
        while (hal_time_ms() < end)
        {
            orchestrator_step();
            ticks += s >= 0;
            tune_link_service();
            orchestrator_get_status(&st);
            not_disarmed += s >= 0 && st.state != ORCH_STATE_DISARMED;
        }
        int junk = -1;
        silent += h_frames(UART_ESP, F, 2000, &junk) <= 0;
        junk_total += junk;
        gps_lines += console_count("GPS not available");
    }
    CHECK(ticks > 29000U && ticks < 31000U);    /* really 60 s at 500 Hz */
    CHECK_EQ(not_disarmed, 0);
    CHECK_EQ(fake_uart_baud(HAL_UART_2), 250000);
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), 1);
    CHECK_EQ(silent, 0);                        /* the link spoke every second */
    CHECK_EQ(junk_total, 0);
    CHECK_EQ(gps_lines, 0);
}

int main(void)
{
    fake_uart_reset();
    fake_flash_reset();
    fake_pwm_reset();
    fake_time_set_us(1000000);
    fake_time_auto_us(20);
    RUN(test_uart2_kept_through_self_test);
    RUN(test_uart2_kept_after_retries);
    RUN(test_link_alive_after_self_test);
    fake_time_auto_us(20);
    RUN(test_uart2_kept_for_60_s_disarmed);
    TEST_MAIN_END();
}
