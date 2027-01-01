/***********************************************************************************
 * FILE ID         : test_arm_checks.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test: arming and level calibration are refused while the
 *                   attitude estimate cannot be trusted, arming also after a
 *                   failed gyro calibration, each with its own reason.
 *
 * Runs the real orchestrator.c and attitude.c.  There is no receiver: the test
 * asks for arming through the API, as the arm switch does.
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "orchestrator.h"
#include "events.h"
#include "imu.h"
#include "barometer.h"
#include "bmp280.h"
#include "compass.h"
#include "gps.h"
#include "hal_timer.h"
#include "board.h"

#include <math.h>

/* ---- IMU: the test sets the tilt and the length of the accelerometer reading;
 * the gyro reads zero, or shakes ---- */
static double g_roll, g_pitch, g_size = 1.0;    /* deg, deg, g */
static bool   g_shaking;

int imu_init(void)                              { return 0; }
int imu_update(void)                            { return 0; }
int imu_calibrate(void)                         { return 0; }
imu_device_t imu_device_selected(void)          { return IMU_DEVICE_LSM6DSO; }
const char *imu_device_name(void)               { return "fake"; }
uint8_t imu_last_device_id(void)                { return 0; }
bool imu_get_latest(imu_data_t *d)
{
    static int n;
    const double R = 3.14159265358979 / 180.0;
    memset(d, 0, sizeof(*d));
    d->accel_mg[0] = (int32_t)lround(1000.0 * g_size * sin(g_pitch * R));
    d->accel_mg[1] = (int32_t)lround(-1000.0 * g_size * cos(g_pitch * R) * sin(g_roll * R));
    d->accel_mg[2] = (int32_t)lround(-1000.0 * g_size * cos(g_pitch * R) * cos(g_roll * R));
    if (g_shaking)
        d->gyro_mdps[1] = (n++ & 1) ? 10000 : -10000;
    d->valid = true;
    return true;
}
int barometer_init(void)                        { return 0; }
int barometer_start_continuous(void)            { return 0; }
int barometer_poll(void)                        { return 0; }
int barometer_update(void)                      { return 0; }
uint8_t bmp280_last_chip_id(void)               { return 0; }
int board_init(void)                            { return 0; }
bool barometer_get_latest(barometer_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->timestamp_ms = (uint32_t)hal_time_ms();
    d->valid = true;
    return true;
}
int compass_init(void)                          { return COMPASS_ERR_NOT_FOUND; }
int compass_update(void)                        { return COMPASS_ERR_BUS; }
bool compass_can_background(void)               { return false; }
int compass_bg_start(void)                      { return COMPASS_ERR_NOT_FOUND; }
int compass_bg_poll(void)                       { return COMPASS_ERR_BUS; }
bool compass_get_latest(compass_data_t *d)      { (void)d; return false; }
const char *compass_device_name(void)           { return "none"; }
bool gps_enabled(void)                          { return false; }
bool gps_ready(void)                            { return false; }
int gps_update(void)                            { return -1; }
bool gps_get_latest(gps_data_t *d)              { (void)d; return false; }
bool gps_alive(uint32_t now_ms)                 { (void)now_ms; return false; }
uint32_t gps_baud(void)                         { return 0; }
const char *gps_device_name(void)               { return "none"; }
const char *gps_fix_name(gps_fix_t fix)         { (void)fix; return "none"; }

/* ---- helpers ---- */
static void run(uint32_t ms)
{
    for (uint32_t k = 0; k < ms / 2U; k++)      /* 2 ms per step */
        orchestrator_step();
}

static void start(void)
{
    g_roll = g_pitch = 0.0;
    g_size = 1.0;
    (void)orchestrator_init();
    run(4000);                                  /* gyro calibration, 1 s per attempt */
    CHECK(orchestrator_state() == ORCH_STATE_DISARMED);
}

static void pose(double roll, double pitch, double size)
{
    g_roll = roll;
    g_pitch = pitch;
    g_size = size;
    run(100);                                   /* the accelerometer filter follows */
}

static bool console_has(const char *line)
{
    static char text[FAKE_UART_BUF + 1U];
    uint32_t n = fake_uart_tx_len(HAL_UART_0);
    memcpy(text, fake_uart_tx(HAL_UART_0), n);
    text[n] = '\0';
    return strstr(text, line) != NULL;
}

/* aux of the newest event with this code after event number `after`, or -1 */
static int event_aux(uint16_t after, uint8_t code)
{
    int aux = -1;
    for (uint16_t s = after; s != events_latest(); )
    {
        event_t e;
        if (events_get(++s, &e) && e.code == code)
            aux = e.aux;
    }
    return aux;
}

/* One flip of the arm switch.  0 = armed (and disarmed again), else the reason. */
static int try_arm(void)
{
    uint16_t mark = events_latest();
    fake_uart_tx_clear(HAL_UART_0);
    orchestrator_request_arm(false);
    orchestrator_request_arm(true);
    run(10);
    bool armed = orchestrator_is_armed();
    int reason = event_aux(mark, EV_ARM_REFUSED);
    CHECK(armed == (reason == -1));
    orchestrator_request_arm(false);
    run(10);
    return armed ? 0 : reason;
}

/* 0 = started and finished well, else what orchestrator_level_cal_start() said */
static int try_level(int *aux)
{
    uint16_t mark = events_latest();
    fake_uart_tx_clear(HAL_UART_0);
    int ret = orchestrator_level_cal_start();
    *aux = event_aux(mark, EV_LEVEL_CAL);
    CHECK(orchestrator_level_cal_active() == (ret == 0));
    run(1200);
    if (ret == 0)
        CHECK_EQ(orchestrator_level_cal_result(NULL), ORCH_LEVEL_OK);
    return ret;
}

/* ---- tests ---- */
static void test_defaults(void)
{
    start();
    CHECK_EQ(orchestrator_get_iterm_takeoff(), F16(0.50));
    CHECK_EQ(try_arm(), 0);
}

/* The accelerometer jumps, the gyro saw nothing: the estimate is wrong by almost
 * the whole jump.  2.5 deg is accepted, 3.5 deg is not, on both axes and signs. */
static void test_estimate_off(void)
{
    static const double DIR[4][2] = { { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 } };
    for (int i = 0; i < 4; i++)
    {
        start();
        pose(2.5 * DIR[i][0], 2.5 * DIR[i][1], 1.0);
        CHECK_EQ(try_arm(), 0);
        start();
        pose(3.5 * DIR[i][0], 3.5 * DIR[i][1], 1.0);
        CHECK_EQ(try_arm(), EV_ARM_UNSETTLED);
        CHECK(console_has("arm refused: roll/pitch estimate not settled"));
    }
}

/* Kept still, the estimate catches up and arming works again. */
static void test_estimate_settles(void)
{
    start();
    pose(10.0, 0.0, 1.0);
    CHECK_EQ(try_arm(), EV_ARM_UNSETTLED);
    run(10000);
    CHECK_EQ(try_arm(), 0);
}

/* A real tilt still gets its own reason. */
static void test_tilt_reason_kept(void)
{
    start();
    pose(40.0, 0.0, 1.0);
    run(30000);
    CHECK_EQ(try_arm(), EV_ARM_TILTED);
}

static void test_not_1g(void)
{
    static const double BAD[4] = { 0.0, 0.85, 1.15, 2.0 };
    start();
    for (int i = 0; i < 4; i++)
    {
        pose(0.0, 0.0, BAD[i]);
        CHECK_EQ(try_arm(), EV_ARM_NOT_1G);
        CHECK(console_has("arm refused: accelerometer not near 1 g"));
    }
    pose(0.0, 0.0, 0.95);
    CHECK_EQ(try_arm(), 0);
    pose(0.0, 0.0, 1.05);
    CHECK_EQ(try_arm(), 0);
}

static void test_level_calibration(void)
{
    int aux;
    start();
    CHECK_EQ(try_level(&aux), 0);

    fix16_t r0, p0, r1, p1;
    orchestrator_get_level_trim(&r0, &p0);
    pose(5.0, 0.0, 1.0);
    CHECK_EQ(try_level(&aux), -3);
    CHECK_EQ(aux, EV_LEVEL_UNSETTLED);
    CHECK(console_has("level calibration refused: roll/pitch estimate not settled"));

    pose(0.0, 0.0, 1.2);
    CHECK_EQ(try_level(&aux), -4);
    CHECK_EQ(aux, EV_LEVEL_NOT_1G);
    CHECK(console_has("level calibration refused: accelerometer not near 1 g"));

    orchestrator_get_level_trim(&r1, &p1);
    CHECK(r0 == r1 && p0 == p1);                /* a refusal leaves the trim alone */
}

/* Shaken through all three attempts: DISARMED, but no arming until a restart. */
static void test_gyro_calibration_failed(void)
{
    g_shaking = true;
    start();
    CHECK(console_has("bias left at zero"));
    g_shaking = false;
    run(20000);
    CHECK_EQ(try_arm(), EV_ARM_GYRO_CAL);
    CHECK(console_has("arm refused: gyro calibration failed - keep still and restart"));

    start();                                    /* restarted, kept still */
    CHECK_EQ(try_arm(), 0);
}

int main(void)
{
    fake_uart_reset();
    fake_flash_reset();
    fake_pwm_reset();
    fake_time_set_us(1000000);
    fake_time_auto_us(20);                      /* the loop waits for its next tick */
    RUN(test_defaults);
    RUN(test_estimate_off);
    RUN(test_estimate_settles);
    RUN(test_tilt_reason_kept);
    RUN(test_not_1g);
    RUN(test_level_calibration);
    RUN(test_gyro_calibration_failed);
    TEST_MAIN_END();
}
