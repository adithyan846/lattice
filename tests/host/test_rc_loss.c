/***********************************************************************************
 * FILE ID         : test_rc_loss.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test: how the flight loop reacts to a bad receiver link.
 *
 * Runs the real orchestrator.c and ibus.c.  Receiver frames arrive every 7 ms;
 * the drone is armed by switch and sits at 10% throttle, so a lost link must
 * disarm it.  Checks what the motors do and what the events record.
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "orchestrator.h"
#include "events.h"
#include "ibus.h"
#include "imu.h"
#include "barometer.h"
#include "bmp280.h"
#include "compass.h"
#include "gps.h"
#include "hal_timer.h"
#include "board.h"

/* ---- sensors: a flat, still drone; no GPS, no compass ---- */
int imu_init(void)                              { return 0; }
int imu_update(void)                            { return 0; }
int imu_calibrate(void)                         { return 0; }
imu_device_t imu_device_selected(void)          { return IMU_DEVICE_LSM6DSO; }
const char *imu_device_name(void)               { return "fake"; }
bool imu_get_latest(imu_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->accel_mg[2] = -1000;
    d->timestamp_ms = (uint32_t)hal_time_ms();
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
uint8_t imu_last_device_id(void)                { return 0; }

/* ---- receiver ---- */
typedef enum { SILENT, GOOD, NO_SIGNAL } link_t;
static uint16_t g_throttle = 1000, g_aux1 = 1000;

static void send_frame(link_t kind)
{
    /* the FS-iA6B's own failsafe frame (see ibus.c): its AUX1 preset is OFF */
    static const uint16_t FS[6] = { 0xC5DB, 0xB5DD, 0x23E8, 0xC5DC, 0xF3E8, 0x8414 };
    const uint16_t live[6] = { 1500, 1500, g_throttle, 1500, g_aux1, 1000 };
    uint8_t f[32] = { 0x20, 0x40 };
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 14; i++)
    {
        uint16_t v = i >= 6 ? 1500 : kind == GOOD ? live[i] : FS[i];
        f[2 + 2 * i] = (uint8_t)v;
        f[3 + 2 * i] = (uint8_t)(v >> 8);
    }
    for (int i = 0; i < 30; i++) sum = (uint16_t)(sum - f[i]);
    f[30] = (uint8_t)sum;
    f[31] = (uint8_t)(sum >> 8);
    fake_uart_push_rx(HAL_UART_1, f, 32);
}

static uint32_t now_ms(void) { return (uint32_t)hal_time_ms(); }

/* Run the flight loop (2 ms per step) for ms, with a frame at the start and
 * then every 7 ms.  Returns how many ms the drone stayed armed. */
static uint32_t run(link_t kind, uint32_t ms)
{
    uint32_t start = now_ms(), next = 0, armed = 0;
    while (now_ms() - start < ms)
    {
        if (kind != SILENT && now_ms() - start >= next)
        {
            send_frame(kind);
            next += 7U;
        }
        orchestrator_step();
        if (orchestrator_is_armed())
            armed = now_ms() - start;
    }
    return armed;
}

static uint32_t motor_sum(void)
{
    orchestrator_status_t st;
    orchestrator_get_status(&st);
    return (uint32_t)st.applied_us[0] + st.applied_us[1] + st.applied_us[2] + st.applied_us[3];
}

static void arm(void)
{
    g_throttle = 1000;
    g_aux1 = 1000;
    run(GOOD, 50);
    g_aux1 = 2000;
    run(GOOD, 50);
    g_throttle = 1150;
    run(GOOD, 300);
    CHECK(orchestrator_is_armed());
    CHECK(motor_sum() > 4200U);
}

/* The newest event with this code after event number `after`; false if none. */
static bool find_event(uint16_t after, uint8_t code, event_t *out)
{
    bool found = false;
    for (uint16_t s = after; s != events_latest(); )
    {
        event_t e;
        if (events_get(++s, &e) && e.code == code)
        {
            *out = e;
            found = true;
        }
    }
    return found;
}

static void test_start(void)
{
    (void)orchestrator_init();
    run(GOOD, 5000);                                /* gyro calibration */
    arm();
}

/* One bad message, and 50 ms of them: nothing happens, no event. */
static void test_short_no_signal_is_ignored(void)
{
    event_t e;
    static const uint32_t MS[2] = { 7, 50 };
    for (int i = 0; i < 2; i++)
    {
        uint16_t mark = events_latest();
        uint32_t before = motor_sum();
        CHECK(run(NO_SIGNAL, MS[i]) >= MS[i]);
        CHECK(motor_sum() + 8U > before && motor_sum() < before + 8U);  /* throttle held */
        CHECK(run(GOOD, 100) >= 100);
        CHECK(!find_event(mark, EV_RC_LOST, &e));
        CHECK(!find_event(mark, EV_RC_RESTORED, &e));
    }
}

static void test_long_no_signal_is_a_loss(void)
{
    event_t e;
    uint16_t mark = events_latest();
    uint32_t armed = run(NO_SIGNAL, 200);
    CHECK(armed >= 100 && armed <= 110);
    CHECK_EQ(motor_sum(), 4000);
    CHECK(find_event(mark, EV_RC_LOST, &e));
    CHECK_EQ(e.aux, 1);
    CHECK(e.value <= -100 && e.value >= -115);      /* minus: "no signal" */
    CHECK_EQ(run(GOOD, 50), 0);                     /* switch still ON: stays disarmed */
    CHECK(find_event(mark, EV_RC_RESTORED, &e));
    CHECK_EQ(e.aux, 1);                             /* first loss */
    CHECK(e.value <= -200 && e.value >= -215);
}

static void test_silence_keeps_its_limit(void)
{
    event_t e;
    arm();
    uint16_t mark = events_latest();
    uint32_t armed = run(SILENT, 700);
    CHECK(armed >= 490 && armed <= 502);
    CHECK_EQ(motor_sum(), 4000);
    CHECK(find_event(mark, EV_RC_LOST, &e));
    CHECK(e.value >= 500 && e.value <= 503);        /* plus: silence */
    run(GOOD, 50);
    CHECK(find_event(mark, EV_RC_RESTORED, &e));
    CHECK_EQ(e.aux, 2);                             /* second loss */
    CHECK(e.value >= 700 && e.value <= 710);
}

/* The arm switch in a good frame stops the motors at once, also when "no
 * signal" messages arrive around it. */
static void test_arm_switch_stops_at_once(void)
{
    arm();
    g_aux1 = 1000;
    CHECK(run(GOOD, 7) <= 2);
    CHECK_EQ(motor_sum(), 4000);

    arm();
    run(NO_SIGNAL, 50);
    CHECK(orchestrator_is_armed());
    g_aux1 = 1000;
    send_frame(GOOD);
    CHECK(run(NO_SIGNAL, 20) <= 2);
    CHECK_EQ(motor_sum(), 4000);
}

int main(void)
{
    fake_uart_reset();
    fake_flash_reset();
    fake_pwm_reset();
    fake_time_set_us(1000000);
    fake_time_auto_us(20);                          /* the loop waits for its next tick */
    RUN(test_start);
    RUN(test_short_no_signal_is_ignored);
    RUN(test_long_no_signal_is_a_loss);
    RUN(test_silence_keeps_its_limit);
    RUN(test_arm_switch_stops_at_once);
    TEST_MAIN_END();
}
