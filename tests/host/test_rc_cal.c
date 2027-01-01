/***********************************************************************************
 * FILE ID         : test_rc_cal.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Receiver calibration, from the commands Lattice GCS sends to
 *                   what the flight loop does with the sticks.
 *
 * Runs the real orchestrator.c, gcs_link.c, params.c, param_store.c, rc_cal.c and
 * ibus.c.  The pretend transmitter is a bad one on purpose: throttle and roll
 * swapped, pitch reversed, centres and end points off.
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "orchestrator.h"
#include "gcs_link.h"
#include "tune_link.h"
#include "params.h"
#include "param_store.h"
#include "rc_cal.h"
#include "events.h"
#include "ibus.h"
#include "esc.h"
#include "imu.h"
#include "barometer.h"
#include "bmp280.h"
#include "compass.h"
#include "gps.h"
#include "hal_timer.h"

/* ---- a flat, still drone without barometer, compass or GPS --------------- */
int board_init(void)                            { return 0; }
int imu_init(void)                              { return 0; }
int imu_update(void)                            { return 0; }
int imu_calibrate(void)                         { return 0; }
imu_device_t imu_device_selected(void)          { return IMU_DEVICE_LSM6DSO; }
const char *imu_device_name(void)               { return "fake"; }
uint8_t imu_last_device_id(void)                { return 0; }
bool imu_get_latest(imu_data_t *d)
{
    static uint32_t n;
    memset(d, 0, sizeof(*d));
    d->accel_mg[2] = -1000;
    d->gyro_mdps[0] = (int32_t)(n++ & 1U);
    d->valid = true;
    return true;
}
int barometer_init(void)                        { return -1; }
int barometer_update(void)                      { return -1; }
bool barometer_get_latest(barometer_data_t *d)  { (void)d; return false; }
uint8_t bmp280_last_chip_id(void)               { return 0; }
int compass_init(void)                          { return -1; }
int compass_update(void)                        { return -1; }
compass_device_t compass_device_selected(void)  { return COMPASS_DEVICE_NONE; }
bool compass_get_latest(compass_data_t *d)      { (void)d; return false; }
const char *compass_device_name(void)           { return "none"; }
bool compass_can_background(void)               { return false; }
int compass_bg_start(void)                      { return -1; }
int compass_bg_poll(void)                       { return -1; }
const char *gps_fix_name(gps_fix_t f)           { (void)f; return "-"; }
int gps_init(void)                              { return -1; }
int gps_update(void)                            { return -1; }
bool gps_alive(uint32_t now_ms)                 { (void)now_ms; return false; }
bool gps_get_latest(gps_data_t *d)              { (void)d; return false; }
bool tune_link_feed_usb(uint8_t b)              { (void)b; return false; }
bool tune_link_usb_active(void)                 { return false; }
void thejas32_uart_poll(void)                   { }

/* ---- the transmitter ----------------------------------------------------- */
static uint16_t tx[14];
static bool     tx_on = true;
static uint32_t pass;

static void send_frame(void)
{
    uint8_t f[32] = { 0x20, 0x40 };
    for (int i = 0; i < 14; i++)
    {
        f[2 + 2 * i] = (uint8_t)tx[i];
        f[3 + 2 * i] = (uint8_t)(tx[i] >> 8);
    }
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 30; i++)
        sum = (uint16_t)(sum - f[i]);
    f[30] = (uint8_t)sum;
    f[31] = (uint8_t)(sum >> 8);
    fake_uart_push_rx(HAL_UART_1, f, sizeof(f));
}

/* One pass of main()'s loop = 2 ms; a receiver frame every 4th. */
static void run_ms(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += 2U, pass++)
    {
        fake_uart_reset_rx();
        if (tx_on && (pass & 3U) == 0U)
            send_frame();
        fake_time_advance_ms(2);
        orchestrator_tick((uint32_t)hal_time_us());
        gcs_link_service();
    }
}

static void sticks(uint16_t c1, uint16_t c2, uint16_t c3, uint16_t c4, uint16_t arm)
{
    for (int i = 0; i < 14; i++)
        tx[i] = 1500;
    tx[0] = c1; tx[1] = c2; tx[2] = c3; tx[3] = c4; tx[4] = arm;
    tx[5] = 1000;
    run_ms(60);
}

/* ---- the PC -------------------------------------------------------------- */
static char reply[FAKE_UART_BUF + 1U];

static bool cmd(const char *line, const char *expect)
{
    fake_uart_tx_clear(HAL_UART_0);
    fake_uart_push_rx(HAL_UART_0, (const uint8_t *)line, (uint32_t)strlen(line));
    fake_uart_push_rx(HAL_UART_0, (const uint8_t *)"\r\n", 2);
    gcs_link_service();
    run_ms(200);
    uint32_t n = fake_uart_tx_len(HAL_UART_0);
    memcpy(reply, fake_uart_tx(HAL_UART_0), n);
    reply[n] = '\0';
    bool ok = strstr(reply, expect) != NULL;
    if (!ok)
        printf("       '%s' did not answer '%s'\n", line, expect);
    return ok;
}

static orchestrator_status_t status(void)
{
    orchestrator_status_t s;
    orchestrator_get_status(&s);
    return s;
}

/* Power on; the flash keeps its content. */
static void boot(void)
{
    fake_uart_reset();
    tx_on = true;
    for (int i = 0; i < 14; i++)
        tx[i] = 1500;
    tx[2] = tx[4] = tx[5] = 1000;
    (void)orchestrator_init();
    gcs_link_init();
    params_init();
    param_store_boot_load();
    orchestrator_set_text_status(false);
    rc_cal_end();
    run_ms(6000);                                   /* gyro calibration */
    CHECK_EQ(orchestrator_state(), ORCH_STATE_DISARMED);
}

/* The bad transmitter: throttle on ch1, roll on ch3, pitch reversed. */
static void calibrate(void)
{
    CHECK(cmd("RCCAL START", "$ACK,RCCAL,START"));
    CHECK(cmd("RCCAL SET ROLL 3 1050 1560 1950 0", "$ACK,RCCAL,SET"));
    CHECK(cmd("RCCAL SET PITCH 2 1000 1450 2000 1", "$ACK,RCCAL,SET"));
    CHECK(cmd("RCCAL SET THROTTLE 1 1080 0 1900 0", "$ACK,RCCAL,SET"));
    CHECK(cmd("RCCAL SET YAW 4 1000 1500 2000 0", "$ACK,RCCAL,SET"));
}

#define REST    1080, 1450, 1560, 1500      /* that transmitter, sticks released */

/* ========================================================================== */

static void test_numbers(void)
{
    rc_cal_axis_t c;
    rc_cal_defaults();
    CHECK(rc_cal_valid());
    for (int a = 0; a < RC_AXIS_COUNT; a++)
    {
        rc_cal_get((rc_axis_t)a, &c);
        CHECK_EQ(c.ch, a + 1);
        for (uint16_t us = 1000; us <= 2000; us++)  /* uncalibrated = unchanged */
            CHECK_EQ(rc_cal_apply(&c, (rc_axis_t)a, us), us);
        CHECK_EQ(rc_cal_apply(&c, (rc_axis_t)a, 900), 1000);
        CHECK_EQ(rc_cal_apply(&c, (rc_axis_t)a, 2150), 2000);
        CHECK_EQ(rc_cal_apply(&c, (rc_axis_t)a, 0), 0);
    }

    c = (rc_cal_axis_t){ .ch = 1, .min = 1100, .mid = 1560, .max = 1900, .rev = 0 };
    CHECK_EQ(rc_cal_apply(&c, RC_AXIS_ROLL, 1100), 1000);
    CHECK_EQ(rc_cal_apply(&c, RC_AXIS_ROLL, 1330), 1250);
    CHECK_EQ(rc_cal_apply(&c, RC_AXIS_ROLL, 1560), 1500);
    CHECK_EQ(rc_cal_apply(&c, RC_AXIS_ROLL, 1730), 1750);
    CHECK_EQ(rc_cal_apply(&c, RC_AXIS_ROLL, 1900), 2000);
    c.rev = 1;
    CHECK_EQ(rc_cal_apply(&c, RC_AXIS_ROLL, 1100), 2000);
    CHECK_EQ(rc_cal_apply(&c, RC_AXIS_ROLL, 1560), 1500);
    CHECK_EQ(rc_cal_apply(&c, RC_AXIS_THROTTLE, 1900), 1000);   /* no centre */
    CHECK_EQ(rc_cal_apply(&c, RC_AXIS_THROTTLE, 1500), 1500);
    CHECK_EQ(rc_cal_apply(&c, RC_AXIS_THROTTLE, 0), 0);         /* never "full" */
}

static void test_check(void)
{
    rc_cal_axis_t ok[RC_AXIS_COUNT], c[RC_AXIS_COUNT];
    rc_cal_defaults();
    for (int a = 0; a < RC_AXIS_COUNT; a++)
        rc_cal_get((rc_axis_t)a, &ok[a]);
    CHECK(rc_cal_check(ok) == NULL);

#define BAD(change) memcpy(c, ok, sizeof(c)); change; CHECK(rc_cal_check(c) != NULL)
    BAD(c[0].ch = 2);
    BAD(c[0].ch = 0);
    BAD(c[3].ch = 5);               /* no failsafe marks there */
    BAD(c[1].rev = 2);
    BAD(c[1].min = 1400);
    BAD(c[1].max = 1600);
    BAD(c[2].min = 0);
    BAD(c[3].mid = 1250);
    BAD(c[0].min = 1290; c[0].mid = 1310);
#undef BAD
}

static void test_calibrate_and_save(void)
{
    boot();
    sticks(REST, 1000);
    CHECK(status().throttle > 0);   /* uncalibrated: roll's rest value is throttle */

    calibrate();
    CHECK(cmd("RCCAL SAVE", "$ACK,RCCAL,SAVE"));
    CHECK(cmd("RCCAL GET", "$RCCAL,THROTTLE,1,1080,1500,1900,0*"));
    CHECK(strstr(reply, "$RCCAL,PITCH,2,1000,1450,2000,1*") != NULL);
    /* raw channels first, then the calibrated sticks */
    CHECK(strstr(reply, "$RC,1,1080,1450,1560,1500,1000,1000,1500,1500,1000,1500*") != NULL);
    CHECK_EQ(status().throttle, 0);

    /* after a power cycle, and after "reset to default gains" */
    boot();
    CHECK_EQ(params_reset_defaults(), PARAM_OK);
    sticks(REST, 1000);
    CHECK_EQ(status().throttle, 0);
    sticks(REST, 2000);
    CHECK_EQ(orchestrator_state(), ORCH_STATE_ARMED);
    sticks(1900, 1450, 1560, 1500, 2000);
    CHECK_EQ(status().throttle, FIX16_ONE);
    CHECK_EQ(orchestrator_state(), ORCH_STATE_ARMED);

    /* not while armed */
    CHECK(cmd("RCCAL START", "$NAK,RCCAL,not disarmed"));
    CHECK(cmd("RCCAL SAVE", "$NAK,RCCAL,not disarmed"));
    CHECK_EQ(orchestrator_state(), ORCH_STATE_ARMED);
    CHECK_EQ(status().throttle, FIX16_ONE);

    /* transmitter off: still a lost link */
    tx_on = false;
    run_ms(700);
    CHECK_EQ(orchestrator_state(), ORCH_STATE_DISARMED);
    CHECK_EQ(status().throttle, 0);
    CHECK_EQ(fake_flash_writes_outside_window(), 0);
}

static void test_direction(void)
{
    boot();                                         /* calibration from flash */
    sticks(REST, 1000);
    sticks(REST, 2000);
    CHECK_EQ(orchestrator_state(), ORCH_STATE_ARMED);
    /* pitch is reversed: the raw value falls when the stick goes forward, and
     * forward must read 2000, as on a transmitter that is not reversed */
    sticks(1080, 1000, 1560, 1500, 2000);
    CHECK_EQ(rc_cal_read(RC_AXIS_PITCH), 2000);
    CHECK(status().pitch_rate_sp_dps < 0);          /* forward = nose down */
    sticks(1080, 1450, 1950, 1500, 2000);
    CHECK_EQ(rc_cal_read(RC_AXIS_ROLL), 2000);
    CHECK(status().roll_rate_sp_dps > 0);           /* right = right side down */
}

static void test_sticks_ignored_while_calibrating(void)
{
    fake_flash_reset();
    boot();
    CHECK(cmd("RCCAL START", "$ACK,RCCAL,START"));
    CHECK(cmd("MOTOR 1 1100", "$NAK,MOTOR,calibrating the receiver"));
    sticks(2000, 1000, 2000, 1000, 1000);
    CHECK_EQ(status().throttle, 0);
    sticks(1500, 1500, 1000, 1500, 2000);           /* arm switch flipped */
    run_ms(500);
    CHECK_EQ(orchestrator_state(), ORCH_STATE_DISARMED);

    /* throttle down + yaw left + pitch back is also the level calibration */
    sticks(1500, 1000, 1000, 1000, 1000);
    for (int i = 0; i < 15; i++)
    {
        CHECK(cmd("RCCAL KEEP", "$ACK,RCCAL,KEEP"));
        CHECK(!orchestrator_level_cal_active());
    }

    /* the app is gone: back to normal by itself, but not armed by a switch that
     * was already on */
    sticks(1500, 1500, 1000, 1500, 2000);
    run_ms(RC_CAL_TIMEOUT_MS + 500U);
    CHECK(!rc_cal_active((uint32_t)hal_time_ms()));
    CHECK_EQ(orchestrator_state(), ORCH_STATE_DISARMED);
    sticks(1500, 1500, 1000, 1500, 1000);
    sticks(1500, 1500, 1000, 1500, 2000);
    CHECK_EQ(orchestrator_state(), ORCH_STATE_ARMED);
}

static void test_refusals(void)
{
    fake_flash_reset();
    boot();
    CHECK(cmd("RCCAL SAVE", "$NAK,RCCAL,send RCCAL START first"));
    CHECK(cmd("RCCAL START", "$ACK,RCCAL,START"));
    CHECK(cmd("RCCAL SAVE", "$NAK,RCCAL,not all four sticks received"));
    CHECK(cmd("RCCAL SET ROLL 1 1000", "$NAK,RCCAL,need channel"));
    CHECK(cmd("RCCAL SET NOSE 1 1000 1500 2000 0", "$NAK,RCCAL,unknown stick"));
    calibrate();
    CHECK(cmd("RCCAL SET YAW 3 1000 1500 2000 0", "$ACK,RCCAL,SET"));
    CHECK(cmd("RCCAL SAVE", "$NAK,RCCAL,two sticks on one channel"));
    CHECK_EQ(fake_flash_erase_count(), 0);

    /* flash fails: the old calibration stays in use */
    calibrate();
    fake_flash_fail_erase(true);
    CHECK(cmd("RCCAL SAVE", "$NAK,RCCAL,could not write the flash"));
    fake_flash_fail_erase(false);
    rc_cal_axis_t c;
    rc_cal_get(RC_AXIS_ROLL, &c);
    CHECK_EQ(c.ch, 1);

    CHECK(cmd("RCCAL CANCEL", "$ACK,RCCAL,CANCEL"));
    tx_on = false;
    run_ms(700);
    CHECK(cmd("RCCAL START", "$NAK,RCCAL,no receiver signal"));
    CHECK(strstr(cmd("PING", "$ACK,PING") ? reply : "", "$NAK") == NULL);
}

static void test_unusable_values_block_arming(void)
{
    fake_flash_reset();
    boot();
    int32_t id = params_find("RC_ROLL_CH"), applied;
    CHECK(id >= 0);
    CHECK_EQ(params_set((uint16_t)id, 2, &applied), PARAM_OK);  /* = pitch's channel */
    CHECK(!rc_cal_valid());
    sticks(1500, 1500, 1000, 1500, 1000);
    sticks(1500, 1500, 1000, 1500, 2000);
    CHECK_EQ(orchestrator_state(), ORCH_STATE_DISARMED);
    event_t e;
    bool told = false;
    for (uint16_t s = events_latest(); s > 0 && events_get(s, &e); s--)
        told = told || (e.code == EV_ARM_REFUSED && e.aux == EV_ARM_RC_CAL);
    CHECK(told);

    CHECK_EQ(params_set((uint16_t)id, 1, &applied), PARAM_OK);
    sticks(1500, 1500, 1000, 1500, 1000);
    sticks(1500, 1500, 1000, 1500, 2000);
    CHECK_EQ(orchestrator_state(), ORCH_STATE_ARMED);
}

static void test_byte_count(void)
{
    (void)ibus_init(HAL_UART_1);
    CHECK_EQ(ibus_byte_count(), 0);
    fake_uart_reset_rx();
    fake_uart_push_rx(HAL_UART_1, (const uint8_t *)"not ibus", 8);
    (void)ibus_update();
    CHECK_EQ(ibus_byte_count(), 8);
    CHECK_EQ(ibus_frame_count(), 0);
}

int main(void)
{
    fake_time_set_us(1000000);
    fake_pwm_reset();
    fake_flash_reset();
    RUN(test_numbers);
    RUN(test_check);
    RUN(test_calibrate_and_save);
    RUN(test_direction);
    RUN(test_sticks_ignored_while_calibrating);
    RUN(test_refusals);
    RUN(test_unusable_values_block_arming);
    RUN(test_byte_count);
    TEST_MAIN_END();
}
