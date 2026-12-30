/***********************************************************************************
 * FILE ID         : test_motor_stop.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test: motors stop before anything waits for the console,
 *                   arming waits for nothing, and a hung IMU read cannot keep the
 *                   motors running for more than 0.2 s.
 *
 * Runs the real orchestrator.c, ibus.c, esc.c and platform pwm.c on a pretend PWM
 * controller.  Taken as given: in one-shot mode it sends RepeatCount frames after
 * each enable and then stops (tests/esc_hang_guard.c checks that on the board).
 * A console write costs 87 us per character here, as at 115200 baud.
 ***********************************************************************************/
/* esc.c must talk to the real pwm.c, not to the one in fake_hal.c */
#define hal_pwm_init            real_pwm_init
#define hal_pwm_write           real_pwm_write
#define hal_pwm_set_pulse_us    real_pwm_set_pulse_us
#define hal_pwm_set_auto_stop   real_pwm_set_auto_stop
#define hal_pwm_start           real_pwm_start
#define hal_pwm_stop            real_pwm_stop
#define hal_pwm_deinit          real_pwm_deinit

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

/* ============================================================================
 * THE PWM CONTROLLER (in place of the board files pwmc.h and config.h)
 * ========================================================================== */
#define _PWMC_H
#define CONFIG_H_
#define SYSTEM_FREQUENCY    100000000UL
typedef unsigned int   UI;
typedef unsigned short US;
typedef unsigned char  UC;
enum { PWM_ONE_SHORT_MODE = 1, PWM_CONTINUOUS_MODE = 2 };
enum { PWM_LEFT_ALIGN, PWM_LOC_INTR_DIS = 0, PWM_OPC_LOW = 0, PWM_OPC_HIGH = 1 };

static struct { UI on, period; UC mode; US repeat; } pw[8];
static bool     pw_on;
static uint32_t pw_start;

static void PWMC_Set_OnOffTime(UC ch, UI t)     { pw[ch].on = t; }
static void PWMC_Set_Period(UC ch, UI t)        { pw[ch].period = t; }
static void PWMC_init(UC ch, UC mode, UC align, UC ie, UC opc, US repeat)
{
    (void)align; (void)ie; (void)opc;
    pw[ch].mode = mode;
    pw[ch].repeat = repeat;
}
static void PWMC_Disable(void)                  { pw_on = false; }
static void PWMC_Enable(void)                   { pw_on = true; pw_start = hal_time_us(); }

#include "../../platform/thejas32/pwm.c"
#include "../../devices/esc/esc.c"

/* Does any motor output still carry a pulse above "stopped" (1000 us)? */
static bool motors_driven(void)
{
    uint32_t since = hal_time_us() - pw_start;
    for (int ch = 0; pw_on && ch < 4; ch++)
        if (pw[ch].on > ESC_MIN_US * 100U &&
            (pw[ch].mode == PWM_CONTINUOUS_MODE ||
             since < pw[ch].repeat * (pw[ch].period / 100U)))
            return true;
    return false;
}

/* ============================================================================
 * SENSORS: a flat, still drone whose IMU can fail or hang
 * ========================================================================== */
typedef enum { IMU_GOOD, IMU_FAILS, IMU_HANGS } imu_mode_t;
#define HANG_MS     650U                        /* one SPI wait, see README.md */

static imu_mode_t imu_mode;
static uint32_t   hangs, driven_max_ms, driven_again;

static void send_rc(void);

int imu_init(void)                              { return imu_mode == IMU_GOOD ? 0 : -1; }
int imu_update(void)
{
    if (imu_mode == IMU_GOOD)
        return 0;
    if (imu_mode == IMU_FAILS)
        return -5;

    /* How long do the motors go on in this hang?  Counted in whole ms. */
    if (hangs++ > 0U && motors_driven())
        driven_again++;
    for (uint32_t ms = 0; ms < HANG_MS; ms++)
    {
        if (motors_driven() && ms + 1U > driven_max_ms)
            driven_max_ms = ms + 1U;
        fake_time_advance_ms(1);
    }
    send_rc();                                  /* the ring buffer kept a good frame */
    return -110;
}
int imu_calibrate(void)                         { return 0; }
imu_device_t imu_device_selected(void)          { return IMU_DEVICE_LSM6DSO; }
const char *imu_device_name(void)               { return "fake"; }
uint8_t imu_last_device_id(void)                { return 0; }
bool imu_get_latest(imu_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->accel_mg[2] = -1000;
    d->valid = true;
    return true;
}
int barometer_init(void)                        { return -1; }
int barometer_update(void)                      { return -1; }
bool barometer_get_latest(barometer_data_t *d)  { (void)d; return false; }
uint8_t bmp280_last_chip_id(void)               { return 0; }
int board_init(void)                            { return 0; }
int compass_init(void)                          { return COMPASS_ERR_NOT_FOUND; }
int compass_update(void)                        { return COMPASS_ERR_BUS; }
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

/* ============================================================================
 * CONSOLE AND FLIGHT LOOP
 * ========================================================================== */
static uint32_t waits, waits_driven, waits_armed;

static void on_console_wait(uint32_t len)
{
    waits++;
    waits_driven += motors_driven();
    waits_armed += orchestrator_is_armed();
    (void)hal_timer_delay_us(87U * len);
}

static uint16_t g_throttle = 1000, g_aux1 = 1000;
static bool     g_no_signal;

static void send_rc(void)
{
    /* the FS-iA6B's own "no signal" frame (see ibus.c) */
    static const uint16_t FS[6] = { 0xC5DB, 0xB5DD, 0x23E8, 0xC5DC, 0xF3E8, 0x8414 };
    const uint16_t live[6] = { 1500, 1500, g_throttle, 1500, g_aux1, 1000 };
    uint8_t f[32] = { 0x20, 0x40 };
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 14; i++)
    {
        uint16_t v = i >= 6 ? 1500U : g_no_signal ? FS[i] : live[i];
        f[2 + 2 * i] = (uint8_t)v;
        f[3 + 2 * i] = (uint8_t)(v >> 8);
    }
    for (int i = 0; i < 30; i++) sum = (uint16_t)(sum - f[i]);
    f[30] = (uint8_t)sum;
    f[31] = (uint8_t)(sum >> 8);
    fake_uart_reset_rx();
    fake_uart_push_rx(HAL_UART_1, f, 32);
}

static uint32_t step_max_us;

static void fly(uint32_t passes, bool receiver)
{
    for (uint32_t k = 0; k < passes; k++)
    {
        if (receiver && k % 4U == 0U)
            send_rc();
        uint32_t t = hal_time_us();
        orchestrator_step();
        t = hal_time_us() - t;
        if (t > step_max_us)
            step_max_us = t;
    }
}

static void arm_and_spin(void)
{
    g_throttle = g_aux1 = 1000;
    fly(100, true);
    g_aux1 = 2000;
    waits = waits_driven = waits_armed = step_max_us = 0;
    fly(25, true);
    CHECK(orchestrator_is_armed());
    CHECK_EQ(waits, 0);                         /* arming waited for nothing */
    CHECK(step_max_us <= 2200U);                /* a pass is 2000 us */
    g_throttle = 1300;
    fly(200, true);
    CHECK(orchestrator_is_armed() && motors_driven());
}

static bool console_has(const char *line)
{
    static char text[FAKE_UART_BUF + 1U];
    uint32_t n = fake_uart_tx_len(HAL_UART_0);
    memcpy(text, fake_uart_tx(HAL_UART_0), n);
    text[n] = '\0';
    fake_uart_tx_clear(HAL_UART_0);
    return strstr(text, line) != NULL;
}

static void check_stopped_before_print(const char *line)
{
    CHECK(!orchestrator_is_armed() && !motors_driven());
    CHECK(waits > 0U);                          /* it did print, and waited ... */
    CHECK_EQ(waits_driven, 0);                  /* ... with the motors stopped  */
    CHECK_EQ(waits_armed, 0);
    CHECK(console_has(line));
}

/* ============================================================================
 * TESTS
 * ========================================================================== */
static void test_arming_line_is_queued(void)
{
    (void)orchestrator_init();
    fly(3000, true);                            /* gyro calibration */
    fake_uart_tx_clear(HAL_UART_0);
    arm_and_spin();
    CHECK(console_has("state -> ARMED"));
}

static void test_receiver_loss(void)
{
    fly(400, false);                            /* silence */
    check_stopped_before_print("RC link lost");

    arm_and_spin();
    g_no_signal = true;
    fly(100, true);
    g_no_signal = false;
    check_stopped_before_print("RC link lost");
}

static void test_switch_off(void)
{
    arm_and_spin();
    g_aux1 = 1000;
    fly(10, true);
    check_stopped_before_print("state -> DISARMED");
}

static void imu_back(void)
{
    imu_mode = IMU_GOOD;
    g_aux1 = g_throttle = 1000;
    fly(6000, true);                            /* found again, calibrated again */
}

static void test_imu_loss(void)
{
    arm_and_spin();
    imu_mode = IMU_FAILS;
    fly(10, true);
    check_stopped_before_print("IMU lost");
    CHECK(orchestrator_state() == ORCH_STATE_FAILSAFE);
    imu_back();
}

static void test_imu_hang(void)
{
    arm_and_spin();
    imu_mode = IMU_HANGS;
    fly(5, false);
    printf("       hung IMU: motors driven at most %u ms into a hang;\n"
           "       KNOWN RISK: driven again after %u of %u hung reads\n",
           driven_max_ms, driven_again, hangs);
    CHECK_EQ(hangs, 5);
    CHECK(driven_max_ms > 0U && driven_max_ms <= 200U);
    check_stopped_before_print("IMU lost");     /* the fifth failed read ends it */
    CHECK(orchestrator_state() == ORCH_STATE_FAILSAFE);
}

int main(void)
{
    fake_uart_reset();
    fake_flash_reset();
    fake_time_set_us(1000000);
    fake_time_auto_us(2);
    fake_uart_on_write(on_console_wait);
    RUN(test_arming_line_is_queued);
    RUN(test_receiver_loss);
    RUN(test_switch_off);
    RUN(test_imu_loss);
    RUN(test_imu_hang);
    TEST_MAIN_END();
}
