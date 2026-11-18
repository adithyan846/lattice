/***********************************************************************************
 * FILE ID         : main.c
 * VERSION         : 1.3.0 (HAL)
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : HAL bring-up test. Same behaviour as tests/motors_sensors.c
 *                   (BMP280 + LSM6DSO + one-shot 4x ESC bench test) but every
 *                   hardware access goes through the Lattice HAL:
 *
 *                     hal_gpio  -> LED heartbeat
 *                     hal_uart  -> console
 *                     hal_timer -> loop pacing
 *                     hal_pwm   -> ESC output (no BSP pwmc here)
 *                     board_init -> hal_i2c + hal_spi sensor buses
 *                     barometer / imu interfaces -> BMP280 / LSM6DSO drivers
 *
 *                   Nothing in this file includes pwmc.h, config.h or any other
 *                   VEGA BSP header. If it builds and runs, the HAL works.
 *
 * MOTOR TEST (runs once after boot, then motors stay at 1000 us):
 *   1. All ESCs 1000 us for 5 s            -> ESCs arm (arming tones)
 *   2. M1 1100 us 2 s, pause 1 s           -> check motor order / direction
 *   3. M2 1100 us 2 s, pause 1 s
 *   4. M3 1100 us 2 s, pause 1 s
 *   5. M4 1100 us 2 s, pause 1 s
 *   6. All 1100 us 2 s
 *   7. All step up 1150 -> 1200 -> 1250 us, 2 s each, then 1000 us
 *   8. All 1000 us forever                 -> "motor test done"
 *
 *   Steps are timed by counting main-loop passes (LOOP_PERIOD_MS each), not
 *   hal_time_ms(). Max output is MOTOR_STEP3_US (1250 us); no full-throttle ramp.
 *   Set MOTOR_TEST_ENABLE to 0 to keep the ESCs at 1000 us only.
 *
 *   >>> PROPS OFF <<<
 ***********************************************************************************/

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "hal_gpio.h"
#include "hal_timer.h"
#include "hal_uart.h"
#include "hal_pwm.h"

#include "barometer.h"
#include "bmp280.h"
#include "imu.h"
#include "lsm6dso.h"

#include "board.h"

/* ============================================================================
 * APPLICATION CONFIGURATION
 * ========================================================================== */

#define APP_VERSION             "1.3.0 (HAL)"
#define LED_PIN                 BOARD_LED_RED_PIN
#define LOOP_PERIOD_MS          500
#define IMU_RETRY_LOOPS         6       /* retry a failed IMU init every ~3 s */

/* ============================================================================
 * MOTOR / ESC CONFIGURATION
 * ========================================================================== */

#define MOTOR_TEST_ENABLE       1       /* 0 = hold all ESCs at 1000 us only   */

#define NUM_MOTORS              4       /* hal_pwm CH0..CH3 = header PWM0..PWM3 */

#define ESC_MIN_US              1000U   /* disarmed / zero throttle            */
#define ESC_MAX_US              2000U   /* hard clamp, never reached in test   */
#define MOTOR_TEST_US           1100U   /* low spin; raise to 1150-1200 if a
                                           motor does not start                */
#define MOTOR_STEP1_US          1150U   /* short all-motor step-up             */
#define MOTOR_STEP2_US          1200U
#define MOTOR_STEP3_US          1250U   /* highest value the test ever sends   */

#define ESC_ARM_HOLD_MS         5000U
#define MOTOR_SPIN_MS           2000U
#define MOTOR_PAUSE_MS          1000U

#define PWM_PERIOD_US           20000U  /* 50 Hz, ESC/servo standard frame     */

/* ============================================================================
 * UART PRINT HELPERS
 * ========================================================================== */

static void uart_print(const char *s)
{
    hal_uart_write(HAL_UART_0, (const uint8_t *)s, strlen(s));
}

static void uart_print_int(int32_t v)
{
    char buf[16];
    if (v < 0) {
        uart_print("-");
        v = -v;
    }
    int i = 0;
    do { buf[i++] = '0' + (v % 10); v /= 10; } while (v > 0);
    while (i--) hal_uart_write(HAL_UART_0, (const uint8_t *)&buf[i], 1);
}

static void uart_print_centi(int32_t centi)
{
    uint32_t mag = (centi < 0) ? (uint32_t)(-centi) : (uint32_t)centi;
    if (centi < 0) uart_print("-");
    uart_print_int(mag / 100);
    uart_print(".");
    uart_print_int((mag % 100) / 10);
    uart_print_int(mag % 10);
}

static void uart_print_u32(uint32_t v)
{
    char buf[12];
    int i = 0;
    do { buf[i++] = '0' + (v % 10); v /= 10; } while (v > 0);
    while (i--) hal_uart_write(HAL_UART_0, (const uint8_t *)&buf[i], 1);
}

static void uart_print_hex8(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    char text[2] = { hex[(v >> 4) & 0x0F], hex[v & 0x0F] };
    hal_uart_write(HAL_UART_0, (const uint8_t *)text, 2);
}

/* Print three milli-unit values with two decimals (e.g. 1234 -> 1.23). */
static void uart_print_milli3(const char *label, const int32_t v[3])
{
    static const char axis[3] = { 'X', 'Y', 'Z' };

    uart_print(label);
    for (int i = 0; i < 3; i++) {
        char name[4] = { ' ', axis[i], '=', '\0' };
        uart_print(name);
        uart_print_centi(v[i] / 10);
    }
}

/* ============================================================================
 * ESC OUTPUT (hal_pwm)
 *
 * hal_pwm_write() applies all four pulse widths in one controller cycle,
 * which is what the hardware requires: the PWMC does not latch a new value on
 * a running channel, so every update is a single disable -> reload -> enable.
 * Only called when the output actually changes, not every loop.
 * ========================================================================== */

static uint16_t g_motor_us[NUM_MOTORS];
static bool     g_pwm_ready = false;
static int      g_pwm_error = 0;

static void esc_write(const uint16_t us[NUM_MOTORS])
{
    uint32_t frame[NUM_MOTORS];

    for (uint32_t ch = 0; ch < NUM_MOTORS; ch++) {
        uint32_t v = us[ch];
        if (v < ESC_MIN_US) v = ESC_MIN_US;
        if (v > ESC_MAX_US) v = ESC_MAX_US;
        g_motor_us[ch] = (uint16_t)v;
        frame[ch] = v;
    }

    if (!g_pwm_ready) return;

    int ret = hal_pwm_write(frame, NUM_MOTORS);
    if (ret != 0 && g_pwm_error == 0) g_pwm_error = ret;
}

static void esc_write_all(uint16_t us)
{
    const uint16_t v[NUM_MOTORS] = { us, us, us, us };
    esc_write(v);
}

/* Programme the four ESC channels. Must run before anything slow (sensor init,
 * UART banners) so the ESCs see a valid 1000 us pulse as early as possible. */
static void esc_init(void)
{
    g_pwm_ready = true;

    for (uint32_t ch = 0; ch < NUM_MOTORS; ch++) {
        hal_pwm_config_t cfg = {
            .period_us = PWM_PERIOD_US,
            .pulse_us  = ESC_MIN_US,
            .idle_high = false,
        };

        int ret = hal_pwm_init((hal_pwm_ch_t)ch, &cfg);
        if (ret != 0) {
            g_pwm_ready = false;
            if (g_pwm_error == 0) g_pwm_error = ret;
        }
    }

    /* One frame across all channels (and a no-op re-arm if init failed). */
    esc_write_all(ESC_MIN_US);
}

static void uart_print_motors(void)
{
    uart_print("motors[us] M1=");
    uart_print_u32(g_motor_us[0]);
    uart_print(" M2=");
    uart_print_u32(g_motor_us[1]);
    uart_print(" M3=");
    uart_print_u32(g_motor_us[2]);
    uart_print(" M4=");
    uart_print_u32(g_motor_us[3]);
    uart_print("\r\n");
}

/* ============================================================================
 * MOTOR TEST SEQUENCE (non-blocking, one-shot)
 * ========================================================================== */

typedef struct {
    const char *label;
    uint16_t    us[NUM_MOTORS];
    uint32_t    duration_ms;
} motor_step_t;

#define L   ESC_MIN_US
#define T   MOTOR_TEST_US
#define S1  MOTOR_STEP1_US
#define S2  MOTOR_STEP2_US
#define S3  MOTOR_STEP3_US

static const motor_step_t motor_steps[] = {
    { "arming: all 1000 us",  { L, L, L, L }, ESC_ARM_HOLD_MS },
    { "M1 spin",              { T, L, L, L }, MOTOR_SPIN_MS   },
    { "pause",                { L, L, L, L }, MOTOR_PAUSE_MS  },
    { "M2 spin",              { L, T, L, L }, MOTOR_SPIN_MS   },
    { "pause",                { L, L, L, L }, MOTOR_PAUSE_MS  },
    { "M3 spin",              { L, L, T, L }, MOTOR_SPIN_MS   },
    { "pause",                { L, L, L, L }, MOTOR_PAUSE_MS  },
    { "M4 spin",              { L, L, L, T }, MOTOR_SPIN_MS   },
    { "pause",                { L, L, L, L }, MOTOR_PAUSE_MS  },
    { "all spin",             { T, T, T, T }, MOTOR_SPIN_MS   },
    { "all step-up 1150 us",  { S1, S1, S1, S1 }, MOTOR_SPIN_MS },
    { "all step-up 1200 us",  { S2, S2, S2, S2 }, MOTOR_SPIN_MS },
    { "all step-up 1250 us",  { S3, S3, S3, S3 }, MOTOR_SPIN_MS },
};

#undef L
#undef T
#undef S1
#undef S2
#undef S3

#define MOTOR_STEP_COUNT  (sizeof(motor_steps) / sizeof(motor_steps[0]))

/* Loop passes needed for a duration (rounded up, at least 1) */
#define MS_TO_LOOPS(ms)   (((ms) + LOOP_PERIOD_MS - 1U) / LOOP_PERIOD_MS)

static uint32_t g_step = 0;
static uint32_t g_step_loops = 0;     /* loop passes spent in current step */
static bool     g_motor_test_done = false;

static void motor_test_enter_step(uint32_t step)
{
    g_step = step;
    g_step_loops = 0;
    esc_write(motor_steps[step].us);

    uart_print("MOTOR TEST step ");
    uart_print_u32(step + 1);
    uart_print("/");
    uart_print_u32(MOTOR_STEP_COUNT);
    uart_print(": ");
    uart_print(motor_steps[step].label);
    uart_print("\r\n");
}

static void motor_test_start(void)
{
#if MOTOR_TEST_ENABLE
    if (!g_pwm_ready) {
        g_motor_test_done = true;
        uart_print("MOTOR TEST skipped: hal_pwm not ready\r\n");
        return;
    }
    uart_print("MOTOR TEST: PROPS OFF! starting in arming hold\r\n");
    motor_test_enter_step(0);
#else
    g_motor_test_done = true;
    uart_print("MOTOR TEST disabled: ESCs held at 1000 us\r\n");
#endif
}

/* Called once per main-loop pass */
static void motor_test_update(void)
{
    if (g_motor_test_done) return;

    if (++g_step_loops < MS_TO_LOOPS(motor_steps[g_step].duration_ms)) return;

    if (g_step + 1 < MOTOR_STEP_COUNT) {
        motor_test_enter_step(g_step + 1);
    } else {
        esc_write_all(ESC_MIN_US);
        g_motor_test_done = true;
        uart_print("MOTOR TEST done: all motors 1000 us\r\n");
    }
}

/* ============================================================================
 * APPLICATION INITIALISATION
 * ========================================================================== */

static bool baro_ok = false;
static bool imu_ok = false;

static void imu_try_init(void)
{
    int ret = imu_init();
    if (ret != 0) {
        uart_print("ERROR: IMU init failed (code ");
        uart_print_int(ret);
        uart_print(", WHO_AM_I 0x");
        uart_print_hex8(lsm6dso_last_who_am_i());
        uart_print(", expected 0x6C)\r\n");
    } else {
        imu_ok = true;
        uart_print("IMU ready: 1666 Hz, +/-16 g, +/-2000 dps\r\n");
    }
}

static void app_init(void)
{
    int ret;

    /* ESC lines to a valid 1000 us pulse before anything slow happens */
    esc_init();

    /* GPIO + sensor SPI buses (SPI1 = IMU, SPI2 = barometer) + I2C bus 0 */
    ret = board_init();
    if (ret != 0) {
        uart_print("ERROR: board_init failed (code ");
        uart_print_int(ret);
        uart_print(")\r\n");
    }

    /* UART_0 is already running at 115200 from the bootloader; hal_uart_init
     * only applies the software config and must not re-programme the divisor. */
    hal_uart_config_t ucfg = {
        .baud_rate = 115200,
        .data_bits = 8,
        .stop_bits = 1,
        .parity = false
    };
    hal_uart_init(HAL_UART_0, &ucfg);

    uart_print("\r\nLattice HAL bring-up " APP_VERSION "\r\n");
    uart_print("BMP280 (SPI2) + LSM6DSO (SPI1) + 4x ESC (hal_pwm)\r\n");

    /* PWM state was established before the UART could report, so print now. */
    uart_print("PWM: ");
    uart_print_u32(1000000U / PWM_PERIOD_US);
    uart_print(" Hz, period=");
    uart_print_u32(PWM_PERIOD_US);
    uart_print(" us, idle=");
    uart_print_u32(ESC_MIN_US);
    uart_print(" us, max=");
    uart_print_u32(ESC_MAX_US);
    uart_print(" us -> ");
    if (g_pwm_error == 0 && g_pwm_ready) {
        uart_print("OK\r\n");
    } else {
        uart_print("FAILED (code ");
        uart_print_int(g_pwm_error);
        uart_print(")\r\n");
    }

    ret = barometer_init();
    if (ret != 0) {
        uart_print("ERROR: barometer init failed (code ");
        uart_print_int(ret);
        uart_print(", chip ID 0x");
        uart_print_hex8(bmp280_last_chip_id());
        uart_print(", expected 0x58)\r\n");
    } else {
        baro_ok = true;
        uart_print("Barometer ready: forced mode, temp x2, pressure x16, IIR x16\r\n");
    }

    imu_try_init();

    motor_test_start();
}

/* ============================================================================
 * APPLICATION UPDATE
 * ========================================================================== */

static void app_update(void)
{
    int ret;

    if (baro_ok) {
        barometer_data_t baro;

        ret = barometer_update();
        if (ret != 0) {
            uart_print("ERROR: barometer read failed (code ");
            uart_print_int(ret);
            uart_print(")\r\n");
        } else if (barometer_get_latest(&baro)) {
            uart_print("temp=");
            uart_print_centi(baro.temperature_centi_c);
            uart_print(" C  pressure=");
            uart_print_u32(baro.pressure_pa);
            uart_print(" Pa  altitude=");
            uart_print_int(baro.altitude_cm);
            uart_print(" cm\r\n");
        }
    }

    if (!imu_ok) {
        static uint32_t retry_count = 0;

        if (++retry_count >= IMU_RETRY_LOOPS) {
            retry_count = 0;
            imu_try_init();
        }
    }

    if (imu_ok) {
        imu_data_t imu;

        ret = imu_update();
        if (ret < 0) {
            uart_print("ERROR: IMU read failed (code ");
            uart_print_int(ret);
            uart_print(")\r\n");
        } else if (imu_get_latest(&imu)) {
            uart_print_milli3("gyro[dps]", imu.gyro_mdps);
            uart_print_milli3(" | accel[g]", imu.accel_mg);
            uart_print("\r\n");
        }
    }

    /* Report a PWM write failure once, when it first happens. */
    if (g_pwm_error != 0 && g_pwm_ready) {
        uart_print("ERROR: hal_pwm_write failed (code ");
        uart_print_int(g_pwm_error);
        uart_print(")\r\n");
        g_pwm_ready = false;
    }

    /* Motor test step machine + current outputs */
    motor_test_update();
    uart_print_motors();
}

/* ============================================================================
 * MAIN
 * ========================================================================== */

int main(void)
{
    bool led_on = false;

    app_init();

    while (1) {
        app_update();

        /*
         * Heartbeat LED.  State is tracked here rather than with
         * hal_gpio_toggle(): the BSP's GPIO_read_pin() switches the pin to
         * input, which would leave the LED floating.
         */
        led_on = !led_on;
        hal_gpio_write(LED_PIN, led_on ? HAL_GPIO_LEVEL_HIGH : HAL_GPIO_LEVEL_LOW);
        hal_timer_delay_ms(LOOP_PERIOD_MS);
    }

    return 0;
}

/* ============================================================================
 * FREERTOS HOOKS
 * ========================================================================== */

void vApplicationMallocFailedHook(void) { for (;;); }
void vApplicationIdleHook(void) { }
void vApplicationTickHook(void) { }
/* vApplicationStackOverflowHook is provided by platform/thejas32/board/board.c */
