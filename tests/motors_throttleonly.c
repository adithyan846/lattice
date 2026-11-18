/***********************************************************************************
 * FILE ID         : main.c
 * VERSION         : 2.3.0
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Barometer + IMU sensors + Quad ESC test via VEGA SDK PWMC driver
 *
 * CHANGES 2.2.0 -> 2.3.0
 *   - hal_pwm replaced by the VEGA BSP PWMC driver (bsp/drivers/pwm/pwmc.c).
 *   - Pulse width is now set in raw PWM clock ticks, not integer duty %.
 *     (Old us_to_duty_pct() had 200 us resolution: 1000 us and 1060 us both
 *      became 5 %, so "idle" was the same as "disarmed".)
 *   - Failsafe timeout fixed so it is longer than the 500 ms main loop.
 ***********************************************************************************/

#include "hal_gpio.h"
#include "hal_timer.h"
#include "hal_uart.h"
#include "barometer.h"
#include "bmp280.h"
#include "imu.h"
#include "lsm6dso.h"
#include "board.h"

/* VEGA SDK PWM controller driver */
#include "stdlib.h"
#include "config.h"
#include "pwmc.h"

#include <stdio.h>
#include <string.h>

/* ============================================================================
 * PWM CLOCK
 * ========================================================================== */
/* ---- PWM clock ------------------------------------------------------------
 * The PWMC counts at the system clock: the Arduino core computes
 * period = F_CPU / freq, and the Lattice HAL uses SYSTEM_FREQUENCY / freq.
 * SYSTEM_FREQUENCY comes from the BSP config.h (100 MHz on THEJAS32).     */
#define PWM_CLK_HZ          ((uint32_t)SYSTEM_FREQUENCY)
#define PWM_TICKS_PER_US    (PWM_CLK_HZ / 1000000UL)

/* ============================================================================
 * ESC CONFIGURATION
 * ========================================================================== */
#define NUM_MOTORS          4
#define PWM_CH_BASE         0U          /* PWMC channels 0..3 */
#define PWM_FREQ_HZ         50
#define PWM_PERIOD_US       20000
#define PWM_PERIOD_TICKS    ((UI)(PWM_PERIOD_US * PWM_TICKS_PER_US))

#define MIN_THROTTLE_US     1000
#define MAX_THROTTLE_US     2000
#define IDLE_THROTTLE_US    1060
#define ARM_HOLD_MS         3000
#define IDLE_SETTLE_MS      500
#define LOOP_PERIOD_MS      500
#define FAILSAFE_MS         (3 * LOOP_PERIOD_MS)   /* must exceed loop period */
#define SLEW_MAX_US_FRAME   50

#define PWM_OPC_IDLE_LOW    0U          /* output low when channel idle */
#define PWM_INTR_DISABLE    0U
#define PWM_NO_REPEAT       0U          /* repeat count unused in continuous mode */

static inline UI us_to_ticks(uint32_t us)
{
    return (UI)(us * PWM_TICKS_PER_US);
}

typedef enum {
    ESC_STATE_DISARMED,
    ESC_STATE_ARMING_HOLD,
    ESC_STATE_IDLE,
    ESC_STATE_ACTIVE,
    ESC_STATE_FAILSAFE,
} esc_state_t;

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
    if (v < 0) { uart_print("-"); v = -v; }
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
 * ESC CONTROL  (VEGA PWMC)
 * ========================================================================== */

static void esc_puts(const char *s)
{
    hal_uart_write(HAL_UART_0, (const uint8_t *)s, strlen(s));
}

/*
 * Load the same pulse width into all ESC channels.
 *
 * The PWMC does not pick up an On_Off change on a running channel, so (like the
 * SDK's gen_LeftAlign_PWM_Continuous_Mode() and the Arduino core) every update
 * rewrites On_Off -> Control -> Period and restarts the controller once.
 * All four channels are reloaded together so they restart in sync.
 *
 * gen_LeftAlign_PWM_Continuous_Mode() itself is not used: it printf()s
 * "\rHIGH" on every call and restarts the controller once per channel.
 */
static void set_all_motors_us(uint32_t us)
{
    if (us < MIN_THROTTLE_US) us = MIN_THROTTLE_US;
    if (us > MAX_THROTTLE_US) us = MAX_THROTTLE_US;

    PWMC_Disable();

    for (UC i = 0; i < NUM_MOTORS; i++) {
        UC ch = (UC)(PWM_CH_BASE + i);
        PWMC_Set_OnOffTime(ch, us_to_ticks(us));
        PWMC_init(ch, PWM_CONTINUOUS_MODE, PWM_LEFT_ALIGN,
                  PWM_INTR_DISABLE, PWM_OPC_IDLE_LOW, PWM_NO_REPEAT);
        PWMC_Set_Period(ch, PWM_PERIOD_TICKS);
    }

    PWMC_Enable();
}

static void esc_pwm_init(void)
{
    set_all_motors_us(MIN_THROTTLE_US);
}

/* Slew-rate limiter: max change per esc_update() call */
static uint32_t esc_slew_step(uint32_t current_us, uint32_t target_us)
{
    if (current_us < target_us) {
        uint32_t diff = target_us - current_us;
        if (diff > SLEW_MAX_US_FRAME) diff = SLEW_MAX_US_FRAME;
        return current_us + diff;
    } else if (current_us > target_us) {
        uint32_t diff = current_us - target_us;
        if (diff > SLEW_MAX_US_FRAME) diff = SLEW_MAX_US_FRAME;
        return current_us - diff;
    }
    return current_us;
}

/* ============================================================================
 * ESC STATE MACHINE - called once per main loop (~500 ms)
 * ========================================================================== */

static esc_state_t g_esc_state = ESC_STATE_DISARMED;
static uint32_t g_current_us = MIN_THROTTLE_US;
static uint32_t g_target_us = MIN_THROTTLE_US;
static uint32_t g_last_input_ms = 0;
static uint32_t g_stage_entry_ms = 0;

static void esc_update(uint32_t now_ms)
{
    /* Failsafe watchdog: no throttle update for FAILSAFE_MS -> disarm */
    if (g_esc_state != ESC_STATE_FAILSAFE &&
        (now_ms - g_last_input_ms) > FAILSAFE_MS) {
        g_esc_state = ESC_STATE_FAILSAFE;
        g_target_us = MIN_THROTTLE_US;
        esc_puts("ESC failsafe: cut to 1000 us\r\n");
    }

    switch (g_esc_state) {
    case ESC_STATE_DISARMED:
        if (g_stage_entry_ms == 0) g_stage_entry_ms = now_ms;
        if (now_ms - g_stage_entry_ms >= ARM_HOLD_MS) {
            g_esc_state = ESC_STATE_ARMING_HOLD;
            g_stage_entry_ms = 0;
        }
        g_current_us = MIN_THROTTLE_US;
        g_last_input_ms = now_ms;
        break;

    case ESC_STATE_ARMING_HOLD:
        if (g_stage_entry_ms == 0) g_stage_entry_ms = now_ms;
        if (now_ms - g_stage_entry_ms >= ARM_HOLD_MS) {
            g_esc_state = ESC_STATE_IDLE;
            g_stage_entry_ms = 0;
            g_target_us = IDLE_THROTTLE_US;
            esc_puts("ESC armed: idle 1060 us\r\n");
        }
        g_current_us = MIN_THROTTLE_US;
        g_last_input_ms = now_ms;
        break;

    case ESC_STATE_IDLE:
        if (g_stage_entry_ms == 0) g_stage_entry_ms = now_ms;
        if (now_ms - g_stage_entry_ms >= IDLE_SETTLE_MS) {
            g_esc_state = ESC_STATE_ACTIVE;
            g_stage_entry_ms = 0;
            esc_puts("ESC active throttling\r\n");
        }
        g_current_us = IDLE_THROTTLE_US;
        g_last_input_ms = now_ms;
        break;

    case ESC_STATE_ACTIVE: {
        /* Demo throttle ramp 0 -> 100 -> 0 % */
        static int32_t ramp = 0;
        static int8_t dir = 1;
        uint32_t throttle_pct;

        ramp += dir * 2;
        if (ramp > 100) { ramp = 100; dir = -1; }
        if (ramp < 0) { ramp = 0; dir = 1; }

        throttle_pct = (uint32_t)ramp;
        g_target_us = IDLE_THROTTLE_US +
            (throttle_pct * (MAX_THROTTLE_US - IDLE_THROTTLE_US)) / 100;
        g_last_input_ms = now_ms;

        g_current_us = esc_slew_step(g_current_us, g_target_us);
        break;
    }

    case ESC_STATE_FAILSAFE:
        g_current_us = MIN_THROTTLE_US;
        break;
    }

    /* Output to all motors */
    set_all_motors_us(g_current_us);

    /* Demo cycle: disarm after one active ramp completes */
    if (g_esc_state == ESC_STATE_ACTIVE) {
        static uint32_t active_ms = 0;
        if (active_ms == 0) active_ms = now_ms;
        if (now_ms - active_ms >= 12000) {
            g_esc_state = ESC_STATE_DISARMED;
            g_target_us = MIN_THROTTLE_US;
            g_current_us = MIN_THROTTLE_US;
            g_stage_entry_ms = 0;
            active_ms = 0;
            set_all_motors_us(MIN_THROTTLE_US);
            esc_puts("ESC disarmed: cut to 1000 us\r\n");
        }
    }
}

/* ============================================================================
 * SENSOR INIT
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

    ret = board_init();
    if (ret != 0) {
        uart_print("ERROR: board init failed (code ");
        uart_print_int(ret);
        uart_print(")\r\n");
        return;
    }

    hal_uart_config_t ucfg = {
        .baud_rate = 115200,
        .data_bits = 8,
        .stop_bits = 1,
        .parity = false,
    };
    hal_uart_init(HAL_UART_0, &ucfg);

    /* Get ESC lines to a valid 1000 us pulse as early as possible */
    esc_pwm_init();

    uart_print("\r\nLattice: BMP280 + LSM6DSO + Quad ESC (PWMC)\r\n");
    uart_print("PWM: period ");
    uart_print_u32(PWM_PERIOD_TICKS);
    uart_print(" ticks, ");
    uart_print_u32(PWM_TICKS_PER_US);
    uart_print(" ticks/us\r\n");

    ret = barometer_init();
    if (ret != 0) {
        uart_print("ERROR: barometer init failed (code ");
        uart_print_int(ret);
        uart_print(", chip ID 0x");
        uart_print_hex8(bmp280_last_chip_id());
        uart_print(", expected 0x58)\r\n");
    } else {
        baro_ok = true;
        uart_print("Barometer ready\r\n");
    }

    imu_try_init();

    g_esc_state = ESC_STATE_DISARMED;
    g_current_us = MIN_THROTTLE_US;
    g_target_us = MIN_THROTTLE_US;
    g_last_input_ms = 0;
    g_stage_entry_ms = 0;

    esc_puts("ESC: boot disarmed 1000 us\r\n");
}

/* ============================================================================
 * ARMING SEQUENCE - blocking delays during critical phase
 * ========================================================================== */

static void esc_arming_sequence(void)
{
    /* Stage 1: 1000 us for ARM_HOLD_MS (3 s) */
    esc_puts("ESC: arming hold 1000 us for 3 s\r\n");
    set_all_motors_us(MIN_THROTTLE_US);
    hal_timer_delay_ms(ARM_HOLD_MS);

    /* Stage 2: step to idle (1060 us) and settle */
    esc_puts("ESC: armed - idle 1060 us\r\n");
    set_all_motors_us(IDLE_THROTTLE_US);
    hal_timer_delay_ms(IDLE_SETTLE_MS);

    /* Hand over to the state machine. Feed the watchdog with the current
     * time, otherwise the first esc_update() sees (now - 0) > FAILSAFE_MS
     * and drops straight into failsafe. */
    g_esc_state = ESC_STATE_ACTIVE;
    g_stage_entry_ms = 0;
    g_current_us = IDLE_THROTTLE_US;
    g_target_us = IDLE_THROTTLE_US;
    g_last_input_ms = hal_time_ms();
}

/* ============================================================================
 * MAIN
 * ========================================================================== */

int main(void)
{
    bool led_on = false;

    app_init();

    esc_arming_sequence();

    esc_puts("ESC: entering main loop (armed)\r\n");

    while (1) {
        uint32_t now_ms = hal_time_ms();  /* monotonic ms from timer */
        int ret;

        if (baro_ok) {
            barometer_data_t baro;
            ret = barometer_update();
            if (ret != 0) {
                uart_print("ERROR: baro read failed (code ");
                uart_print_int(ret);
                uart_print(")\r\n");
            } else if (barometer_get_latest(&baro)) {
                uart_print("temp=");
                uart_print_centi(baro.temperature_centi_c);
                uart_print(" C  pressure=");
                uart_print_u32(baro.pressure_pa);
                uart_print(" Pa  alt=");
                uart_print_int(baro.altitude_cm);
                uart_print(" cm\r\n");
            }
        }

        if (!imu_ok) {
            static uint32_t retry_count = 0;
            if (++retry_count >= 6) {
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
                uart_print_milli3("gyro", imu.gyro_mdps);
                uart_print_milli3(" accel", imu.accel_mg);
                uart_print("\r\n");
            }
        }

        /* ESC state machine update (non-blocking) */
        esc_update(now_ms);

        /* Heartbeat LED */
        led_on = !led_on;
        hal_gpio_write((hal_gpio_pin_t)24, led_on ? HAL_GPIO_LEVEL_HIGH : HAL_GPIO_LEVEL_LOW);

        hal_timer_delay_ms(LOOP_PERIOD_MS);
    }

    return 0;
}

/* ============================================================================
 * FREERTOS HOOKS
 * ========================================================================== */

void vApplicationMallocFailedHook(void) { for (;;); }
void vApplicationIdleHook(void) { }
void vApplicationStackOverflowHook(void *pxTask, char *pcTaskName)
{
    (void)pxTask; (void)pcTaskName; for (;;);
}
void vApplicationTickHook(void) { }
