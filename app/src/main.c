/***********************************************************************************
 * FILE ID         : main.c
 * VERSION         : 2.0.0
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Application entry point
 *
 * All subsystem wiring lives in orchestrator.c:
 *
 *     BMP280 barometer / LSM6DSO or MPU6050 IMU
 *          -> gyro calibration -> attitude -> cascade PID -> Quad-X mixer
 *          -> four ESC outputs
 *
 * Start-up order:
 *   1. preflight_run()      - self test: ESC, IMU, barometer, receiver,
 *                             optional props-off motor test (preflight.c)
 *   2. orchestrator_init()  - only if the self test says it is safe
 *   3. fixed-rate loop: orchestrator_step(), gcs_link_service() (PC link,
 *      see gcs_link.h and tools/lattice_gcs.py), tune_link_service() (PID
 *      tuner on USB or the ESP32, see tune_link.h), mav_link_service()
 *      (telemetry radio, see mav_link.h) and the heartbeat LED
 *
 * If the self test FAILs on something the drone cannot fly without, flight
 * control is never started: motors stay at 1000 us, the red LED blinks fast,
 * the summary is printed again every 5 s, and the PC link keeps sending live
 * sensor data (state "NOT_SAFE") so the fault can be found in Lattice GCS.
 *
 *   >>> PROPS OFF UNTIL CONTROL SIGNS AND GAINS ARE VERIFIED <<<
 ***********************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "board.h"
#include "hal_gpio.h"
#include "hal_timer.h"
#include "orchestrator.h"
#include "preflight.h"
#include "gcs_link.h"
#include "params.h"
#include "param_store.h"
#include "tune_link.h"
#include "mav_link.h"
#include "events.h"

#define APP_LED_PERIOD_MS       500U
#define APP_LED_FAULT_MS        100U    /* fast blink = not safe to fly */
#define APP_FAULT_REPEAT_MS     5000U

/* Not safe to fly: flight control is never started and motors stay at
 * 1000 us, but the PC link keeps running (standalone) so Lattice GCS still
 * shows live sensor data for finding the fault. */
static void fault_loop(const preflight_result_t *result)
{
    gcs_link_init();
    gcs_link_set_standalone(true);

    /* The PID tuner answers too, so its app shows WHY instead of "no board".
     * (Already running since the start of the self-test; this is a no-op.) */
    tune_link_init();
    events_post(EV_CRITICAL, EV_SELFTEST_FAIL,
        (uint16_t)((result->esc  == PREFLIGHT_FAIL ? TL_FAIL_ESC  : 0U) |
                   (result->imu  == PREFLIGHT_FAIL ? TL_FAIL_IMU  : 0U) |
                   (result->baro == PREFLIGHT_FAIL ? TL_FAIL_BARO : 0U) |
                   (result->rc   == PREFLIGHT_FAIL ? TL_FAIL_RC   : 0U)), 0);
    tune_link_set_not_safe(
        (result->esc  == PREFLIGHT_FAIL ? TL_FAIL_ESC  : 0U) |
        (result->imu  == PREFLIGHT_FAIL ? TL_FAIL_IMU  : 0U) |
        (result->baro == PREFLIGHT_FAIL ? TL_FAIL_BARO : 0U) |
        (result->rc   == PREFLIGHT_FAIL ? TL_FAIL_RC   : 0U));

    bool led_on = false;
    uint32_t last_led_ms = (uint32_t)hal_time_ms();
    uint32_t last_print_ms = last_led_ms;

    for (;;)
    {
        gcs_link_service();
        tune_link_service();
        mav_link_service();

        uint32_t now_ms = (uint32_t)hal_time_ms();

        if ((uint32_t)(now_ms - last_led_ms) >= APP_LED_FAULT_MS)
        {
            last_led_ms = now_ms;
            led_on = !led_on;
            hal_gpio_write(BOARD_LED_RED_PIN,
                           led_on ? HAL_GPIO_LEVEL_HIGH : HAL_GPIO_LEVEL_LOW);
        }
        /* Repeat the text summary for a plain serial terminal only: once the
         * GCS app has said HELLO, free text would cut its lines in half (it
         * shows the state as NOT_SAFE instead). */
        if (!gcs_link_pc_connected() && !tune_link_usb_active() &&
            (uint32_t)(now_ms - last_print_ms) >= APP_FAULT_REPEAT_MS)
        {
            last_print_ms = now_ms;
            preflight_print_summary(result);
        }
    }
}

int main(void)
{
    bool led_on = false;
    uint32_t last_led_ms;

    preflight_result_t preflight;
    preflight_run(&preflight);

    if (!preflight.ok_to_fly)
        fault_loop(&preflight);     /* never returns; motors stay at 1000 us */

    /* Sensor failures are retried inside the orchestrator; the loop still
     * runs so telemetry and ESC disarming remain available. */
    (void)orchestrator_init();
    gcs_link_init();
    params_init();          /* after orchestrator_init: records the defaults */
    param_store_boot_load();/* then the values saved in the board's flash   */
    {
        pstore_info_t si;
        param_store_info(&si);
        events_post(EV_INFO, EV_BOOT, 2U, si.saved ? (int32_t)si.loaded : -1);
    }
    tune_link_set_running();/* the link has run since power-on (self-test); now normal service */

    last_led_ms = (uint32_t)hal_time_ms();

    for (;;)
    {
        orchestrator_step();
        gcs_link_service();
        tune_link_service();
        mav_link_service();

        uint32_t now_ms = (uint32_t)hal_time_ms();

        if ((uint32_t)(now_ms - last_led_ms) >= APP_LED_PERIOD_MS)
        {
            last_led_ms = now_ms;
            led_on = !led_on;

            /* State is kept here because the BSP GPIO read switches the pin
             * back to input; writing the level is the portable operation. */
            hal_gpio_write(BOARD_LED_RED_PIN,
                           led_on ? HAL_GPIO_LEVEL_HIGH
                                  : HAL_GPIO_LEVEL_LOW);
        }

        /* Level calibration running: LED solid on (about 1 s). */
        if (orchestrator_level_cal_active() && !led_on)
        {
            led_on = true;
            hal_gpio_write(BOARD_LED_RED_PIN, HAL_GPIO_LEVEL_HIGH);
        }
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
