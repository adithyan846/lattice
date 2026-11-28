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
 * This file only starts the orchestrator, runs the fixed-rate loop and blinks
 * the heartbeat LED.
 *
 *   >>> PROPS OFF UNTIL CONTROL SIGNS AND GAINS ARE VERIFIED <<<
 ***********************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "board.h"
#include "hal_gpio.h"
#include "hal_timer.h"
#include "orchestrator.h"

#define APP_LED_PERIOD_MS       500U

int main(void)
{
    bool led_on = false;
    uint32_t last_led_ms;

    /* Sensor failures are retried inside the orchestrator; the loop still
     * runs so telemetry and ESC disarming remain available. */
    (void)orchestrator_init();

    last_led_ms = (uint32_t)hal_time_ms();

    for (;;)
    {
        orchestrator_step();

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
