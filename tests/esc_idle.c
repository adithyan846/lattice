/***********************************************************************************
 * FILE ID         : esc_idle.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : ESC armed-idle check (PROPS OFF): all four motors at 1050 us for 5 s, then stop
 *
 * Sends the same pulse the flight firmware sends when armed with the throttle
 * down (ORCH_MIXER_IDLE = 0.05 -> 1050 us), at the same 250 Hz, so you can see
 * how fast the ESC settings make the motors idle.  It never goes above 1050 us.
 *   - type y : 3 s at 1000 us (ESCs arm), then 1050 us for 5 s, then 1000 us
 *   - any key while it runs stops the motors at once
 *   - type y again to repeat
 *
 * Idle too fast?  Check the AM32 settings before lowering the pulse.  Running
 * Brake Level below 10 raises the minimum power (level 2: +9.5 %) and made the
 * idle fast here.  Used with the RD3110 900KV motors: Running Brake Level 10
 * (off), Motor KV 900, 14 poles, minimum duty 1 %, servo low/high 1020/2000 us,
 * stall protection off, complementary PWM on.
 *
 * The hang guard is on while spinning: if the program hangs, the pulses end.
 *
 * >>> REMOVE THE PROPELLERS.  Motors spin.  Battery connected for the ESCs. <<<
 * Run:  make flash TEST=esc_idle   then type y on the console (115200)
 ***********************************************************************************/
#include "test_console.h"
#include "esc.h"

#define IDLE_US     1050U   /* keep equal to ORCH_MIXER_IDLE in app/src/orchestrator.c */
#define ARM_MS      3000U
#define SPIN_MS     5000U

/* Write `us` to all motors every 4 ms for ms milliseconds.
 * Returns false if a key was typed or a write failed. */
static bool hold(uint16_t us, uint32_t ms)
{
    uint32_t t0 = (uint32_t)hal_time_ms();
    uint32_t last = hal_time_us();
    while ((uint32_t)hal_time_ms() - t0 < ms)
    {
        uint8_t c;
        if (hal_uart_read(HAL_UART_0, &c, 1, 0) == 1)
            return false;
        if ((uint32_t)(hal_time_us() - last) >= 4000U)
        {
            last = hal_time_us();
            if (esc_write_all(us) != ESC_OK)
                return false;
        }
    }
    return true;
}

int main(void)
{
    int r = esc_init();                       /* 1000 us before anything else */
    tc_init();
    tc_print("\r\n==== Lattice hardware test: ESC armed idle (1050 us) ====\r\n");
    tc_result(r == ESC_OK, "esc_init: 4 outputs at 1000 us", "PWM HAL error");
    if (r != ESC_OK) { for (;;) { } }

    for (;;)
    {
        tc_print("  >>> PROPELLERS OFF? Type y to spin all four for 5 s. Any key stops. <<<\r\n");
        (void)tc_wait_key('y', 0);            /* the 5 ms frame keeps 1000 us going */

        tc_print("  arming: 3 s at 1000 us\r\n");
        bool done = hold(ESC_MIN_US, ARM_MS);
        if (done && esc_set_hang_guard(true) == ESC_OK)
        {
            tc_print("  spinning: 1050 us\r\n");
            done = hold(IDLE_US, SPIN_MS);
        }
        (void)esc_set_hang_guard(false);
        (void)esc_disarm();
        tc_print(done ? "  stopped: 1000 us\r\n" : "  STOPPED EARLY (key or error): 1000 us\r\n");
    }
    return 0;
}
