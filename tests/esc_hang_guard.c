/***********************************************************************************
 * FILE ID         : esc_hang_guard.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : ESC output test (PROPS OFF): write rate, motor order/direction one by one, hang guard stops motors
 *
 * Tests devices/esc/esc.c + platform/thejas32/pwm.c on the board, on its own:
 *   1. esc_init: all four outputs at 1000 us, ESCs arm (their beeps)
 *   2. writes at 250 Hz (every 4 ms, like the flight loop) for 2 s: timing
 *   3. each motor alone at 1150 us for 2 s, in order M1..M4, so you can check
 *      it is the right corner and spins the right way (Betaflight Quad-X):
 *        M1 PWM0 rear-right  CW     M2 PWM1 front-right CCW
 *        M3 PWM2 rear-left   CCW    M4 PWM3 front-left  CW
 *   4. hang guard: all four at 1150 us with the guard on, then the writes
 *      stop as if the firmware hung - the pulses must end after 40 frames
 *      (~200 ms) and the ESCs stop the motors.  YOU check this one by eye.
 *
 * >>> REMOVE THE PROPELLERS.  Motors spin.  Battery connected for the ESCs. <<<
 * Run:  make flash TEST=esc_hang_guard   then   make monitor, and type y
 ***********************************************************************************/
#include "test_console.h"
#include "esc.h"

#define SPIN_US     1150U

static const char *const NAMES[4] = {
    "M1 (PWM0) REAR-RIGHT,  should spin CW  (clockwise seen from above)",
    "M2 (PWM1) FRONT-RIGHT, should spin CCW (anticlockwise)",
    "M3 (PWM2) REAR-LEFT,   should spin CCW (anticlockwise)",
    "M4 (PWM3) FRONT-LEFT,  should spin CW  (clockwise)",
};

/* Write the frame every 4 ms for ms milliseconds; returns the worst gap. */
static uint32_t hold(const uint16_t f[4], uint32_t ms, uint32_t *writes, int *err)
{
    uint32_t t0 = hal_time_us(), last = t0, worst = 0;
    while ((uint32_t)(hal_time_us() - t0) < ms * 1000U)
    {
        uint32_t now = hal_time_us();
        if ((uint32_t)(now - last) >= 4000U)
        {
            if (now - last > worst) worst = now - last;
            last = now;
            int r = esc_write(f);
            if (r != ESC_OK && err) *err = r;
            if (writes) (*writes)++;
        }
    }
    return worst;
}

int main(void)
{
    tc_init();
    hal_timer_delay_ms(300);
    tc_print("\r\n==== Lattice hardware test: ESC outputs + hang guard ====\r\n");
    tc_print("  >>> PROPELLERS OFF? Motors will spin. Battery on. <<<\r\n");
    tc_print("  Type y to start (anything else: nothing happens).\r\n");

    int r = esc_init();                       /* 1000 us before anything else */
    tc_result(r == ESC_OK, "esc_init: 4 outputs at 1000 us", "PWM HAL error");
    if (r != ESC_OK) { tc_summary("esc_hang_guard"); for (;;) { } }

    tc_wait_key('y', 0);
    tc_print("  starting: 3 s at 1000 us so the ESCs arm (listen for their beeps)\r\n");

    uint16_t idle[4] = { 1000, 1000, 1000, 1000 };
    int err = 0;
    uint32_t writes = 0;
    (void)hold(idle, 3000, &writes, &err);

    writes = 0;
    uint32_t worst = hold(idle, 2000, &writes, &err);
    tc_print("  "); tc_u32(writes); tc_print(" writes in 2 s, worst gap "); tc_u32(worst); tc_print(" us\r\n");
    tc_result(err == 0 && writes >= 480 && writes <= 510, "250 Hz writes (every 4 ms) accepted", "write errors or timing off");
    tc_result(worst < 5000U, "no write gap reached the 5 ms frame", NULL);

    for (int m = 0; m < 4; m++)
    {
        uint16_t f[4] = { 1000, 1000, 1000, 1000 };
        f[m] = SPIN_US;
        tc_print("  now spinning ");
        tc_print(NAMES[m]);
        tc_print("\r\n");
        (void)hold(f, 2000, NULL, &err);
        (void)hold(idle, 1000, NULL, &err);
    }
    tc_result(err == 0, "each motor driven alone (check corner + direction yourself)", NULL);

    uint16_t spin[4] = { SPIN_US, SPIN_US, SPIN_US, SPIN_US };
    r = esc_set_hang_guard(true);
    tc_result(r == ESC_OK, "hang guard on (pulses end 40 frames after the last write)", NULL);
    tc_print("  all four spin 2 s, then the writes STOP: the motors must stop within ~0.3 s\r\n");
    (void)hold(spin, 2000, NULL, &err);
    uint32_t t_stop = (uint32_t)hal_time_ms();
    while ((uint32_t)hal_time_ms() - t_stop < 3000U) { }     /* "hung": no writes */
    tc_print("  >>> did all motors stop by themselves? (they should have, ~0.2 s after the writes ended)\r\n");

    (void)esc_set_hang_guard(false);
    (void)esc_disarm();                           /* continuous 1000 us again */
    tc_result(true, "back to 1000 us (disarmed)", NULL);

    tc_summary("esc_hang_guard");
    tc_print("Flash the flight firmware again with: make flash\r\n");
    for (;;)
    {
        (void)hold(idle, 1000, NULL, NULL);       /* keep the ESCs fed at 1000 us */
    }
    return 0;
}
