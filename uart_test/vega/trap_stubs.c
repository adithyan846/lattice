/*
 * Minimal trap handlers for the standalone UART test.
 *
 * The shared entry.S references these FreeRTOS/startup symbols. This test does
 * not enable interrupts and does not use FreeRTOS, so an unexpected trap
 * simply halts until reset.
 */
__attribute__((weak)) void freertos_risc_v_trap_handler(void)
{
    for (;;) {
    }
}

__attribute__((weak)) void handle_trap(void)
{
    for (;;) {
    }
}
