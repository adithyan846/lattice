/*
 * sitl_hal.c - laptop stand-in for the board HAL, with the same function
 * signatures as hal/include headers (sim/sitl/sim_hal.c in the branch does not
 * compile yet: its signatures use void* and do not match the headers).
 *   time  : set by the runner, advances 1 ms per step
 *   UART0 : console text goes straight to stderr
 *   UART1 : no receiver attached (reads return 0 bytes)
 *   PWM   : remembers the 4 motor pulses for the physics model
 */
#include <stdio.h>
#include <stdint.h>
#include "hal_timer.h"
#include "hal_uart.h"
#include "hal_pwm.h"

static uint32_t now_us;
static uint16_t motor_us[4] = { 1000, 1000, 1000, 1000 };

void     sitl_set_time_us(uint32_t t) { now_us = t; }
void     sitl_get_motors(uint16_t m[4]) { for (int i = 0; i < 4; i++) m[i] = motor_us[i]; }

uint32_t hal_time_us(void) { return now_us; }
uint64_t hal_time_ms(void) { return now_us / 1000U; }
int hal_timer_delay_ms(uint32_t ms) { (void)ms; return 0; }
int hal_timer_delay_us(uint32_t us) { (void)us; return 0; }

int hal_uart_init(hal_uart_t u, const hal_uart_config_t *c) { (void)u; (void)c; return 0; }
int hal_uart_deinit(hal_uart_t u) { (void)u; return 0; }
int hal_uart_write(hal_uart_t u, const uint8_t *d, uint32_t n)
{
    if (u == HAL_UART_0) fwrite(d, 1, n, stderr);
    return 0;
}
int hal_uart_read(hal_uart_t u, uint8_t *d, uint32_t n, uint32_t t)
{ (void)u; (void)d; (void)n; (void)t; return 0; }

int hal_pwm_init(hal_pwm_ch_t ch, const hal_pwm_config_t *c) { (void)ch; (void)c; return 0; }
int hal_pwm_deinit(hal_pwm_ch_t ch) { (void)ch; return 0; }
int hal_pwm_write(const uint32_t *p, uint32_t count)
{
    for (uint32_t i = 0; i < count && i < 4; i++) motor_us[i] = (uint16_t)p[i];
    return 0;
}
int hal_pwm_set_auto_stop(uint32_t frames) { (void)frames; return 0; }
int hal_gpio_write(uint16_t pin, int level) { (void)pin; (void)level; return 0; }
