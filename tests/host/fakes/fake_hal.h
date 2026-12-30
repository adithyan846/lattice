/***********************************************************************************
 * FILE ID         : fake_hal.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host fakes for the HAL (time, UART, flash, PWM) used by the
 *                   unit tests in tests/host.  Tests drive and inspect them
 *                   through the fake_* functions below.
 ***********************************************************************************/
#ifndef LATTICE_FAKE_HAL_H
#define LATTICE_FAKE_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "hal_uart.h"
#include "hal_edge.h"

/* ---- time ---- */
void fake_time_set_us(uint64_t us);
void fake_time_advance_ms(uint32_t ms);
/* Every clock read moves time on by this much (0 = off), so code with busy
 * waits (the self-test) ends. */
void fake_time_auto_us(uint32_t us_per_read);

/* ---- UART: bytes the "other side" sends in, bytes the firmware sent out ---- */
#define FAKE_UART_BUF   65536U
void     fake_uart_reset(void);
void     fake_uart_push_rx(hal_uart_t u, const uint8_t *data, uint32_t len);
uint32_t fake_uart_tx_len(hal_uart_t u);
const uint8_t *fake_uart_tx(hal_uart_t u);
void     fake_uart_tx_clear(hal_uart_t u);
uint32_t fake_uart_baud(hal_uart_t u);            /* last hal_uart_init, 0 = never */
uint32_t fake_uart_init_count(hal_uart_t u);
void     fake_uart_set_nb_space(hal_uart_t u, uint32_t space);  /* write_nb limit */
/* Behave like the real transmit queue: write_nb refuses a frame that does not
 * fit in `size` bytes, and the queue empties at bytes_per_ms.  size 0 = off. */
void     fake_uart_set_queue(hal_uart_t u, uint32_t size, uint32_t bytes_per_ms);

/* ---- flash: a 2 MB chip in RAM, erased (0xFF) at reset ---- */
#define FAKE_FLASH_SIZE 0x200000UL
void     fake_flash_reset(void);
uint8_t *fake_flash_mem(void);
uint32_t fake_flash_writes_outside_window(void);  /* must stay 0 */
uint32_t fake_flash_erase_count(void);
void     fake_flash_fail_after_bytes(int32_t bytes);  /* -1: never; simulates power cut */
void     fake_flash_fail_erase(bool fail);

/* ---- edge capture (hal_edge.h): edges the "receiver" sends ---- */
void     fake_edge_reset(void);
void     fake_edge_push(uint32_t t_us, bool glitch);
void     fake_edge_fail(int start_error, int read_error);   /* 0 = works */
int      fake_edge_pin(void);                     /* last hal_edge_start, -1 = never */

/* ---- PWM ---- */
void     fake_pwm_reset(void);
uint32_t fake_pwm_pulse(uint32_t ch);
uint32_t fake_pwm_write_count(void);
uint32_t fake_pwm_auto_stop(void);

#endif
