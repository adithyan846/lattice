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

/* ---- flash, log window (hal_flash_log_*): commands take time, as on the chip ---- */
void     fake_flog_set_times(uint32_t prog_us, uint32_t erase_us);
/* Cut the power during the n-th program/erase from now (1 = the next one; 0 =
 * never).  That command takes effect only partly, then nothing answers until
 * fake_flog_power_on().  `seed` picks how much of it gets done. */
void     fake_flog_cut_at(uint32_t n, uint32_t seed);
bool     fake_flog_power_is_off(void);
void     fake_flog_power_on(void);
void     fake_flog_stuck_busy(bool on);          /* the chip never gets ready  */
void     fake_flog_bad_bit(int32_t offset);      /* this byte keeps a 1 bit; -1 off */
void     fake_flog_wrong_chip(bool on);
uint32_t fake_flog_programs(void);
uint32_t fake_flog_erases(void);
uint32_t fake_flog_refused(void);                /* outside the window: must stay 0 */
uint32_t fake_flog_while_busy(void);             /* commands sent to a busy chip: 0 */

/* ---- PWM ---- */
void     fake_pwm_reset(void);
uint32_t fake_pwm_pulse(uint32_t ch);
uint32_t fake_pwm_write_count(void);
uint32_t fake_pwm_auto_stop(void);

#endif
