/*
 * uart_poll.h - THEJAS32 platform-internal UART receive pump.
 *
 * The UART controllers hold a single received byte, so every busy wait in the
 * platform layer (timer, delays, SPI, I2C, UART transmit) calls
 * thejas32_uart_poll() to move arrived bytes into a software ring buffer
 * before the next one overwrites them.  See platform/thejas32/uart.c.
 */
#ifndef THEJAS32_UART_POLL_H
#define THEJAS32_UART_POLL_H

#include <stdint.h>
#include "hal_uart.h"

void     thejas32_uart_poll(void);

/* Bytes lost because the software ring was full (reader too slow). */
uint32_t thejas32_uart_rx_dropped(hal_uart_t uart);

#endif
