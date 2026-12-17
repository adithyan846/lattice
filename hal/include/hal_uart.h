#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    HAL_UART_0 = 0,
    HAL_UART_1 = 1,
    HAL_UART_2 = 2,
} hal_uart_t;

typedef struct {
    uint32_t baud_rate;
    uint8_t data_bits;
    uint8_t stop_bits;
    bool parity;
} hal_uart_config_t;

int hal_uart_init(hal_uart_t uart, const hal_uart_config_t *config);
int hal_uart_write(hal_uart_t uart, const uint8_t *data, uint32_t len);
int hal_uart_read(hal_uart_t uart, uint8_t *data, uint32_t len, uint32_t timeout_ms);

/* Non-blocking write: queues all len bytes or none.  Returns len, or
 * -EAGAIN when the transmit queue has no room for all of them.  Bytes are
 * sent in the background (platform poll).  Mixing with hal_uart_write() on
 * the same port is safe: hal_uart_write() first waits for the queue. */
int hal_uart_write_nb(hal_uart_t uart, const uint8_t *data, uint32_t len);

/* Bytes queued by hal_uart_write_nb() and not sent yet (0 for a bad port). */
uint32_t hal_uart_tx_pending(hal_uart_t uart);
int hal_uart_deinit(hal_uart_t uart);
