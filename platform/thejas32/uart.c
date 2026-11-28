/***********************************************************************************
 * FILE ID         : uart.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : THEJAS32 UART HAL (UART0 / UART1 / UART2)
 *
 * Wraps the VEGA BSP 16550-style UART driver (bsp/drivers/uart/uart.c) so the
 * portable hal_uart API can drive any of the three controllers.
 *
 *   UART0 : console / printf.  Already brought up at 115200 8N1 by the
 *           bootloader, so init() leaves it alone and write() keeps using the
 *           debug_uart path to preserve exact console behaviour.
 *   UART1 : free header UART (used by the FlySky iBUS receiver, devices/ibus).
 *   UART2 : free header UART.
 *
 * Registers (bsp/include/uart.h): UartReg(i) lives at UART_BASE + 0x100*i.
 * Line Status Register bits used here:
 *     0x01  RX data ready
 *     0x20  TX holding register empty
 *
 * READ SEMANTICS (this is the important part for byte-stream parsers):
 *
 *     hal_uart_read() returns the NUMBER OF BYTES READ (>= 0), or a negative
 *     errno.  It never reads a byte the controller has not received:
 *
 *       timeout_ms == 0 : non-blocking.  Read only what is already in the FIFO
 *                         (0..len) and return immediately.
 *       timeout_ms  > 0 : wait up to timeout_ms (total) for up to len bytes;
 *                         return however many arrived.
 *
 * The iBUS driver relies on the timeout_ms == 0 path to poll the receiver from
 * inside the control loop without stalling it.
 ***********************************************************************************/

#include "hal_uart.h"
#include "hal_errno.h"
#include "hal_timer.h"      /* hal_time_ms() for the read timeout */

#include "config.h"         /* UART_BASE                          */
#include "uart.h"           /* UartReg(), uart_init(), uart_putchar(), ... */
#include "debug_uart.h"     /* tx_uart() for the UART0 console    */

/* ----------------------------------------------------------------------------
 * The bootloader/BSP program UART0 with divisor 14 (LCR 0x03 = 8N1), which is
 * exactly 115200 baud only if the UART input clock is 115200 * 16 * 14.  Use
 * that same effective clock so uart_set_baud_rate() reproduces the known-good
 * divisors for any other baud. uart_init() already gives 115200 directly.
 * -------------------------------------------------------------------------- */
#define HAL_UART_INPUT_CLK_HZ   (115200UL * 16UL * 14UL)   /* 25,804,800 Hz */

#define UART_LSR_RX_READY       0x01U

static bool uart_valid(hal_uart_t uart)
{
    return (uart == HAL_UART_0 || uart == HAL_UART_1 || uart == HAL_UART_2);
}

/* ============================================================================
 * INIT
 * ========================================================================== */

int hal_uart_init(hal_uart_t uart, const hal_uart_config_t *config)
{
    if (!uart_valid(uart))
        return -ENOTSUP;

    /* UART0 is the console: already live from the bootloader at 115200 8N1.
     * Re-initialising it would disturb printf / the telemetry stream. */
    if (uart == HAL_UART_0)
        return 0;

    /* UART1 / UART2: bring the controller up at 115200 8N1 (divisor 14), the
     * same frame the console uses and what the iBUS receiver expects. */
    uart_init((UC)uart);

    /* Honour a non-default baud rate if the caller asked for one. */
    if (config != NULL && config->baud_rate != 0 && config->baud_rate != 115200)
        uart_set_baud_rate((UC)uart, (UL)config->baud_rate, HAL_UART_INPUT_CLK_HZ);

    return 0;
}

/* ============================================================================
 * WRITE
 * ========================================================================== */

int hal_uart_write(hal_uart_t uart, const uint8_t *data, uint32_t len)
{
    if (!uart_valid(uart) || data == NULL)
        return -EINVAL;

    for (uint32_t i = 0; i < len; i++)
    {
        if (uart == HAL_UART_0)
        {
            /* Keep the console on the debug_uart path, unchanged. */
            tx_uart((UC)data[i]);
        }
        else
        {
            char err = UART_NO_ERROR;
            uart_putchar((UC)uart, (UC)data[i], &err);

            if (err != UART_NO_ERROR)
                return -EIO;
        }
    }

    return 0;
}

/* ============================================================================
 * READ  (non-blocking by default; see header comment for semantics)
 * ========================================================================== */

static inline bool uart_rx_ready(hal_uart_t uart)
{
    return (UartReg((UC)uart).UART_LSR & UART_LSR_RX_READY) == UART_LSR_RX_READY;
}

int hal_uart_read(hal_uart_t uart, uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    if (!uart_valid(uart) || data == NULL)
        return -EINVAL;

    if (len == 0)
        return 0;

    uint32_t count    = 0;
    uint32_t start_ms = (uint32_t)hal_time_ms();

    while (count < len)
    {
        if (uart_rx_ready(uart))
        {
            data[count++] = (uint8_t)UartReg((UC)uart).UART_DR;
            continue;
        }

        /* Nothing buffered right now. */
        if (timeout_ms == 0)
            break;   /* non-blocking: return what we have */

        if ((uint32_t)((uint32_t)hal_time_ms() - start_ms) >= timeout_ms)
            break;   /* timed out waiting for the next byte */
    }

    return (int)count;
}

/* ============================================================================
 * DEINIT
 * ========================================================================== */

int hal_uart_deinit(hal_uart_t uart)
{
    if (!uart_valid(uart))
        return -ENOTSUP;

    /* Leave the console alone; nothing to tear down for the others. */
    return 0;
}
