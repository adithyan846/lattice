/***********************************************************************************
 * FILE ID         : uart.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : THEJAS32 UART HAL (UART0 / UART1 / UART2)
 *
 * Drives the three 16550-style UART controllers directly through the VEGA BSP
 * register map (bsp/include/uart.h: UartReg(i) at UART_BASE + 0x100*i).
 *
 *   UART0 : console + Lattice GCS link.  Already running at 115200 8N1 from
 *           the bootloader, so init() does not reprogram it.
 *   UART1, UART2 : header UARTs; board/ports.h says what is connected.
 *
 * BAUD RATE
 *   The UART clock is the 100 MHz system clock, so the divisor for 115200 is
 *   100e6 / (16 * 115200) = 54 - the same formula the ARIES Arduino core uses
 *   (HardwareSerial::begin, F_CPU = 100 MHz).  The BSP's uart_init() writes a
 *   fixed divisor of 14, which is only right for an old 25 MHz FPGA build: on
 *   ARIES v3 it runs the port at ~446 kbaud, so every receiver byte arrives as
 *   garbage.  That is why uart_init() is no longer used here.
 *
 * RECEIVE BUFFERING
 *   The controller keeps only ONE received byte (FCR = 0, as the BSP and the
 *   Arduino core leave it).  At 115200 baud the next byte lands 87 us later and
 *   overwrites it, so anything that blocks for longer than that - a console
 *   line, a barometer conversion, an I2C read - used to drop receiver bytes and
 *   no iBUS frame ever passed its checksum.
 *
 *   Every byte is therefore moved into a software ring buffer by
 *   thejas32_uart_poll(), which the platform calls from every busy wait it has
 *   (hal_time_us/ms, delays, SPI and I2C waits, UART0 transmit).  hal_uart_read()
 *   reads from that ring.
 *
 * NON-BLOCKING TRANSMIT
 *   hal_uart_write_nb() queues bytes in a software TX ring; the same poller
 *   moves one byte into the transmit register whenever it is empty (the FIFO
 *   stays off, as above).  The superloop spins in hal_time_us() between ticks,
 *   so the queue drains in the idle time without the control loop waiting.
 *
 * READ SEMANTICS
 *   hal_uart_read() returns the NUMBER OF BYTES READ (>= 0), or a negative
 *   errno.  timeout_ms == 0: non-blocking.  timeout_ms > 0: wait up to that
 *   long (total) for up to len bytes.
 ***********************************************************************************/

#include "hal_uart.h"
#include "hal_errno.h"
#include "hal_timer.h"

#include "config.h"         /* UART_BASE, SYSTEM_FREQUENCY */
#include "uart.h"           /* UartReg()                   */
#include "uart_poll.h"

#define UART_COUNT              3U
#define UART_LSR_RX_READY       0x01U
#define UART_LSR_THR_EMPTY      0x20U

#define UART_RX_RING            256U        /* power of two, per port */
#define UART_TX_RING            1024U       /* power of two, per port */

typedef struct
{
    volatile uint8_t  buf[UART_RX_RING];
    volatile uint32_t head;                 /* written by the poller   */
    volatile uint32_t tail;                 /* advanced by the reader  */
    uint32_t          dropped;              /* ring full: byte lost    */
    bool              active;
} uart_rx_t;

/* UART0 (console, already running) is buffered from boot. */
static uart_rx_t g_rx[UART_COUNT] = { [0] = { .active = true } };

typedef struct
{
    uint8_t           buf[UART_TX_RING];
    volatile uint32_t head;                 /* written by write_nb    */
    volatile uint32_t tail;                 /* advanced by the poller */
} uart_tx_t;

static uart_tx_t g_tx[UART_COUNT];
static bool g_polling;                      /* re-entry guard */

static bool uart_valid(hal_uart_t uart)
{
    return (uart == HAL_UART_0 || uart == HAL_UART_1 || uart == HAL_UART_2);
}

/* ============================================================================
 * RECEIVE PUMP
 * ========================================================================== */

void thejas32_uart_poll(void)
{
    if (g_polling)
        return;
    g_polling = true;

    for (uint32_t u = 0; u < UART_COUNT; u++)
    {
        uart_rx_t *r = &g_rx[u];
        if (!r->active)
            continue;

        /* Bounded: never more than a ring's worth per call. */
        for (uint32_t n = 0; n < UART_RX_RING; n++)
        {
            if ((UartReg(u).UART_LSR & UART_LSR_RX_READY) == 0U)
                break;

            uint8_t b = (uint8_t)UartReg(u).UART_DR;

            if ((uint32_t)(r->head - r->tail) >= UART_RX_RING)
            {
                r->dropped++;
                continue;
            }
            r->buf[r->head & (UART_RX_RING - 1U)] = b;
            r->head++;
        }

        /* Transmit queue: one byte whenever the register is free. */
        uart_tx_t *t = &g_tx[u];
        if (t->tail != t->head &&
            (UartReg(u).UART_LSR & UART_LSR_THR_EMPTY) != 0U)
        {
            UartReg(u).UART_DR = t->buf[t->tail & (UART_TX_RING - 1U)];
            __asm__ __volatile__ ("fence");
            t->tail++;
        }
    }

    thejas32_i2c_async_poll();              /* background I2C, same idle time */

    g_polling = false;
}

uint32_t thejas32_uart_rx_dropped(hal_uart_t uart)
{
    return uart_valid(uart) ? g_rx[uart].dropped : 0U;
}

/* ============================================================================
 * INIT
 * ========================================================================== */

static void uart_set_divisor(uint32_t u, uint32_t baud)
{
    uint32_t div = (uint32_t)SYSTEM_FREQUENCY / (16U * baud);
    uint32_t rem = (uint32_t)SYSTEM_FREQUENCY % (16U * baud);
    if (rem * 2U >= 16U * baud)
        div++;                                  /* round to nearest */
    if (div == 0U)
        div = 1U;

    UartReg(u).UART_LCR = 0x83;                 /* DLAB = 1, 8N1           */
    UartReg(u).UART_DR  = div & 0xFFU;          /* divisor LSB             */
    UartReg(u).UART_IE  = (div >> 8) & 0xFFU;   /* divisor MSB             */
    UartReg(u).UART_LCR = 0x03;                 /* DLAB = 0, 8N1           */
    UartReg(u).UART_IE  = 0x00;                 /* no UART interrupts      */
    UartReg(u).UART_IIR_FCR = 0x00;             /* as BSP / Arduino core   */
    __asm__ __volatile__ ("fence");
}

int hal_uart_init(hal_uart_t uart, const hal_uart_config_t *config)
{
    if (!uart_valid(uart))
        return -ENOTSUP;

    uart_rx_t *r = &g_rx[uart];

    if (uart != HAL_UART_0)
    {
        uint32_t baud = (config != NULL && config->baud_rate != 0U)
                        ? config->baud_rate : 115200U;
        r->active = false;
        uart_set_divisor((uint32_t)uart, baud);

        /* Throw away whatever arrived at the wrong speed. */
        for (uint32_t n = 0; n < 64U; n++)
        {
            if ((UartReg(uart).UART_LSR & UART_LSR_RX_READY) == 0U)
                break;
            (void)UartReg(uart).UART_DR;
        }
    }
    /* UART0: console from the bootloader, left exactly as it is. */

    r->head = 0;
    r->tail = 0;
    r->dropped = 0;
    r->active = true;
    return 0;
}

/* ============================================================================
 * WRITE  (blocking per byte, but keeps receiving while it waits)
 * ========================================================================== */

int hal_uart_write(hal_uart_t uart, const uint8_t *data, uint32_t len)
{
    if (!uart_valid(uart) || data == NULL)
        return -EINVAL;

    /* Queued bytes go first so the two kinds of write never interleave. */
    while (g_tx[uart].tail != g_tx[uart].head)
        thejas32_uart_poll();

    for (uint32_t i = 0; i < len; i++)
    {
        while ((UartReg(uart).UART_LSR & UART_LSR_THR_EMPTY) == 0U)
            thejas32_uart_poll();

        UartReg(uart).UART_DR = data[i];
        __asm__ __volatile__ ("fence");
        thejas32_uart_poll();
    }

    return 0;
}

int hal_uart_write_nb(hal_uart_t uart, const uint8_t *data, uint32_t len)
{
    if (!uart_valid(uart) || data == NULL)
        return -EINVAL;

    uart_tx_t *t = &g_tx[uart];
    uint32_t used = t->head - t->tail;
    if (len > UART_TX_RING - used)
        return -EAGAIN;

    for (uint32_t i = 0; i < len; i++)
        t->buf[(t->head + i) & (UART_TX_RING - 1U)] = data[i];
    __asm__ __volatile__ ("fence");
    t->head += len;

    thejas32_uart_poll();                   /* start sending right away */
    return (int)len;
}

uint32_t hal_uart_tx_pending(hal_uart_t uart)
{
    if (!uart_valid(uart))
        return 0;
    return g_tx[uart].head - g_tx[uart].tail;
}

/* ============================================================================
 * READ
 * ========================================================================== */

int hal_uart_read(hal_uart_t uart, uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    if (!uart_valid(uart) || data == NULL)
        return -EINVAL;
    if (len == 0)
        return 0;

    uart_rx_t *r = &g_rx[uart];
    if (!r->active)
        return -ENODEV;

    uint32_t count = 0;
    uint32_t start_ms = (uint32_t)hal_time_ms();

    for (;;)
    {
        thejas32_uart_poll();

        while (count < len && r->tail != r->head)
        {
            data[count++] = r->buf[r->tail & (UART_RX_RING - 1U)];
            r->tail++;
        }

        if (count >= len || timeout_ms == 0U)
            break;
        if ((uint32_t)((uint32_t)hal_time_ms() - start_ms) >= timeout_ms)
            break;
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

    if (uart != HAL_UART_0)
        g_rx[uart].active = false;
    return 0;
}
