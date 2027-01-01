/*
 * Background I2C transfers for THEJAS32 (hal_i2c_xfer_*, see hal_i2c.h).
 *
 * The same register sequence as the blocking driver (i2c.c, where the register
 * map is described), cut into steps.  Each step looks at the status register
 * once and returns, so nothing here ever waits.  thejas32_uart_poll() runs the
 * steps from every busy wait of the platform, so a transfer uses the idle time
 * of the control loop, like the UART transmit queue does.
 *
 * Between two bytes the controller holds SCL until it gets the next byte or a
 * STOP (the blocking driver's address probe relies on the same thing), so a
 * late step only makes the transfer slower.
 */
#include "hal_i2c.h"
#include "hal_errno.h"
#include "uart_poll.h"

#include <stddef.h>

#define REG_CR          0x00
#define REG_SR0         0x01
#define REG_SR1         0x02
#define REG_TXFF        0x04
#define REG_RXFF        0x05
#define REG_TXCLR       0x0A

#define CR_START        0x01
#define CR_STOP         0x02

#define SR0_STAS        0x01
#define SR0_STPS        0x02
#define SR0_TXFFF       0x04
#define SR0_TXFFE       0x08
#define SR0_TXC         0x10
#define SR0_RXFFE       0x40
#define SR0_RXC         0x80
#define SR1_NACK        0x01

#define CYCLES_PER_US   100UL
#define STEP_TIMEOUT    (25000UL * CYCLES_PER_US)   /* longer than any gap between polls */
#define ACK_DELAY       (100UL * CYCLES_PER_US)     /* TXC comes before the ACK bit */
#define MAX_READ        16U                         /* RX FIFO */
#define STEPS_PER_POLL  4U

typedef enum
{
    X_IDLE = 0,
    X_CLEAR,            /* write: wait for an empty transmitter, then START  */
    X_START,            /* write: wait for the start condition               */
    X_ADDR,             /* room in the FIFO: send the address                */
    X_ADDR_SENT,
    X_ADDR_ACK,         /* give the ACK bit time to arrive, then look at it  */
    X_BYTE_SENT,        /* write: a data byte went out                       */
    X_RX_DONE,          /* read: all bytes are in the FIFO                   */
    X_RX_STOP,
    X_STOP,             /* wait for the stop condition, then finished        */
} xstate_t;

typedef struct
{
    xstate_t       state;
    hal_i2c_bus_t  bus;
    uint8_t        addr;
    const uint8_t *tx;
    uint8_t       *rx;
    uint32_t       len;
    uint32_t       pos;
    uint32_t       since;       /* mcycle when this state began */
    int            result;
} xfer_t;

static xfer_t  xs[HAL_I2C_BUS_COUNT];    /* the two buses run independently */
static xfer_t *x = &xs[0];              /* the one being worked on         */

#ifndef I2C_ASYNC_FAKE_REGS         /* tests/host/test_i2c_async.c brings its own */
#define REG(bus, off)   (*(volatile uint8_t *)(0x10000800UL + 0x100UL * (bus) + (off)))

static uint8_t rd(uint32_t off) { return REG(x->bus, off); }

static void wr(uint32_t off, uint8_t v)
{
    REG(x->bus, off) = v;
    __asm__ __volatile__ ("fence");
}

static uint32_t cycles(void)
{
    uint32_t c;
    __asm__ __volatile__ ("csrr %0, mcycle" : "=r" (c));
    return c;
}
#endif

static void go(xstate_t s)
{
    x->state = s;
    x->since = cycles();
}

static void finish(int result)
{
    x->result = result;
    x->state = X_IDLE;
}

/* Next data byte, or STOP after the last one. */
static void send_next(void)
{
    if (x->pos < x->len)
    {
        wr(REG_TXFF, x->tx[x->pos++]);
        go(X_BYTE_SENT);
    }
    else
    {
        wr(REG_CR, CR_STOP);
        go(X_STOP);
    }
}

/* One look at the hardware.  true = moved on to the next state. */
static bool step(void)
{
    uint8_t sr0 = rd(REG_SR0);

    switch (x->state)
    {
    case X_CLEAR:
        if ((sr0 & (SR0_TXFFE | SR0_TXC)) != (SR0_TXFFE | SR0_TXC))
            break;
        wr(REG_CR, CR_START);
        go(X_START);
        return true;

    case X_START:
        if ((sr0 & SR0_STAS) == 0U)
            break;
        go(X_ADDR);
        return true;

    case X_ADDR:
        if ((sr0 & SR0_TXFFF) != 0U)
            break;
        wr(REG_TXFF, (uint8_t)((x->addr << 1) | (x->rx != NULL ? 1U : 0U)));
        go(X_ADDR_SENT);
        return true;

    case X_ADDR_SENT:
        if ((sr0 & SR0_TXC) == 0U)
            break;
        go(X_ADDR_ACK);
        return true;

    case X_ADDR_ACK:
        if ((uint32_t)(cycles() - x->since) < ACK_DELAY)
            return false;
        if ((rd(REG_SR1) & SR1_NACK) != 0U)
        {
            finish(-ENXIO);             /* nobody there; the hardware sends STOP */
            return true;
        }
        if (x->rx != NULL)
            go(X_RX_DONE);
        else
            send_next();
        return true;

    case X_BYTE_SENT:
        if ((sr0 & SR0_TXC) == 0U)
            break;
        if ((rd(REG_SR1) & SR1_NACK) != 0U)
        {
            finish(-EIO);
            return true;
        }
        send_next();
        return true;

    case X_RX_DONE:
        if ((sr0 & SR0_RXC) == 0U)
            break;
        while (x->pos < x->len && (rd(REG_SR0) & SR0_RXFFE) == 0U)
            x->rx[x->pos++] = rd(REG_RXFF);
        if (x->pos < x->len)
            break;
        go(X_RX_STOP);
        return true;

    case X_RX_STOP:
        if ((sr0 & SR0_STPS) == 0U)
            break;
        wr(REG_CR, CR_STOP);            /* as Wire and i2c.c do */
        go(X_STOP);
        return true;

    case X_STOP:
        if ((sr0 & SR0_STPS) == 0U)
            break;
        finish(0);
        return true;

    default:
        return false;
    }

    /* Still waiting.  A stuck bus (SDA or SCL held low) ends here. */
    if ((uint32_t)(cycles() - x->since) > STEP_TIMEOUT)
    {
        wr(REG_CR, CR_STOP);
        wr(REG_TXCLR, 0xFF);
        finish(-ETIMEDOUT);
    }
    return false;
}

void thejas32_i2c_async_poll(void)
{
    for (uint32_t bus = 0; bus < HAL_I2C_BUS_COUNT; bus++)
    {
        x = &xs[bus];
        for (uint32_t i = 0; x->state != X_IDLE && i < STEPS_PER_POLL; i++)
            if (!step())
                break;
    }
}

bool thejas32_i2c_async_busy(hal_i2c_bus_t bus)
{
    return xs[bus].state != X_IDLE;
}

int hal_i2c_xfer_start(hal_i2c_bus_t bus, uint8_t addr_7bit,
                       const uint8_t *tx, uint8_t *rx, uint32_t len)
{
    if (bus >= HAL_I2C_BUS_COUNT || (tx == NULL) == (rx == NULL) || len == 0U ||
        (rx != NULL && len > MAX_READ))
        return -EINVAL;
    x = &xs[bus];
    if (x->state != X_IDLE)
        return -EAGAIN;

    x->bus = bus;
    x->addr = addr_7bit;
    x->tx = tx;
    x->rx = rx;
    x->len = len;
    x->pos = 0;
    x->result = 0;

    if (rx != NULL)
    {
        for (int i = 0; i < 32 && (rd(REG_SR0) & SR0_RXFFE) == 0U; i++)
            (void)rd(REG_RXFF);           /* stale bytes */
        wr(REG_CR, (uint8_t)((len << 2) | CR_START));
        go(X_ADDR);
    }
    else
    {
        wr(REG_TXCLR, 0xFF);
        go(X_CLEAR);
    }
    return 0;
}

int hal_i2c_xfer_result(hal_i2c_bus_t bus)
{
    if (bus >= HAL_I2C_BUS_COUNT)
        return -EINVAL;
    return xs[bus].state != X_IDLE ? -EAGAIN : xs[bus].result;
}
