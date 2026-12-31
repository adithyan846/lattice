/*
 * Lattice HAL I2C for VEGA THEJAS32 (ARIES v3) - register level.
 *
 * This is a direct port of the verified register-level I2C sequence from
 * app/src/main.c (itself a 1:1 port of C-DAC's Arduino Wire.cpp driver).
 * It does not use the VEGA BSP I2C driver.
 *
 * Register map (from Wire.h):
 *   0x00 CR    : bit0 START, bit1 STOP, bits[6:2] read length (max 31, FIFO=16)
 *   0x01 SR0   : 0x80 RxC  0x40 RxFFE 0x20 RxFFF 0x10 TxC
 *                0x08 TxFFE 0x04 TxFFF 0x02 STPS 0x01 STAS
 *   0x02 SR1   : 0x01 NACK
 *   0x04 TxFF, 0x05 RxFF, 0x06..0x09 clock regs, 0x0A TxCLR
 *   base = 0x10000800 + 0x100 * n
 *
 * Notes:
 *   - Every busy-wait is bounded (TIMEOUT_LOOPS), nothing can hang.
 *   - Read bursts are limited to the 16-byte RX FIFO; longer requests are
 *     rejected before the bus is touched.
 *   - Writes are byte-paced, so any length works.
 */

#include "hal_i2c.h"
#include "hal_errno.h"
#include "uart_poll.h"
#include "stdlib.h"             /* VEGA SDK printf */

#define THEJAS32_I2C_CLK_HZ     100000000UL
#define THEJAS32_I2C_DEFAULT_HZ 100000UL
#define THEJAS32_I2C_MAX_HZ     400000UL
#define THEJAS32_I2C_MAX_READ   16

#define I2C_BASE(n)     (0x10000800UL + 0x100UL * (n))

/* registers */
#define REG_CR      0x00
#define REG_SR0     0x01
#define REG_SR1     0x02
#define REG_TXFF    0x04
#define REG_RXFF    0x05
#define REG_CHL     0x06
#define REG_CHH     0x07
#define REG_CHHL    0x08
#define REG_CHHH    0x09
#define REG_TXCLR   0x0A

/* SR0 bits (Wire.h names) */
#define SR0_STAS    0x01
#define SR0_STPS    0x02
#define SR0_TXFFF   0x04
#define SR0_TXFFE   0x08
#define SR0_TXC     0x10
#define SR0_RXFFF   0x20
#define SR0_RXFFE   0x40
#define SR0_RXC     0x80
/* SR1 bits */
#define SR1_NACK    0x01

#define TIMEOUT_LOOPS       300000
#define EXTRA_ACK_DELAY_US  0
#define PROBE_ACK_DELAY_US  100

static bool g_bus_initialized[HAL_I2C_BUS_COUNT] = {false, false};
static uint32_t g_bus_freq[HAL_I2C_BUS_COUNT] = {0, 0};
static bool g_read_limit_warned = false;

/* hal_i2c_set_limit_us(): in mcycle counts, 0 = no limit */
static uint32_t g_limit;
static uint32_t g_limit_start;

/* ---------------- register access ---------------- */

#ifndef I2C_FAKE_REGS           /* tests/host/test_flight_compass.c brings its own */
#define REG(bus, off) (*(volatile uint8_t *)(I2C_BASE(bus) + (off)))

static inline void wr(hal_i2c_bus_t bus, uint32_t off, uint8_t v)
{
    REG(bus, off) = v;
    __asm__ __volatile__ ("fence");
}

/* ---------------- timing ---------------- */

static inline uint32_t cycles(void)
{
    uint32_t c;
    __asm__ __volatile__ ("csrr %0, mcycle" : "=r" (c));
    return c;
}
#endif

void hal_i2c_set_limit_us(uint32_t us)
{
    g_limit = us * (THEJAS32_I2C_CLK_HZ / 1000000UL);
    g_limit_start = cycles();
}

static bool limit_over(void)
{
    return g_limit != 0U && (uint32_t)(cycles() - g_limit_start) >= g_limit;
}

static void delay_us(uint32_t us)
{
    uint32_t start = cycles(), n = us * (THEJAS32_I2C_CLK_HZ / 1000000UL);
    while ((uint32_t)(cycles() - start) < n)
        thejas32_uart_poll();
}

/* ---------------- bounded waits ---------------- */

static int wait_set(hal_i2c_bus_t bus, uint8_t mask)
{
    for (uint32_t i = 0; i < TIMEOUT_LOOPS; i++)
    {
        if ((REG(bus, REG_SR0) & mask) == mask) return 0;
        if (limit_over()) break;
        thejas32_uart_poll();
    }
    return -ETIMEDOUT;
}

static int wait_clear(hal_i2c_bus_t bus, uint8_t mask)
{
    for (uint32_t i = 0; i < TIMEOUT_LOOPS; i++)
    {
        if ((REG(bus, REG_SR0) & mask) == 0) return 0;
        if (limit_over()) break;
        thejas32_uart_poll();
    }
    return -ETIMEDOUT;
}

/* ---------------- transaction primitives (from main.c) ---------------- */

/* TwoWire::beginTransmission() */
static int i2c_begin_tx(hal_i2c_bus_t bus)
{
    wr(bus, REG_TXCLR, 0xFF);
    if (wait_set(bus, SR0_TXFFE | SR0_TXC) != 0) return -ETIMEDOUT;
    wr(bus, REG_CR, 0x01);                                    /* START (write) */
    if (wait_set(bus, SR0_STAS) != 0) return -ETIMEDOUT;
    return 0;
}

/* TwoWire::endTransmission(true) */
static int i2c_end_tx(hal_i2c_bus_t bus, uint8_t addr7, const uint8_t *data, uint8_t n)
{
    if (wait_clear(bus, SR0_TXFFF) != 0) return -ETIMEDOUT;
    wr(bus, REG_TXFF, (uint8_t)(addr7 << 1));                 /* SLA+W */
    if (wait_set(bus, SR0_TXC) != 0) return -ETIMEDOUT;
    if (EXTRA_ACK_DELAY_US) delay_us(EXTRA_ACK_DELAY_US);

    if (REG(bus, REG_SR1) & SR1_NACK) {
        wait_set(bus, SR0_STPS);                              /* hw sends STOP */
        return -ENXIO;
    }

    if (wait_clear(bus, SR0_TXFFF) != 0) return -ETIMEDOUT;

    for (uint8_t i = 0; i < n; i++) {
        wr(bus, REG_TXFF, data[i]);
        if (wait_set(bus, SR0_TXC) != 0) return -ETIMEDOUT;
        if (EXTRA_ACK_DELAY_US) delay_us(EXTRA_ACK_DELAY_US);
        if (REG(bus, REG_SR1) & SR1_NACK) {
            wait_set(bus, SR0_STPS);
            return -EIO;
        }
    }

    wr(bus, REG_CR, 0x02);                                    /* STOP */
    if (wait_set(bus, SR0_STPS) != 0) return -ETIMEDOUT;
    return 0;
}

/* TwoWire::requestFrom(addr, n, true) */
static int i2c_request_from(hal_i2c_bus_t bus, uint8_t addr7, uint8_t *buf, uint8_t n)
{
    if (n == 0 || n > THEJAS32_I2C_MAX_READ) return -EINVAL;

    /* drain stale RX bytes (not in Wire, harmless) */
    for (int i = 0; i < 32 && !(REG(bus, REG_SR0) & SR0_RXFFE); i++)
        (void)REG(bus, REG_RXFF);

    wr(bus, REG_CR, (uint8_t)((n << 2) | 0x01));              /* START + read length */

    if (wait_clear(bus, SR0_TXFFF) != 0) return -ETIMEDOUT;
    wr(bus, REG_TXFF, (uint8_t)((addr7 << 1) | 1));           /* SLA+R */
    if (wait_set(bus, SR0_TXC) != 0) return -ETIMEDOUT;
    if (EXTRA_ACK_DELAY_US) delay_us(EXTRA_ACK_DELAY_US);

    if (REG(bus, REG_SR1) & SR1_NACK) {
        wait_set(bus, SR0_STPS);
        return -ENXIO;
    }

    if (wait_set(bus, SR0_RXC) != 0) return -ETIMEDOUT;

    for (uint8_t i = 0; i < n; i++) {
        if (wait_clear(bus, SR0_RXFFE) != 0) return -ETIMEDOUT;
        buf[i] = REG(bus, REG_RXFF);
    }

    if (wait_set(bus, SR0_STPS) != 0) return -ETIMEDOUT;

    wr(bus, REG_CR, 0x02);                                    /* STOP (as Wire does) */
    if (wait_set(bus, SR0_STPS) != 0) return -ETIMEDOUT;
    return 0;
}

/* Address-only probe. TxC is set before the ACK bit is sampled on this
 * controller, so a probe needs a short wait before reading SR1 (otherwise
 * every address "ACKs"). The data path does not use this delay. */
static int i2c_probe(hal_i2c_bus_t bus, uint8_t addr7)
{
    int r = i2c_begin_tx(bus);
    if (r != 0) return r;

    if (wait_clear(bus, SR0_TXFFF) != 0) return -ETIMEDOUT;
    wr(bus, REG_TXFF, (uint8_t)(addr7 << 1));
    if (wait_set(bus, SR0_TXC) != 0) return -ETIMEDOUT;
    delay_us(PROBE_ACK_DELAY_US);

    if (REG(bus, REG_SR1) & SR1_NACK) {
        wait_set(bus, SR0_STPS);                              /* hw sends STOP */
        return -ENXIO;
    }
    wr(bus, REG_CR, 0x02);
    if (wait_set(bus, SR0_STPS) != 0) return -ETIMEDOUT;
    return 0;
}

/* ---------------- HAL API ---------------- */

static void warn_read_limit(uint8_t addr7, const uint8_t *write_data,
                            uint32_t write_len, uint32_t len)
{
    if (g_read_limit_warned) return;
    g_read_limit_warned = true;

    uint8_t reg = (write_data && write_len > 0) ? write_data[0] : 0;
    printf("I2C: read of %u bytes from 0x%02X reg 0x%02X rejected (max 16)\r\n",
           (unsigned)len, (unsigned)addr7, (unsigned)reg);
}

int hal_i2c_init(hal_i2c_bus_t bus, uint32_t freq_hz)
{
    if (bus >= HAL_I2C_BUS_COUNT)
        return -EINVAL;
    if (freq_hz == 0)
        freq_hz = THEJAS32_I2C_DEFAULT_HZ;
    if (freq_hz > THEJAS32_I2C_MAX_HZ)
        return -EINVAL;

    wr(bus, REG_TXCLR, 0xFF);

    uint16_t ch  = (uint16_t)(THEJAS32_I2C_CLK_HZ / (2 * freq_hz));
    uint16_t chh = (uint16_t)(THEJAS32_I2C_CLK_HZ / (4 * freq_hz));
    wr(bus, REG_CHL,  (uint8_t)(ch & 0xFF));
    wr(bus, REG_CHH,  (uint8_t)(ch >> 8));
    wr(bus, REG_CHHL, (uint8_t)(chh & 0xFF));
    wr(bus, REG_CHHH, (uint8_t)(chh >> 8));

    g_bus_freq[bus] = freq_hz;
    g_bus_initialized[bus] = true;

    return 0;
}

int hal_i2c_deinit(hal_i2c_bus_t bus)
{
    if (bus >= HAL_I2C_BUS_COUNT)
        return -EINVAL;
    if (!g_bus_initialized[bus])
        return 0;

    g_bus_initialized[bus] = false;
    g_bus_freq[bus] = 0;

    return 0;
}

int hal_i2c_write(hal_i2c_bus_t bus, uint8_t addr_7bit,
                  const uint8_t *data, uint32_t len)
{
    if (bus >= HAL_I2C_BUS_COUNT || !g_bus_initialized[bus])
        return -ENODEV;
    if (thejas32_i2c_async_busy(bus))
        return -EAGAIN;
    if (!data && len > 0)
        return -EINVAL;
    if (len > 255)
        return -EINVAL;

    /* Zero-length write = address-only probe */
    if (len == 0)
        return i2c_probe(bus, addr_7bit);

    int r = i2c_begin_tx(bus);
    if (r != 0) return r;

    return i2c_end_tx(bus, addr_7bit, data, (uint8_t)len);
}

int hal_i2c_read(hal_i2c_bus_t bus, uint8_t addr_7bit,
                 uint8_t *data, uint32_t len)
{
    if (bus >= HAL_I2C_BUS_COUNT || !g_bus_initialized[bus])
        return -ENODEV;
    if (thejas32_i2c_async_busy(bus))
        return -EAGAIN;
    if (!data)
        return -EINVAL;
    if (len == 0)
        return 0;
    if (len > THEJAS32_I2C_MAX_READ) {
        warn_read_limit(addr_7bit, NULL, 0, len);
        return -ENOTSUP;
    }

    return i2c_request_from(bus, addr_7bit, data, (uint8_t)len);
}

int hal_i2c_write_read(hal_i2c_bus_t bus, uint8_t addr_7bit,
                       const uint8_t *write_data, uint32_t write_len,
                       uint8_t *read_data, uint32_t read_len)
{
    if (bus >= HAL_I2C_BUS_COUNT || !g_bus_initialized[bus])
        return -ENODEV;
    if (thejas32_i2c_async_busy(bus))
        return -EAGAIN;
    if (!write_data && write_len > 0)
        return -EINVAL;
    if (write_len > 255)
        return -EINVAL;
    if (!read_data && read_len > 0)
        return -EINVAL;
    if (write_len == 0 && read_len == 0)
        return 0;
    if (read_len > THEJAS32_I2C_MAX_READ) {
        warn_read_limit(addr_7bit, write_data, write_len, read_len);
        return -ENOTSUP;
    }

    int r = i2c_begin_tx(bus);
    if (r != 0) return r;

    r = i2c_end_tx(bus, addr_7bit, write_data, (uint8_t)write_len);
    if (r != 0) return r;

    return i2c_request_from(bus, addr_7bit, read_data, (uint8_t)read_len);
}
