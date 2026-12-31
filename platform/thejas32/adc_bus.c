/*
 * Lattice HAL: non-blocking I2C2 for the on-board ADC (VEGA THEJAS32, ARIES v3)
 *
 * Same registers and same order of steps as platform/thejas32/i2c.c, but each
 * busy-wait there is a state here, looked at once per hal_adc_bus_poll().
 *
 * Where the numbers come from:
 *   - I2C 2 base 0x1000_1000: THEJAS32 datasheet, memory map; the VEGA SDK has
 *     the same address as I2C_ADC (8) in bsp/include/i2c.h.
 *   - I2C2 goes to the ADC chip U9: ARIES v3.0 datasheet, pin table (21, 22).
 *   - Register offsets and bits: VEGA SDK bsp/include/i2c.h and i2c.c, and the
 *     ARIES Arduino core, cores/arduino/Wire8.h.
 */

#include "hal_adc_bus.h"
#include "hal_errno.h"

#include <stdbool.h>
#include <stddef.h>

#define ADC_BUS_BASE        0x10001000UL
#define ADC_BUS_CLK_HZ      100000000UL
#define ADC_BUS_MIN_HZ      10000UL
#define ADC_BUS_MAX_HZ      400000UL

/* A step that has not finished after this long is a fault. */
#define STEP_TIMEOUT_US     20000U
/* TxC is set before the ACK bit is sampled on this controller (see i2c_probe()
 * in i2c.c), so a byte is judged only this long after it was queued.  One byte
 * plus ACK is 90 us at 100 kHz.  Costs nothing at one poll per 2 ms tick. */
#define ACK_SETTLE_US       200U

#define REG_CR      0x00U
#define REG_SR0     0x01U
#define REG_SR1     0x02U
#define REG_TXFF    0x04U
#define REG_RXFF    0x05U
#define REG_CHL     0x06U
#define REG_CHH     0x07U
#define REG_CHHL    0x08U
#define REG_CHHH    0x09U
#define REG_TXCLR   0x0AU

#define CR_START    0x01U
#define CR_STOP     0x02U

#define SR0_STAS    0x01U
#define SR0_STPS    0x02U
#define SR0_TXFFF   0x04U
#define SR0_TXFFE   0x08U
#define SR0_TXC     0x10U
#define SR0_RXFFE   0x40U
#define SR0_RXC     0x80U
#define SR1_NACK    0x01U

#define RX_FIFO_DEPTH   16U

#ifdef ADC_BUS_HOST_TEST            /* the unit test supplies a fake controller */
static uint8_t rd(uint32_t off);
static void    wr(uint32_t off, uint8_t v);
#else
static inline uint8_t rd(uint32_t off)
{
    return *(volatile uint8_t *)(ADC_BUS_BASE + off);
}

static inline void wr(uint32_t off, uint8_t v)
{
    *(volatile uint8_t *)(ADC_BUS_BASE + off) = v;
    __asm__ __volatile__ ("fence");
}
#endif

typedef enum
{
    ST_IDLE = 0,
    ST_W_TXIDLE,        /* write: transmitter empty, then START        */
    ST_W_START,         /* START sent, then address                    */
    ST_W_BYTE,          /* byte sent and ACKed, then next byte or STOP */
    ST_R_BEGIN,         /* read: FIFO free, then START + address       */
    ST_R_ADDR,          /* address sent and ACKed                      */
    ST_R_DATA,          /* all bytes received                          */
    ST_R_STOPPED,       /* controller ended the read, then STOP        */
    ST_STOP,            /* STOP sent: transfer done                    */
} bus_state_t;

static struct
{
    bool        ready;
    bus_state_t state;
    uint32_t    step_us;        /* when the present step began */
    uint8_t     addr;
    uint8_t     len;
    uint8_t     pos;            /* data bytes queued so far */
    uint8_t     buf[HAL_ADC_BUS_MAX_LEN];
} g;

static void step_to(bus_state_t next, uint32_t now_us)
{
    g.state = next;
    g.step_us = now_us;
}

static int fail(int err)
{
    g.state = ST_IDLE;
    return err;
}

int hal_adc_bus_init(uint32_t freq_hz)
{
    if (freq_hz < ADC_BUS_MIN_HZ || freq_hz > ADC_BUS_MAX_HZ)
        return -EINVAL;

    uint32_t half    = ADC_BUS_CLK_HZ / (2U * freq_hz);
    uint32_t quarter = ADC_BUS_CLK_HZ / (4U * freq_hz);

    wr(REG_TXCLR, 0xFF);
    wr(REG_CHL,  (uint8_t)(half & 0xFFU));
    wr(REG_CHH,  (uint8_t)(half >> 8));
    wr(REG_CHHL, (uint8_t)(quarter & 0xFFU));
    wr(REG_CHHH, (uint8_t)(quarter >> 8));

    g.state = ST_IDLE;
    g.ready = true;
    return 0;
}

static int start_check(uint32_t len)
{
    if (!g.ready)
        return -ENODEV;
    if (len == 0U || len > HAL_ADC_BUS_MAX_LEN)
        return -EINVAL;
    if (g.state != ST_IDLE)
        return -EAGAIN;
    return 0;
}

int hal_adc_bus_start_write(uint8_t addr_7bit, const uint8_t *data, uint32_t len,
                            uint32_t now_us)
{
    if (data == NULL)
        return -EINVAL;
    int r = start_check(len);
    if (r != 0)
        return r;

    for (uint32_t i = 0; i < len; i++)
        g.buf[i] = data[i];
    g.addr = addr_7bit;
    g.len = (uint8_t)len;
    g.pos = 0;

    wr(REG_TXCLR, 0xFF);
    step_to(ST_W_TXIDLE, now_us);
    return 0;
}

int hal_adc_bus_start_read(uint8_t addr_7bit, uint32_t len, uint32_t now_us)
{
    int r = start_check(len);
    if (r != 0)
        return r;

    g.addr = addr_7bit;
    g.len = (uint8_t)len;
    step_to(ST_R_BEGIN, now_us);
    return 0;
}

/* Is the hardware ready for the next step? */
static bool step_ready(uint8_t sr0, uint32_t age_us)
{
    switch (g.state)
    {
    case ST_W_TXIDLE:   return (sr0 & (SR0_TXFFE | SR0_TXC)) == (SR0_TXFFE | SR0_TXC);
    case ST_W_START:    return (sr0 & SR0_STAS) != 0U;
    case ST_W_BYTE:
    case ST_R_ADDR:     return (sr0 & SR0_TXC) != 0U && age_us >= ACK_SETTLE_US;
    case ST_R_BEGIN:    return (sr0 & SR0_TXFFF) == 0U;
    case ST_R_DATA:     return (sr0 & SR0_RXC) != 0U;
    case ST_R_STOPPED:
    case ST_STOP:       return (sr0 & SR0_STPS) != 0U;
    case ST_IDLE:       break;
    }
    return false;
}

int hal_adc_bus_poll(uint32_t now_us, uint8_t *data)
{
    if (g.state == ST_IDLE)
        return -EINVAL;

    uint32_t age_us = now_us - g.step_us;

    if (!step_ready(rd(REG_SR0), age_us))
    {
        /* Checked after the hardware: a late caller is not a bus fault. */
        if (age_us < STEP_TIMEOUT_US)
            return -EAGAIN;
        wr(REG_CR, CR_STOP);            /* let go of the bus, do not wait */
        wr(REG_TXCLR, 0xFF);
        return fail(-ETIMEDOUT);
    }

    switch (g.state)
    {
    case ST_W_TXIDLE:
        wr(REG_CR, CR_START);
        step_to(ST_W_START, now_us);
        break;

    case ST_W_START:
        wr(REG_TXFF, (uint8_t)(g.addr << 1));
        step_to(ST_W_BYTE, now_us);
        break;

    case ST_W_BYTE:
        if (rd(REG_SR1) & SR1_NACK)     /* the controller sends STOP itself */
            return fail(g.pos == 0U ? -ENXIO : -EIO);
        if (g.pos < g.len)
        {
            wr(REG_TXFF, g.buf[g.pos++]);
            step_to(ST_W_BYTE, now_us);
        }
        else
        {
            wr(REG_CR, CR_STOP);
            step_to(ST_STOP, now_us);
        }
        break;

    case ST_R_BEGIN:
        /* old bytes would shift the result; at most one FIFO of them */
        for (uint32_t i = 0; i < RX_FIFO_DEPTH && !(rd(REG_SR0) & SR0_RXFFE); i++)
            (void)rd(REG_RXFF);
        wr(REG_CR, (uint8_t)((g.len << 2) | CR_START));
        wr(REG_TXFF, (uint8_t)((g.addr << 1) | 1U));
        step_to(ST_R_ADDR, now_us);
        break;

    case ST_R_ADDR:
        if (rd(REG_SR1) & SR1_NACK)
            return fail(-ENXIO);
        step_to(ST_R_DATA, now_us);
        break;

    case ST_R_DATA:
        for (uint32_t i = 0; i < g.len; i++)
        {
            if (rd(REG_SR0) & SR0_RXFFE)
            {
                wr(REG_CR, CR_STOP);
                return fail(-EIO);      /* "complete" but bytes are missing */
            }
            g.buf[i] = rd(REG_RXFF);
        }
        step_to(ST_R_STOPPED, now_us);
        break;

    case ST_R_STOPPED:
        wr(REG_CR, CR_STOP);            /* as the vendor driver does */
        step_to(ST_STOP, now_us);
        break;

    case ST_STOP:
        if (data != NULL)
            for (uint32_t i = 0; i < g.len; i++)
                data[i] = g.buf[i];
        g.state = ST_IDLE;
        return 0;

    case ST_IDLE:
        break;
    }
    return -EAGAIN;
}
