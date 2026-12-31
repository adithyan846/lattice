/*
 * ADS1015 driver, see ads1015.h.
 *
 * Which chip: the ARIES v3 datasheet says only "I2C ADC IC" (U9).  The ARIES
 * Arduino core reads it as an ADS1015 at 0x48 (cores/arduino/wiring_analog.cpp,
 * the branch for ARIES v2 / v3), and U9's pin numbers (4..7 inputs, 9 SDA,
 * 10 SCL) match TI's.  Register values: TI SBAS473F, table 8-4.
 *
 * One reading:  write config (starts it) -> read config until "ready"
 *               -> select the result register -> read the result
 */

#include "ads1015.h"
#include "hal_adc_bus.h"
#include "hal_errno.h"

#include <stddef.h>

#define BUS_HZ              100000U

#define REG_CONVERSION      0x00U
#define REG_CONFIG          0x01U

#define CFG_OS              0x8000U     /* write: start; read: 1 = ready     */
#define CFG_MUX_AIN0_GND    0x4000U     /* 100b, channel n adds n << 12      */
#define CFG_PGA_4096MV      0x0200U     /* 001b                              */
#define CFG_SINGLE_SHOT     0x0100U
#define CFG_DR_1600SPS      0x0080U     /* 100b                              */
#define CFG_COMP_OFF        0x0003U

#define PERIOD_US           50000U      /* start to start                    */
#define RETRY_US            1000000U    /* after MAX_FAILS                   */
#define MAX_FAILS           3U
#define MAX_BUSY_READS      20U         /* 1600 SPS needs 1 at 500 Hz        */

enum { ST_WAIT = 0, ST_START, ST_READY, ST_SELECT, ST_RESULT };

static uint16_t config_for(uint8_t channel)
{
    return (uint16_t)(CFG_OS | (CFG_MUX_AIN0_GND + ((uint32_t)channel << 12)) |
                      CFG_PGA_4096MV | CFG_SINGLE_SHOT | CFG_DR_1600SPS |
                      CFG_COMP_OFF);
}

static void wait_for(ads1015_t *dev, uint32_t now_us, uint32_t us)
{
    dev->state = ST_WAIT;
    dev->wait_from_us = now_us;
    dev->wait_us = us;
}

static void failed(ads1015_t *dev, int err, uint32_t now_us)
{
    dev->last_error = err;
    dev->error_count++;
    if (dev->fails < MAX_FAILS)
        dev->fails++;
    if (dev->fails >= MAX_FAILS)
        dev->online = false;
    wait_for(dev, now_us, dev->fails >= MAX_FAILS ? RETRY_US : PERIOD_US);
}

static void next_channel(ads1015_t *dev)
{
    for (uint32_t i = 0; i < ADS1015_CHANNELS; i++)
    {
        dev->channel = (uint8_t)((dev->channel + 1U) % ADS1015_CHANNELS);
        if (dev->mask & (1U << dev->channel))
            return;
    }
}

int ads1015_init(ads1015_t *dev, uint8_t channel_mask, uint32_t now_us)
{
    *dev = (ads1015_t){ 0 };
    dev->mask = channel_mask & 0x0FU;
    if (dev->mask == 0U)
        return -EINVAL;

    dev->channel = ADS1015_CHANNELS - 1U;
    next_channel(dev);
    wait_for(dev, now_us, 0);

    int r = hal_adc_bus_init(BUS_HZ);
    dev->bus_ok = (r == 0);
    dev->last_error = r;
    return r;
}

static void begin(ads1015_t *dev, uint32_t now_us)
{
    uint16_t cfg = config_for(dev->channel);
    uint8_t tx[3] = { REG_CONFIG, (uint8_t)(cfg >> 8), (uint8_t)cfg };

    dev->wait_from_us = now_us;
    dev->busy_reads = 0;
    int r = hal_adc_bus_start_write(ADS1015_ADDR, tx, sizeof(tx), now_us);
    if (r != 0)
        failed(dev, r, now_us);
    else
        dev->state = ST_START;
}

static void got_result(ads1015_t *dev, uint16_t word)
{
    /* Two's complement, left-justified: 32768 counts = 4096 mV, so 8 counts
     * = 1 mV.  A grounded input may read slightly below zero. */
    int32_t raw = (int16_t)word;
    if (raw < 0)
        raw = 0;

    dev->sample[dev->channel].pin_mv = (raw + 4) / 8;
    dev->sample[dev->channel].fresh = true;
    dev->fails = 0;
    dev->online = true;
    next_channel(dev);
    /* the period counts from the start of this reading */
    dev->state = ST_WAIT;
    dev->wait_us = PERIOD_US;
}

void ads1015_poll(ads1015_t *dev, uint32_t now_us)
{
    if (!dev->bus_ok)
        return;

    if (dev->state == ST_WAIT)
    {
        if ((uint32_t)(now_us - dev->wait_from_us) >= dev->wait_us)
            begin(dev, now_us);
        return;
    }

    uint8_t rx[HAL_ADC_BUS_MAX_LEN] = { 0 };
    int r = hal_adc_bus_poll(now_us, rx);
    if (r == -EAGAIN)
        return;
    if (r != 0)
    {
        failed(dev, r, now_us);
        return;
    }

    uint16_t word = (uint16_t)((rx[0] << 8) | rx[1]);

    switch (dev->state)
    {
    case ST_START:              /* the chip still points at its config */
        r = hal_adc_bus_start_read(ADS1015_ADDR, 2, now_us);
        dev->state = ST_READY;
        break;

    case ST_READY:
        /* The settings must read back as written: catches another chip, a
         * dead bus (all 0 or all 1) and a chip that restarted. */
        if ((word | CFG_OS) != config_for(dev->channel))
        {
            r = -ENODEV;
            break;
        }
        if (word & CFG_OS)
        {
            uint8_t reg = REG_CONVERSION;
            r = hal_adc_bus_start_write(ADS1015_ADDR, &reg, 1, now_us);
            dev->state = ST_SELECT;
        }
        else if (++dev->busy_reads >= MAX_BUSY_READS)
            r = -ETIMEDOUT;
        else
            r = hal_adc_bus_start_read(ADS1015_ADDR, 2, now_us);
        break;

    case ST_SELECT:
        r = hal_adc_bus_start_read(ADS1015_ADDR, 2, now_us);
        dev->state = ST_RESULT;
        break;

    case ST_RESULT:
        got_result(dev, word);
        break;

    default:
        r = -EINVAL;
        break;
    }

    if (r != 0)
        failed(dev, r, now_us);
}

bool ads1015_take(ads1015_t *dev, uint8_t channel, int32_t *pin_mv)
{
    if (channel >= ADS1015_CHANNELS || !dev->sample[channel].fresh)
        return false;
    dev->sample[channel].fresh = false;
    *pin_mv = dev->sample[channel].pin_mv;
    return true;
}

bool ads1015_online(const ads1015_t *dev)
{
    return dev->online;
}
