#ifndef ADS1015_H
#define ADS1015_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * ADS1015: 4-channel 12-bit I2C ADC, on the ARIES v3 board (U9)
 *
 *   bus      I2C2, used by nothing else (hal_adc_bus.h)
 *   address  0x48 (ADDR pin to GND)
 *   inputs   ADC_CH0..3 on header J10, pins 2, 4, 6, 8
 *
 * MAXIMUM VOLTAGE AT AN INPUT PIN: 3.3 V, the chip's supply (TI SBAS473F,
 * table 6.3: GND to VDD).  Damage above VDD + 0.3 V (table 6.1).  The 4.096 V
 * range used here only sets the scale; it does not raise that limit.
 *
 * ads1015_poll() never waits: call it once per tick.  A reading takes about
 * 22 polls (44 ms at 500 Hz).
 * ========================================================================== */

#define ADS1015_ADDR            0x48U
#define ADS1015_CHANNELS        4U
#define ADS1015_PIN_MAX_MV      3300

typedef struct
{
    int32_t  pin_mv;            /* voltage at the pin                      */
    bool     fresh;             /* not taken yet                           */
} ads1015_sample_t;

typedef struct
{
    uint8_t  mask;              /* bit n = read channel n                  */
    uint8_t  channel;           /* being converted                         */
    uint8_t  state;
    uint8_t  busy_reads;        /* "still converting" answers so far       */
    uint8_t  fails;             /* in a row                                */
    bool     online;            /* last reading worked                     */
    bool     bus_ok;
    uint32_t wait_from_us;
    uint32_t wait_us;
    int      last_error;        /* negative errno, 0 = none so far         */
    uint32_t error_count;
    ads1015_sample_t sample[ADS1015_CHANNELS];
} ads1015_t;

/* Sets the bus clock; does not talk to the chip, so it is quick and works with
 * no chip fitted.  Returns 0 or a negative errno. */
int  ads1015_init(ads1015_t *dev, uint8_t channel_mask, uint32_t now_us);

/* One small step.  After a fault it tries again by itself. */
void ads1015_poll(ads1015_t *dev, uint32_t now_us);

/* True once per new reading. */
bool ads1015_take(ads1015_t *dev, uint8_t channel, int32_t *pin_mv);

/* The chip answers and its readings can be trusted. */
bool ads1015_online(const ads1015_t *dev);

#endif
