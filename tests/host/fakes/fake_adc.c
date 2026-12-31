/* The battery ADC as the flight loop sees it (devices/ads1015): one reading every
 * 50 ms of g_fake_pack_mv through the default 6.6 divider, or none at all. */
#include "ads1015.h"
#include "fake_adc.h"

#include <string.h>

int32_t g_fake_pack_mv = -1;

int ads1015_init(ads1015_t *d, uint8_t mask, uint32_t now_us)
{
    memset(d, 0, sizeof(*d));
    d->mask = mask;
    d->wait_from_us = now_us;
    return 0;
}

void ads1015_poll(ads1015_t *d, uint32_t now_us)
{
    if (g_fake_pack_mv < 0 || (uint32_t)(now_us - d->wait_from_us) < 50000U)
        return;
    d->wait_from_us = now_us;
    d->sample[0].pin_mv = g_fake_pack_mv * 10 / 66;
    d->sample[0].fresh = true;
}

bool ads1015_take(ads1015_t *d, uint8_t channel, int32_t *pin_mv)
{
    if (!d->sample[channel].fresh)
        return false;
    d->sample[channel].fresh = false;
    *pin_mv = d->sample[channel].pin_mv;
    return true;
}
