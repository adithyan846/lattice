#pragma once
#include <stdint.h>

/*
 * Non-blocking I2C master for the on-board ADC (ARIES v3: I2C2, wired only to
 * the ADC chip U9).
 *
 * hal_i2c.h waits for every byte (about 100 us each at 100 kHz), which is too
 * long for the 2 ms control tick.  Here a transfer is started, then moved on
 * by hal_adc_bus_poll(), which looks at the status register once, does at most
 * one step and returns.  It never waits.
 *
 * One transfer at a time.  Call from one place only (not from an interrupt).
 */

#define HAL_ADC_BUS_MAX_LEN     4U

int hal_adc_bus_init(uint32_t freq_hz);

/* Start a transfer.  0 = started, -EAGAIN = one is still running. */
int hal_adc_bus_start_write(uint8_t addr_7bit, const uint8_t *data, uint32_t len,
                            uint32_t now_us);
int hal_adc_bus_start_read(uint8_t addr_7bit, uint32_t len, uint32_t now_us);

/*
 * Move the transfer on by one step.
 *   -EAGAIN     still running, call again next tick
 *   0           done; for a read, `data` (HAL_ADC_BUS_MAX_LEN bytes) is filled
 *   -ENXIO      nobody answered at this address
 *   -EIO        the device refused a data byte
 *   -ETIMEDOUT  a step took too long; the transfer was dropped
 *   -EINVAL     no transfer was started
 */
int hal_adc_bus_poll(uint32_t now_us, uint8_t *data);
