#ifndef LATTICE_IST8310_H
#define LATTICE_IST8310_H

#include <stdint.h>
#include <stdbool.h>
#include "hal_i2c.h"

/*
 * IST8310 3-axis magnetometer.
 *
 * Datasheet default is 0x0E, but some GPS + compass modules (including the
 * one on this drone) strap it to 0x0C.  Both are tried by the compass
 * interface.  The part only has a single-measurement mode: each update reads
 * the last result and starts the next conversion.  WHO_AM_I (0x00) reads
 * 0x10.
 *
 * Resolution is 0.3 uT/LSB = 3 mG/LSB, so the raw value times 3 gives
 * milli-Gauss.
 */

#define IST8310_I2C_ADDR_DEFAULT    0x0EU
#define IST8310_I2C_ADDR_ALT        0x0CU

#define IST8310_OK                  0
#define IST8310_ERR_NOT_FOUND      -1
#define IST8310_ERR_BUS            -2
#define IST8310_ERR_ID             -3
#define IST8310_ERR_NOT_READY      -4

int ist8310_init(hal_i2c_bus_t bus, uint8_t addr_7bit);
/* 0 = new sample published, < 0 = bus error */
int ist8310_update(void);

/* The same read without waiting, for the armed loop: read, then the next
 * conversion, moved on by the background I2C transfers (hal_i2c_xfer_*).
 *   start: 0 = running, < 0 = error
 *   poll:  IST8310_BUSY = running, 0 = finished, new sample published,
 *          1 = finished, but the data was from before a failed read, < 0 = error */
#define IST8310_BUSY                2
int ist8310_bg_start(void);
int ist8310_bg_poll(void);

uint8_t ist8310_last_id(void);
uint8_t ist8310_address(void);

#endif
