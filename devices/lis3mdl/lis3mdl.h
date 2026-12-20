#ifndef LATTICE_LIS3MDL_H
#define LATTICE_LIS3MDL_H

#include <stdint.h>
#include <stdbool.h>
#include "hal_i2c.h"

/*
 * ST LIS3MDL 3-axis magnetometer (I2C address 0x1C or 0x1E).
 *
 * Configured for continuous measurements, 80 Hz, ultra-high performance,
 * +/-4 Gauss (6842 LSB/Gauss).  WHO_AM_I (0x4F) must read 0x3D.
 */

#define LIS3MDL_I2C_ADDR_DEFAULT    0x1CU
#define LIS3MDL_I2C_ADDR_ALT        0x1EU

#define LIS3MDL_OK                  0
#define LIS3MDL_ERR_NOT_FOUND      -1
#define LIS3MDL_ERR_BUS            -2
#define LIS3MDL_ERR_ID             -3
#define LIS3MDL_ERR_NOT_READY      -4

int lis3mdl_init(hal_i2c_bus_t bus, uint8_t addr_7bit);
int lis3mdl_update(void);
uint8_t lis3mdl_last_id(void);
uint8_t lis3mdl_address(void);

#endif
