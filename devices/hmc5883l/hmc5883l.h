#ifndef LATTICE_HMC5883L_H
#define LATTICE_HMC5883L_H

#include <stdint.h>
#include <stdbool.h>
#include "hal_i2c.h"

/*
 * HMC5883L / QMC5883L-clone honeywell-style 3-axis magnetometer at 0x1E.
 *
 * Configured for continuous measurements, 15 Hz, 8 samples averaged,
 * gain 1 (+/-1.3 Ga, 1090 LSB/Gauss).  Identification registers
 * 0x0A..0x0C must read 'H', '4', '3' (0x48 0x34 0x33).
 */

#define HMC5883L_I2C_ADDR           0x1EU

#define HMC5883L_OK                 0
#define HMC5883L_ERR_NOT_FOUND     -1
#define HMC5883L_ERR_BUS           -2
#define HMC5883L_ERR_ID            -3
#define HMC5883L_ERR_NOT_READY     -4

int hmc5883l_init(hal_i2c_bus_t bus);
int hmc5883l_update(void);
uint8_t hmc5883l_last_id(void);

#endif
