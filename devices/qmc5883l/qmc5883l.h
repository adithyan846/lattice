#ifndef LATTICE_QMC5883L_H
#define LATTICE_QMC5883L_H

#include <stdint.h>
#include <stdbool.h>
#include "hal_i2c.h"

/*
 * QMC5883L 3-axis magnetometer (I2C address 0x0D).
 *
 * Common on M10Q / SAM-M10Q GPS + compass modules.  Configured for
 * continuous measurements, 200 Hz, 512x oversampling, +/-8 Gauss
 * (3000 LSB/Gauss = 3 LSB/mG).  The bus must already be initialised by
 * board_init().
 */

#define QMC5883L_I2C_ADDR           0x0DU

#define QMC5883L_OK                 0
#define QMC5883L_ERR_NOT_FOUND     -1
#define QMC5883L_ERR_BUS           -2
#define QMC5883L_ERR_NOT_READY     -3

int qmc5883l_init(hal_i2c_bus_t bus);
/* 0 = new sample published, 1 = data not ready, < 0 = bus error */
int qmc5883l_update(void);
bool qmc5883l_ready(void);
uint8_t qmc5883l_chip_id(void);

#endif
