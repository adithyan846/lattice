#ifndef SIM_LSM6DSO_H
#define SIM_LSM6DSO_H

#include <stdint.h>
#include "hal_spi.h"

/* Simulated LSM6DSO that reads from the SITL plant instead of SPI. */
int sim_lsm6dso_init(hal_spi_bus_t bus);
int sim_lsm6dso_update(void);
uint8_t sim_lsm6dso_last_who_am_i(void);

#endif