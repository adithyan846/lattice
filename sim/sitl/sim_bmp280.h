#ifndef SIM_BMP280_H
#define SIM_BMP280_H

#include <stdint.h>
#include "hal_spi.h"

/* Simulated BMP280 that reads from the SITL plant instead of SPI. */
int sim_bmp280_init(hal_spi_bus_t bus);
int sim_bmp280_update(void);
int sim_bmp280_start_continuous(void);
int sim_bmp280_poll(void);
uint8_t sim_bmp280_last_chip_id(void);

#endif