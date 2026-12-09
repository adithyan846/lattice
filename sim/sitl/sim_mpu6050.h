#ifndef SIM_MPU6050_H
#define SIM_MPU6050_H

#include <stdint.h>
#include "hal_i2c.h"

/* Simulated MPU6050 that reads from the SITL plant instead of I2C. */
int sim_mpu6050_init(hal_i2c_bus_t bus);
int sim_mpu6050_init_addr(hal_i2c_bus_t bus, uint8_t addr_7bit);
int sim_mpu6050_update(void);
int sim_mpu6050_calibrate(void);
int sim_mpu6050_get_offsets(void *offsets);
int sim_mpu6050_set_offsets(const void *offsets);
uint8_t sim_mpu6050_last_who_am_i(void);
bool sim_mpu6050_is_genuine(void);

#endif