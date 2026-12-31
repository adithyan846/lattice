#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    HAL_I2C_BUS_0 = 0,
    HAL_I2C_BUS_1 = 1,
    HAL_I2C_BUS_COUNT = 2,
} hal_i2c_bus_t;

int hal_i2c_init(hal_i2c_bus_t bus, uint32_t freq_hz);
/* A zero-length write performs an address-only probe and is the recommended
 * way to scan the bus (0 = ACK, -ENXIO = no device, -ETIMEDOUT = bus fault). */
int hal_i2c_write(hal_i2c_bus_t bus, uint8_t addr_7bit, const uint8_t *data, uint32_t len);
int hal_i2c_read(hal_i2c_bus_t bus, uint8_t addr_7bit, uint8_t *data, uint32_t len);
int hal_i2c_write_read(hal_i2c_bus_t bus, uint8_t addr_7bit,
                       const uint8_t *write_data, uint32_t write_len,
                       uint8_t *read_data, uint32_t read_len);
int hal_i2c_deinit(hal_i2c_bus_t bus);

/* All blocking calls from now on together may wait this long; after that every
 * wait ends with -ETIMEDOUT.  0 = no such limit (a stuck bus then takes about half
 * a second per call).  Set it, do the transfers, set it back to 0.  No effect in
 * the FreeRTOS build. */
void hal_i2c_set_limit_us(uint32_t us);

/* Background transfer: returns at once, the platform moves the bytes during its
 * busy waits.  Give tx to write or rx to read (at most 16 bytes), the other one
 * NULL; the buffer must stay valid until the end.  One transfer at a time per bus;
 * the blocking calls above return -EAGAIN on that bus meanwhile.
 *   start:  0 = started, -EAGAIN = the last one is still running
 *   result: -EAGAIN = running, 0 = done, -ENXIO = no device, -EIO = data
 *           refused, -ETIMEDOUT = bus stuck */
int hal_i2c_xfer_start(hal_i2c_bus_t bus, uint8_t addr_7bit,
                       const uint8_t *tx, uint8_t *rx, uint32_t len);
int hal_i2c_xfer_result(hal_i2c_bus_t bus);
