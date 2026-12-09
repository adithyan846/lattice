#ifndef SIM_HAL_H
#define SIM_HAL_H

#include <stdint.h>
#include <stdbool.h>

#include "hal_timer.h"
#include "hal_uart.h"
#include "hal_gpio.h"
#include "hal_pwm.h"
#include "hal_i2c.h"
#include "hal_spi.h"

/* Simulated HAL for SITL.  The firmware calls these; the SITL harness
 * drives simulated time and intercepts I/O. */

void sim_hal_init(void);
void sim_hal_set_time_us(uint32_t t_us);
uint32_t sim_hal_time_us(void);

/* UART: captures output into a ring buffer the harness can read. */
int sim_hal_uart_write(hal_uart_t uart, const uint8_t *data, uint32_t len);
int sim_hal_uart_read(hal_uart_t uart, uint8_t *data, uint32_t len, uint32_t timeout_ms);
size_t sim_hal_uart_read_available(void);
void sim_hal_uart_peek(char *buf, size_t len);

/* GPIO: just tracks LED state. */
int sim_hal_gpio_write(hal_gpio_pin_t pin, hal_gpio_level_t level);
bool sim_hal_gpio_read(hal_gpio_pin_t pin);

/* PWM: the ESC driver calls this; the harness reads motor_us[4]. */
int sim_hal_pwm_write(const uint32_t *pulse_us, uint32_t count);
void sim_hal_pwm_get(uint16_t motor_us[4]);

/* I2C/SPI: no-ops for SITL since sensor drivers are replaced. */
int sim_hal_i2c_write(hal_i2c_bus_t bus, uint8_t addr, const uint8_t *data, uint32_t len);
int sim_hal_i2c_read(hal_i2c_bus_t bus, uint8_t addr, uint8_t *data, uint32_t len);
int sim_hal_i2c_write_read(hal_i2c_bus_t bus, uint8_t addr,
                           const uint8_t *wdata, uint32_t wlen,
                           uint8_t *rdata, uint32_t rlen);
int sim_hal_spi_transfer(hal_spi_bus_t bus, const uint8_t *tx, uint8_t *rx, uint32_t len, uint32_t timeout_ms);

#endif