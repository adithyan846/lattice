#pragma once
#include "hal_gpio.h"
#include "hal_i2c.h"
#include "hal_spi.h"
#include "hal_uart.h"
#include "ports.h"       /* which device is on which port: change it there */

#define BOARD_LED_RED_PIN    ((hal_gpio_pin_t)24)
#define BOARD_LED_GREEN_PIN  ((hal_gpio_pin_t)22)
#define BOARD_LED_BLUE_PIN   ((hal_gpio_pin_t)23)

#define BOARD_I2C_IMU_BUS    ((hal_i2c_bus_t)PORT_IMU_I2C)       /* MPU6050 */
#define BOARD_I2C_COMPASS_BUS ((hal_i2c_bus_t)PORT_COMPASS_I2C)  /* on the GPS module */
#define BOARD_ESP_I2C_BUS    ((hal_i2c_bus_t)PORT_ESP_I2C)       /* only if PORT_ESP_I2C is set */

/* On-board AT25SF161 (2 MB) boot flash: SPI3, mode 3, CS0, as in the VEGA
 * ARIES Arduino core (libraries/EEPROM_SPI).  Was wrongly SPI0 (unused).
 * The firmware image lives at the start (the core reserves 0x00000-0x3FFFF).
 * hal_flash refuses any erase/program outside the writable window below:
 * the last two 4 KB sectors, used for saved parameters. */
#define BOARD_SPI_FLASH_BUS      HAL_SPI_BUS_3
#define BOARD_FLASH_SIZE         0x200000UL
#define BOARD_FLASH_WRITE_START  0x1FE000UL
#define BOARD_FLASH_WRITE_END    0x200000UL

/* LSM6DSO, hardware CS0.  SPI1 = header J7: SPI1CLK / MOSI / MISO / CSN */
#define BOARD_SPI_IMU_BUS    ((hal_spi_bus_t)PORT_IMU_SPI)

/* BMP280, hardware CS0.  SPI2 = header J4: SPI2CLK / MOSI / MISO / CSN */
#define BOARD_SPI_BARO_BUS   ((hal_spi_bus_t)PORT_BARO_SPI)

/* UART0 = USB console + GCS link (fixed).  Wire each device crossed:
 * its TX -> UARTx RX, its RX -> UARTx TX. */
#define BOARD_RC_UART        ((hal_uart_t)PORT_RC_UART)
#define BOARD_GPS_UART       ((hal_uart_t)PORT_GPS_UART)
#define BOARD_GPS_ENABLED    (PORT_GPS_UART != PORT_NONE)
#define BOARD_ESP_UART       ((hal_uart_t)PORT_ESP_UART)        /* only if PORT_ESP_UART is set */

/*
 * Bring up board GPIO and the sensor I2C and SPI buses.
 * Returns 0 on success, or the first negative HAL error.
 */
int board_init(void);
