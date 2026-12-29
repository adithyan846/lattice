#pragma once
#include "hal_gpio.h"
#include "hal_i2c.h"
#include "hal_spi.h"
#include "hal_uart.h"

#define BOARD_LED_RED_PIN    ((hal_gpio_pin_t)24)
#define BOARD_LED_GREEN_PIN  ((hal_gpio_pin_t)22)
#define BOARD_LED_BLUE_PIN   ((hal_gpio_pin_t)23)

#define BOARD_I2C_IMU_BUS    HAL_I2C_BUS_0

/* GPS module compass / magnetometer on I2C0 (shared with the MPU6050 if
 * fitted and with the GPS module's I2C pins). */
#define BOARD_I2C_COMPASS_BUS HAL_I2C_BUS_0
/* On-board AT25SF161 (2 MB) boot flash: SPI3, mode 3, CS0, as in the VEGA
 * ARIES Arduino core (libraries/EEPROM_SPI).  Was wrongly SPI0 (unused).
 * The firmware image lives at the start (the core reserves 0x00000-0x3FFFF).
 * hal_flash refuses any erase/program outside the writable window below:
 * the last two 4 KB sectors, used for saved parameters. */
#define BOARD_SPI_FLASH_BUS      HAL_SPI_BUS_3
#define BOARD_FLASH_SIZE         0x200000UL
#define BOARD_FLASH_WRITE_START  0x1FE000UL
#define BOARD_FLASH_WRITE_END    0x200000UL

/* LSM6DSO on header J7: SPI1CLK / SPI1MOSI / SPI1MISO / SPI1CSN (CS0) */
#define BOARD_SPI_IMU_BUS    HAL_SPI_BUS_1

/* BMP280 on header J4: SPI2CLK / SPI2MOSI / SPI2MISO / SPI2CSN (CS0) */
#define BOARD_SPI_BARO_BUS   HAL_SPI_BUS_2

/* UART0 = USB console + GCS link, UART1 = FlySky iBUS receiver.
 * UART2 has ONE owner, chosen when the firmware is built: each user has its
 * own baud rate and would read the other's bytes.
 *   make                 telemetry radio, raw MAVLink, 57600 (mav_link.h)
 *   make LINK=esp32      ESP32 link, 250000: bench only, the ESP32 is not
 *                        allowed in the competition
 *   make GPS_ON_UART2=1  the GPS, no link at all
 *                        (GPS TX -> UART2 RX, GPS RX -> UART2 TX)
 * The Makefile always passes both settings.  The defaults here only serve the
 * simulators and host tests that do not. */
#ifndef GPS_ON_UART2
#define GPS_ON_UART2         0
#endif
#ifndef LINK_ESP32
#define LINK_ESP32           1
#endif
#define BOARD_UART2_ESP32    (!GPS_ON_UART2 && LINK_ESP32)
#define BOARD_UART2_RADIO    (!GPS_ON_UART2 && !LINK_ESP32)
#define BOARD_RADIO_UART     HAL_UART_2
#define BOARD_GPS_UART       HAL_UART_2

/*
 * Bring up board GPIO and the sensor SPI buses.
 * Returns 0 on success, or the first negative HAL error.
 */
int board_init(void);
