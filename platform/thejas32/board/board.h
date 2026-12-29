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
 *
 * Layout, read back from the chip on 2026-12-18 (notes/wiki/Ground Station.md):
 *   0x000000-0x001FFF  bootloader
 *   0x040000           upload header (128 bytes), then the firmware at 0x040080
 *   0x07E080           highest end a firmware can have: it must fit the 248 KB
 *                      of RAM it is copied to (platform/thejas32/thejas32.ld)
 *   0x080000-0x1FDFFF  flight log (app/src/flog.c), 382 sectors
 *   0x1FE000-0x1FFFFF  saved parameters (app/src/param_store.c)
 * There are two separate write windows in hal_flash: the parameter functions
 * cannot write the log and the log functions cannot write anything else. */
#define BOARD_SPI_FLASH_BUS      HAL_SPI_BUS_3
#define BOARD_FLASH_SIZE         0x200000UL
#define BOARD_FLASH_WRITE_START  0x1FE000UL     /* parameters */
#define BOARD_FLASH_WRITE_END    0x200000UL
#define BOARD_FLASH_FW_END_MAX   0x07E080UL     /* 0x040080 + 248 KB */
#define BOARD_FLASH_LOG_START    0x080000UL
#define BOARD_FLASH_LOG_END      0x1FE000UL
#define BOARD_FLASH_LOG_SIZE     (BOARD_FLASH_LOG_END - BOARD_FLASH_LOG_START)

_Static_assert(BOARD_FLASH_LOG_START >= BOARD_FLASH_FW_END_MAX, "log overlaps the firmware");
_Static_assert(BOARD_FLASH_LOG_END <= BOARD_FLASH_WRITE_START, "log overlaps the parameters");
_Static_assert(BOARD_FLASH_LOG_START % 4096U == 0U && BOARD_FLASH_LOG_END % 4096U == 0U,
               "the log must be whole sectors");

/* LSM6DSO on header J7: SPI1CLK / SPI1MOSI / SPI1MISO / SPI1CSN (CS0) */
#define BOARD_SPI_IMU_BUS    HAL_SPI_BUS_1

/* BMP280 on header J4: SPI2CLK / SPI2MOSI / SPI2MISO / SPI2CSN (CS0) */
#define BOARD_SPI_BARO_BUS   HAL_SPI_BUS_2

/* UART0 = USB console + GCS link, UART1 = FlySky iBUS receiver,
 * UART2 = ESP32 link OR the GPS, never both: the GPS driver changes the baud
 * rate, and each of the two would read the other's bytes.
 *   default             UART2 is the ESP32's (250000 baud), GPS off
 *   make GPS_ON_UART2=1 UART2 is the GPS's, no ESP32 link
 *                       (GPS TX -> UART2 RX, GPS RX -> UART2 TX) */
#ifndef GPS_ON_UART2
#define GPS_ON_UART2         0
#endif
#define BOARD_GPS_UART       HAL_UART_2

/*
 * Bring up board GPIO and the sensor SPI buses.
 * Returns 0 on success, or the first negative HAL error.
 */
int board_init(void);
