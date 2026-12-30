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

/* ----------------------------------------------------------------------------
 * WHO OWNS WHICH PORT
 *
 * UART0 is the USB console and GCS link.  UART1 and UART2 have ONE owner each,
 * chosen when the firmware is built: every device has its own baud rate and
 * would read the other's bytes.  Two owners for one port stop the build.
 *
 *                          UART1       UART2                       receiver
 *   make                   iBUS        telemetry radio (57600)     iBUS
 *   make RC=ppm            GPS         telemetry radio             PPM, GPIO3
 *   make LINK=esp32        iBUS        ESP32 link (250000), bench only: not
 *                                      allowed in the competition
 *   make GPS_ON_UART2=1    iBUS        GPS, no link at all
 *
 * GPS wiring: GPS TX -> board RX, GPS RX -> board TX.
 * The Makefile always passes all settings.  The defaults here only serve the
 * simulators and host tests that do not.
 * -------------------------------------------------------------------------- */
#ifndef RC_PPM
#define RC_PPM               0
#endif
#ifndef GPS_ON_UART1
#define GPS_ON_UART1         0
#endif
#ifndef GPS_ON_UART2
#define GPS_ON_UART2         0
#endif
#ifndef LINK_ESP32
#define LINK_ESP32           (!GPS_ON_UART2)
#endif
#ifndef LINK_RADIO
#define LINK_RADIO           (!LINK_ESP32 && !GPS_ON_UART2)
#endif

#if (!RC_PPM) + (GPS_ON_UART1 != 0) > 1
#error "UART1 has two owners: the iBUS receiver and the GPS.  Use RC=ppm for GPS_ON_UART1=1."
#endif
#if (LINK_ESP32 != 0) + (LINK_RADIO != 0) + (GPS_ON_UART2 != 0) > 1
#error "UART2 has two owners.  Choose one of LINK=radio, LINK=esp32, GPS_ON_UART2=1."
#endif
#if GPS_ON_UART1 && GPS_ON_UART2
#error "The GPS is on two ports.  Choose GPS_ON_UART1=1 or GPS_ON_UART2=1."
#endif

#define BOARD_UART2_ESP32    (LINK_ESP32 != 0)
#define BOARD_UART2_RADIO    (LINK_RADIO != 0)
#define BOARD_RADIO_UART     HAL_UART_2
#define BOARD_RC_UART        HAL_UART_1

#define BOARD_HAS_GPS        (GPS_ON_UART1 || GPS_ON_UART2)
#if GPS_ON_UART1
#define BOARD_GPS_UART       HAL_UART_1     /* RX = J2_15, TX = J2_13 */
#define BOARD_GPS_UART_NAME  "UART1"
#else
#define BOARD_GPS_UART       HAL_UART_2     /* RX = J5_1, TX = J5_2 */
#define BOARD_GPS_UART_NAME  "UART2"
#endif

/* PPM receiver: GPIO3 = header J2 pin 16 (ARIES v3 datasheet, section 5, row 40)
 * = interrupt 13 (BSP interrupt.h GPIO_3_IRQ; THEJAS32 datasheet, table 4: GPIO =
 * 10..22).  Only GPIO0..GPIO11 have a documented interrupt.  Nothing else uses
 * this pin: the LEDs are GPIO22..24, chip selects are the SPI blocks' own pins,
 * and the ESC signals are PWM pins.  Uses TIMER_0 as well (edge_capture.c).
 *   >>> 3.3 V ONLY.  Measure the receiver's signal first: NOTE_rx.md. <<< */
#define BOARD_PPM_PIN        ((hal_gpio_pin_t)3)
#define BOARD_PPM_PIN_NAME   "GPIO3 (J2 pin 16)"

/*
 * Bring up board GPIO and the sensor SPI buses.
 * Returns 0 on success, or the first negative HAL error.
 */
int board_init(void);
