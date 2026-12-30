/*
 * ports.h - WHICH DEVICE IS ON WHICH PORT.  Change the wiring here only.
 *
 * Every number is the port number on the ARIES v3: 2 means UART2, I2C2, SPI2...
 * PORT_NONE = not fitted (only where the comment says so).
 * After a change: make clean && make.  Two devices on one UART or SPI bus, or
 * a port that does not exist, stop the build with a message that says so.
 *
 * One build only, without editing this file (use its own build folder):
 *   make BUILD_DIR=build/x EXTRA_CFLAGS="-DPORT_GPS_UART=PORT_NONE"
 *
 * Fixed by the board, so not listed: UART0 is the USB console, SPI3 the boot
 * flash.
 */
#pragma once

#define PORT_NONE               (-1)

/* ---- UART (1 or 2) ------------------------------------------------------ */
#ifndef PORT_RC_UART
#define PORT_RC_UART            1       /* FlySky iBUS receiver               */
#endif
#ifndef PORT_GPS_UART
#define PORT_GPS_UART           2       /* u-blox SAM-M10Q, or PORT_NONE      */
#endif

/* ---- ESP32 link: I2C *or* UART, or both PORT_NONE = no ESP32 ------------
 * The ESP32 sketch has the same choice: LINK_USE_I2C in lattice_esp32.ino. */
#ifndef PORT_ESP_I2C
#define PORT_ESP_I2C            1       /* its own bus: no sensor beside it   */
#endif
#ifndef PORT_ESP_UART
#define PORT_ESP_UART           PORT_NONE
#endif
#ifndef PORT_ESP_I2C_ADDR
#define PORT_ESP_I2C_ADDR       0x2A    /* = LINK_I2C_ADDR in the sketch      */
#endif
#ifndef PORT_ESP_I2C_HZ
#define PORT_ESP_I2C_HZ         400000  /* 100 Hz of samples needs 400 kHz    */
#endif

/* ---- I2C sensors (0 or 1); they may share a bus -------------------------- */
#ifndef PORT_COMPASS_I2C
#define PORT_COMPASS_I2C        0       /* magnetometer on the GPS module     */
#endif
#ifndef PORT_IMU_I2C
#define PORT_IMU_I2C            0       /* MPU6050, if fitted                 */
#endif

/* ---- SPI sensors (0, 1 or 2) --------------------------------------------- */
#ifndef PORT_IMU_SPI
#define PORT_IMU_SPI            1       /* LSM6DSO, header J7                 */
#endif
#ifndef PORT_BARO_SPI
#define PORT_BARO_SPI           2       /* BMP280, header J4                  */
#endif

/* "2" from PORT_GPS_UART, for messages: "UART" PORT_TEXT(PORT_GPS_UART) */
#define PORT_TEXT_(x)           #x
#define PORT_TEXT(x)            PORT_TEXT_(x)

/* ---- checks -------------------------------------------------------------- */
#if PORT_RC_UART != 1 && PORT_RC_UART != 2
#error "ports.h: PORT_RC_UART must be 1 or 2 (UART0 is the USB console)"
#endif
#if PORT_GPS_UART != PORT_NONE && PORT_GPS_UART != 1 && PORT_GPS_UART != 2
#error "ports.h: PORT_GPS_UART must be 1, 2 or PORT_NONE"
#endif
#if PORT_ESP_UART != PORT_NONE && PORT_ESP_UART != 1 && PORT_ESP_UART != 2
#error "ports.h: PORT_ESP_UART must be 1, 2 or PORT_NONE"
#endif
#if PORT_GPS_UART == PORT_RC_UART
#error "ports.h: the GPS and the RC receiver are on the same UART"
#endif
#if PORT_ESP_UART == PORT_RC_UART
#error "ports.h: the ESP32 and the RC receiver are on the same UART"
#endif
#if PORT_ESP_UART != PORT_NONE && PORT_ESP_UART == PORT_GPS_UART
#error "ports.h: the ESP32 and the GPS are on the same UART"
#endif
#if PORT_ESP_UART != PORT_NONE && PORT_ESP_I2C != PORT_NONE
#error "ports.h: give the ESP32 a UART or an I2C bus, not both"
#endif
#if PORT_ESP_I2C != PORT_NONE && PORT_ESP_I2C != 0 && PORT_ESP_I2C != 1
#error "ports.h: PORT_ESP_I2C must be 0, 1 or PORT_NONE"
#endif
#if PORT_COMPASS_I2C != 0 && PORT_COMPASS_I2C != 1
#error "ports.h: PORT_COMPASS_I2C must be 0 or 1"
#endif
#if PORT_IMU_I2C != 0 && PORT_IMU_I2C != 1
#error "ports.h: PORT_IMU_I2C must be 0 or 1"
#endif
#if PORT_ESP_I2C == PORT_COMPASS_I2C || PORT_ESP_I2C == PORT_IMU_I2C
#error "ports.h: the ESP32 needs an I2C bus of its own (its transfers run in the background)"
#endif
#if PORT_IMU_SPI < 0 || PORT_IMU_SPI > 2 || PORT_BARO_SPI < 0 || PORT_BARO_SPI > 2
#error "ports.h: PORT_IMU_SPI and PORT_BARO_SPI must be 0, 1 or 2 (SPI3 is the boot flash)"
#endif
#if PORT_IMU_SPI == PORT_BARO_SPI
#error "ports.h: the IMU and the barometer are on the same SPI bus"
#endif
