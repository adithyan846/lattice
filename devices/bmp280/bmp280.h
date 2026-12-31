#ifndef LATTICE_BMP280_H
#define LATTICE_BMP280_H

#include <stdint.h>
#include <stdbool.h>

#include "hal_spi.h"

/* ============================================================================
 * BMP280 REGISTER MAP
 *
 * Taken from the bmp280 driver rewrite on main (0d926c2); the implementation
 * below it is the feature-branch driver, which is the one that has run on
 * hardware.
 * ========================================================================== */

#define BMP280_CHIP_ID              0x58
#define BMP280_CHIP_ID_SAMPLE1      0x56    /* pre-production BMP280   */
#define BMP280_CHIP_ID_SAMPLE2      0x57
#define BME280_CHIP_ID              0x60    /* same P/T map, + humidity */

#define BMP280_REG_ID               0xD0
#define BMP280_REG_RESET            0xE0
#define BMP280_RESET_VALUE          0xB6
#define BMP280_REG_STATUS           0xF3
#define BMP280_REG_CTRL_MEAS        0xF4
#define BMP280_REG_CONFIG           0xF5
#define BMP280_REG_CALIB            0x88
#define BMP280_REG_PRESS_MSB        0xF7
#define BMP280_REG_TEMP_MSB         0xFA

#define BMP280_CALIB_LEN            24U

#define BMP280_STATUS_MEASURING     (1U << 3)

#define BMP280_SPI_READ             0x80
#define BMP280_SPI_WRITE_MASK       0x7F

/* ============================================================================
 * OVERSAMPLING (osrs_t / osrs_p fields)
 * ========================================================================== */

#define BMP280_OSRS_NONE            0x00
#define BMP280_OSRS_1X              0x01
#define BMP280_OSRS_2X              0x02
#define BMP280_OSRS_4X              0x03
#define BMP280_OSRS_8X              0x04
#define BMP280_OSRS_16X             0x05

/* ============================================================================
 * IIR FILTER (config register)
 * ========================================================================== */

#define BMP280_FILTER_OFF           0x00
#define BMP280_FILTER_2             0x01
#define BMP280_FILTER_4             0x02
#define BMP280_FILTER_8             0x03
#define BMP280_FILTER_16            0x04

/* ============================================================================
 * POWER MODES (ctrl_meas register)
 * ========================================================================== */

#define BMP280_MODE_SLEEP           0x00
#define BMP280_MODE_FORCED          0x01
#define BMP280_MODE_NORMAL          0x03

/* ============================================================================
 * STANDBY TIME (config register, t_sb field)
 * ========================================================================== */

#define BMP280_STANDBY_0_5          0x00
#define BMP280_STANDBY_62_5         0x01
#define BMP280_STANDBY_125          0x02
#define BMP280_STANDBY_250          0x03
#define BMP280_STANDBY_500          0x04
#define BMP280_STANDBY_1000         0x05
#define BMP280_STANDBY_2000         0x06
#define BMP280_STANDBY_4000         0x07

/* ============================================================================
 * TIMING
 *
 * These are the values the feature driver was tuned with. A forced
 * conversion at temp x2 / pressure x16 takes ~43 ms, so the poll timeout must
 * stay above that; do not replace them with shorter values without a scope.
 * ========================================================================== */

#define BMP280_RESET_DELAY_MS       10
#define BMP280_MEASURE_DELAY_MS     50
#define BMP280_POLL_TIMEOUT_MS      100
#define BMP280_POLL_PERIOD_MS       1

/* Minimum spacing between continuous-mode samples: one forced conversion
 * (temp x2 / pressure x16) takes ~43 ms, so wait slightly longer. */
#define BMP280_CONVERSION_MS        45U

/* ============================================================================
 * DEFAULT CONFIGURATION
 * ========================================================================== */

#define BMP280_OSRS_T_DEFAULT       BMP280_OSRS_2X
#define BMP280_OSRS_P_DEFAULT       BMP280_OSRS_16X
#define BMP280_FILTER_DEFAULT       BMP280_FILTER_16
#define BMP280_MODE_DEFAULT         BMP280_MODE_FORCED

/* ============================================================================
 * ERROR CODES
 *
 * All BMP280 functions return 0 on success or one of these negative codes.
 * HAL SPI errors are reported as BMP280_ERR_BUS.
 * ========================================================================== */

#define BMP280_OK                0
#define BMP280_NO_DATA           1    /* bmp280_poll(): no new sample yet     */
#define BMP280_ERR_NOT_READY    -1   /* update/poll before a good init       */
#define BMP280_ERR_BUS          -2   /* SPI transaction failed / timed out   */
#define BMP280_ERR_CHIP_ID      -3   /* 0xD0 not 0x56/0x57/0x58 (BMP) or 0x60 (BME) */
#define BMP280_ERR_CALIB        -4   /* calibration block all 0x00 / 0xFF    */
#define BMP280_ERR_TIMEOUT      -5   /* measurement never finished           */
#define BMP280_ERR_DATA         -6   /* ADC values look like a dead bus      */
#define BMP280_ERR_COMPENSATE   -7   /* compensation divide-by-zero          */

/*
 * The SPI bus must already be configured (mode 0 or 3, MSB first, <= 10 MHz)
 * by the platform layer before calling bmp280_init().
 */
int bmp280_init(hal_spi_bus_t bus);

/* Blocking forced conversion, for pre-flight / standalone tools. */
int bmp280_update(void);

/* Non-blocking continuous sampling in normal mode.  start puts the part in
 * normal mode; poll never waits: it returns 0 and publishes a sample when the
 * conversion interval has elapsed, BMP280_NO_DATA while waiting, or a negative
 * error on a bus/data failure. */
int bmp280_start_continuous(void);
int bmp280_poll(void);

/* Last chip ID byte read during bmp280_init(), for diagnostics. */
uint8_t bmp280_last_chip_id(void);

/* True when the part found is a BME280 (used here for pressure/temp only). */
bool bmp280_is_bme280(void);

#endif
