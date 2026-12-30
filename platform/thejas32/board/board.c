#include "board.h"
#include "hal_gpio.h"
#include "hal_i2c.h"
#include "hal_spi.h"

#include "FreeRTOS.h"
#include "task.h"

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;
    (void)pcTaskName;
    for (;;) {
    }
}

/*
 * Both sensors run SPI mode 3, MSB first, 8-bit, hardware CS0 held with
 * CSAAT, at 100 MHz / 32 = 3.125 MHz (BMP280 and LSM6DSO limit is 10 MHz).
 */
static const hal_spi_config_t board_sensor_spi_cfg = {
    .mode = HAL_SPI_MODE_3,
    .bit_order = HAL_SPI_BIT_ORDER_MSB,
    .cs_mode = HAL_SPI_CS_MODE_CSAAT,
    .hw_cs = HAL_SPI_CS_HW_0,
    .freq_hz = 0,
    .baud_div = HAL_SPI_BAUD_DIV_32,
    .word_size = 8,
};

/* The sensor I2C buses run at 100 kHz (standard mode). */
static const uint32_t board_i2c_freq_hz = 100000;

int board_init(void) {
    int ret;

    ret = hal_gpio_init();
    if (ret) return ret;

    ret = hal_i2c_init(BOARD_I2C_IMU_BUS, board_i2c_freq_hz);
    if (ret) return ret;

    if (BOARD_I2C_COMPASS_BUS != BOARD_I2C_IMU_BUS) {
        ret = hal_i2c_init(BOARD_I2C_COMPASS_BUS, board_i2c_freq_hz);
        if (ret) return ret;
    }

    ret = hal_spi_init(BOARD_SPI_IMU_BUS, &board_sensor_spi_cfg);
    if (ret) return ret;

    return hal_spi_init(BOARD_SPI_BARO_BUS, &board_sensor_spi_cfg);
}
