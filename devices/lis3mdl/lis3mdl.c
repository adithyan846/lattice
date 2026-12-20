#include "lis3mdl.h"
#include "compass.h"
#include "hal_timer.h"
#include <stddef.h>

/*
 * LIS3MDL register map:
 *   0x20 CTRL_REG1: TEMP_EN, OM[1:0], DO[2:0], FAST_ODR, ST
 *   0x21 CTRL_REG2: FS[1:0] (00 = +/-4 gauss)
 *   0x22 CTRL_REG3: MD[1:0] (00 = continuous conversion)
 *   0x23 CTRL_REG4: OMZ[1:0] Z-axis performance
 *   0x28..0x2D data, little-endian pairs X, Y, Z
 *   0x4F WHO_AM_I = 0x3D
 *
 * Data is published in the chip's own axes; interfaces/compass maps it to
 * the FRD body frame.  +/-4 gauss = 6842 LSB/Gauss.
 */

#define LIS_REG_CTRL1           0x20U
#define LIS_REG_CTRL2           0x21U
#define LIS_REG_CTRL3           0x22U
#define LIS_REG_CTRL4           0x23U
#define LIS_REG_DATA_X_L        0x28U
#define LIS_REG_WHO_AM_I        0x4FU

/* OM = ultra-high performance (11), DO = 80 Hz (111), FAST_ODR = 0 */
#define LIS_CTRL1_VALUE         0x7CU
/* FS = +/-4 gauss (00) */
#define LIS_CTRL2_VALUE         0x00U
/* MD = continuous (00) */
#define LIS_CTRL3_VALUE         0x00U
/* OMZ = ultra-high performance (11) */
#define LIS_CTRL4_VALUE         0x0CU

#define LIS_WHO_AM_I_VALUE      0x3DU
#define LIS_LSB_PER_GAUSS       6842

static struct
{
    hal_i2c_bus_t bus;
    uint8_t addr;
    bool ready;
    uint8_t who_am_i;
} lis;

static int lis_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { reg, value };
    return hal_i2c_write(lis.bus, lis.addr, tx, sizeof(tx));
}

static int lis_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    return hal_i2c_write_read(lis.bus, lis.addr, &reg, 1, buf, len);
}

static int32_t lsb_to_mg(int16_t raw)
{
    int32_t scaled = (int32_t)raw * 1000;
    if (scaled >= 0)
        return (scaled + LIS_LSB_PER_GAUSS / 2) / LIS_LSB_PER_GAUSS;
    return -((-scaled + LIS_LSB_PER_GAUSS / 2) / LIS_LSB_PER_GAUSS);
}

int lis3mdl_init(hal_i2c_bus_t bus, uint8_t addr_7bit)
{
    lis.bus = bus;
    lis.addr = addr_7bit;
    lis.ready = false;
    lis.who_am_i = 0;

    if (hal_i2c_write(bus, addr_7bit, NULL, 0) != 0)
        return LIS3MDL_ERR_NOT_FOUND;

    if (lis_read_regs(LIS_REG_WHO_AM_I, &lis.who_am_i, 1) != 0)
        return LIS3MDL_ERR_BUS;

    if (lis.who_am_i != LIS_WHO_AM_I_VALUE)
        return LIS3MDL_ERR_ID;

    if (lis_write_reg(LIS_REG_CTRL1, LIS_CTRL1_VALUE) != 0)
        return LIS3MDL_ERR_BUS;
    if (lis_write_reg(LIS_REG_CTRL2, LIS_CTRL2_VALUE) != 0)
        return LIS3MDL_ERR_BUS;
    if (lis_write_reg(LIS_REG_CTRL3, LIS_CTRL3_VALUE) != 0)
        return LIS3MDL_ERR_BUS;
    if (lis_write_reg(LIS_REG_CTRL4, LIS_CTRL4_VALUE) != 0)
        return LIS3MDL_ERR_BUS;

    hal_timer_delay_ms(10);
    lis.ready = true;
    return LIS3MDL_OK;
}

int lis3mdl_update(void)
{
    if (!lis.ready)
        return LIS3MDL_ERR_NOT_READY;

    uint8_t buf[6];
    if (lis_read_regs(LIS_REG_DATA_X_L, buf, sizeof(buf)) != 0)
        return LIS3MDL_ERR_BUS;

    int16_t raw_x = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
    int16_t raw_y = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
    int16_t raw_z = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));

    compass_data_t d;
    d.mag_raw[0] = raw_x;
    d.mag_raw[1] = raw_y;
    d.mag_raw[2] = raw_z;
    d.mag_mg[0] = lsb_to_mg(raw_x);
    d.mag_mg[1] = lsb_to_mg(raw_y);
    d.mag_mg[2] = lsb_to_mg(raw_z);
    d.heading_cdeg = 0;
    d.timestamp_ms = (uint32_t)hal_time_ms();
    d.valid = true;

    compass_publish(&d);
    return 0;
}

uint8_t lis3mdl_last_id(void)
{
    return lis.who_am_i;
}

uint8_t lis3mdl_address(void)
{
    return lis.addr;
}
