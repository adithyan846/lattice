#include "hmc5883l.h"
#include "compass.h"
#include "hal_timer.h"
#include <stddef.h>

/*
 * HMC5883L register map:
 *   0x00 config A: samples[6:5], rate[4:2], mode[1:0]
 *   0x01 config B: gain[7:5]
 *   0x02 mode: continuous = 0x00
 *   0x03..0x08 data, big-endian pairs in X, Z, Y order!
 *   0x09 status
 *   0x0A..0x0C identification: 'H' '4' '3'
 *
 * Data is published in the chip's own axes; interfaces/compass maps it to
 * the FRD body frame.  Gain 1 = 1090 LSB/Gauss.
 */

#define HMC_REG_CONFIG_A        0x00U
#define HMC_REG_CONFIG_B        0x01U
#define HMC_REG_MODE            0x02U
#define HMC_REG_DATA_X_MSB      0x03U
#define HMC_REG_ID_A            0x0AU

/* 8 samples averaged, 15 Hz, normal measurement */
#define HMC_CONFIG_A_VALUE      0x70U
/* gain 1: +/-1.3 Ga, 1090 LSB/Gauss */
#define HMC_CONFIG_B_VALUE      0x20U
#define HMC_MODE_CONTINUOUS     0x00U

#define HMC_ID_A                0x48U   /* 'H' */
#define HMC_ID_B                0x34U   /* '4' */
#define HMC_ID_C                0x33U   /* '3' */

#define HMC_LSB_PER_GAUSS       1090

static struct
{
    hal_i2c_bus_t bus;
    bool ready;
    uint8_t id[3];
} hmc;

static int hmc_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { reg, value };
    return hal_i2c_write(hmc.bus, HMC5883L_I2C_ADDR, tx, sizeof(tx));
}

static int hmc_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    return hal_i2c_write_read(hmc.bus, HMC5883L_I2C_ADDR, &reg, 1, buf, len);
}

static int16_t be16s(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static int32_t lsb_to_mg(int16_t raw)
{
    int32_t scaled = (int32_t)raw * 1000;
    if (scaled >= 0)
        return (scaled + HMC_LSB_PER_GAUSS / 2) / HMC_LSB_PER_GAUSS;
    return -((-scaled + HMC_LSB_PER_GAUSS / 2) / HMC_LSB_PER_GAUSS);
}

int hmc5883l_init(hal_i2c_bus_t bus)
{
    hmc.bus = bus;
    hmc.ready = false;
    hmc.id[0] = hmc.id[1] = hmc.id[2] = 0;

    if (hal_i2c_write(bus, HMC5883L_I2C_ADDR, NULL, 0) != 0)
        return HMC5883L_ERR_NOT_FOUND;

    if (hmc_read_regs(HMC_REG_ID_A, hmc.id, 3) != 0)
        return HMC5883L_ERR_BUS;

    if (hmc.id[0] != HMC_ID_A || hmc.id[1] != HMC_ID_B || hmc.id[2] != HMC_ID_C)
        return HMC5883L_ERR_ID;

    if (hmc_write_reg(HMC_REG_CONFIG_A, HMC_CONFIG_A_VALUE) != 0)
        return HMC5883L_ERR_BUS;
    if (hmc_write_reg(HMC_REG_CONFIG_B, HMC_CONFIG_B_VALUE) != 0)
        return HMC5883L_ERR_BUS;
    if (hmc_write_reg(HMC_REG_MODE, HMC_MODE_CONTINUOUS) != 0)
        return HMC5883L_ERR_BUS;

    hal_timer_delay_ms(10);
    hmc.ready = true;
    return HMC5883L_OK;
}

int hmc5883l_update(void)
{
    if (!hmc.ready)
        return HMC5883L_ERR_NOT_READY;

    uint8_t buf[6];
    if (hmc_read_regs(HMC_REG_DATA_X_MSB, buf, sizeof(buf)) != 0)
        return HMC5883L_ERR_BUS;

    /* Burst order is X, Z, Y. */
    int16_t raw_x = be16s(&buf[0]);
    int16_t raw_z = be16s(&buf[2]);
    int16_t raw_y = be16s(&buf[4]);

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

uint8_t hmc5883l_last_id(void)
{
    return hmc.id[0];
}
