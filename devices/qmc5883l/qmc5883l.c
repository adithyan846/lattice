#include "qmc5883l.h"
#include "compass.h"
#include "hal_timer.h"
#include <stddef.h>

/*
 * QMC5883L register map:
 *   0x00..0x05  X/Y/Z data, little-endian (LSB then MSB)
 *   0x06        status: bit0 DRDY, bit1 OVL, bit2 DOR
 *   0x09        control 1: OSR[7:6] RNG[5:4] ODR[3:2] MODE[1:0]
 *   0x0A        control 2: bit7 SOFT_RST, bit6 ROL_PNT
 *   0x0B        SET/RESET period (recommended 0x01)
 *   0x0D        chip ID (not a reliable WHO_AM_I; present on some clones)
 *
 * Data is published in the chip's own axes; interfaces/compass maps it to
 * the FRD body frame.  1 Gauss = 1000 mG, sensitivity = 3000 LSB/G = 3 LSB/mG.
 */

#define QMC_REG_DATA_X_LSB      0x00U
#define QMC_REG_STATUS          0x06U
#define QMC_REG_CTRL1           0x09U
#define QMC_REG_CTRL2           0x0AU
#define QMC_REG_SET_RESET       0x0BU

#define QMC_CTRL2_SOFT_RESET    0x80U
#define QMC_CTRL2_ROLLOVER      0x40U
/* 512x OSR, +/-8 G, 200 Hz, continuous mode */
#define QMC_CTRL1_CONTINUOUS    0x1DU

#define QMC_STATUS_DRDY         0x01U
#define QMC_STATUS_OVL          0x02U

#define QMC_LSB_PER_GAUSS       3000

static struct
{
    hal_i2c_bus_t bus;
    bool ready;
    bool who_am_i_ok;
    uint8_t chip_id;
} qmc;

static int qmc_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { reg, value };
    return hal_i2c_write(qmc.bus, QMC5883L_I2C_ADDR, tx, sizeof(tx));
}

static int qmc_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    return hal_i2c_write_read(qmc.bus, QMC5883L_I2C_ADDR, &reg, 1, buf, len);
}

/* Convert a raw count to milli-Gauss (round to nearest). */
static int32_t lsb_to_mg(int16_t raw)
{
    int32_t scaled = (int32_t)raw * 1000;
    if (scaled >= 0)
        return (scaled + QMC_LSB_PER_GAUSS / 2) / QMC_LSB_PER_GAUSS;
    return -((-scaled + QMC_LSB_PER_GAUSS / 2) / QMC_LSB_PER_GAUSS);
}

int qmc5883l_init(hal_i2c_bus_t bus)
{
    qmc.bus = bus;
    qmc.ready = false;
    qmc.who_am_i_ok = false;
    qmc.chip_id = 0;

    /* Address-only probe: 0 = ACK. */
    if (hal_i2c_write(bus, QMC5883L_I2C_ADDR, NULL, 0) != 0)
        return QMC5883L_ERR_NOT_FOUND;

    /* Best-effort chip ID read for diagnostics (some parts return 0x00). */
    uint8_t id = 0;
    if (qmc_read_regs(0x0DU, &id, 1) == 0)
    {
        qmc.chip_id = id;
        qmc.who_am_i_ok = true;
    }

    if (qmc_write_reg(QMC_REG_CTRL2, QMC_CTRL2_SOFT_RESET) != 0)
        return QMC5883L_ERR_BUS;
    hal_timer_delay_ms(10);

    if (qmc_write_reg(QMC_REG_SET_RESET, 0x01U) != 0)
        return QMC5883L_ERR_BUS;

    if (qmc_write_reg(QMC_REG_CTRL1, QMC_CTRL1_CONTINUOUS) != 0)
        return QMC5883L_ERR_BUS;

    if (qmc_write_reg(QMC_REG_CTRL2, QMC_CTRL2_ROLLOVER) != 0)
        return QMC5883L_ERR_BUS;

    hal_timer_delay_ms(10);
    qmc.ready = true;
    return QMC5883L_OK;
}

int qmc5883l_update(void)
{
    if (!qmc.ready)
        return QMC5883L_ERR_NOT_READY;

    /* Read data (6 bytes) and status (1 byte) in one burst. */
    uint8_t buf[7];
    if (qmc_read_regs(QMC_REG_DATA_X_LSB, buf, sizeof(buf)) != 0)
        return QMC5883L_ERR_BUS;

    uint8_t status = buf[6];
    if ((status & QMC_STATUS_DRDY) == 0U)
        return 1;                       /* no new sample yet */
    if ((status & QMC_STATUS_OVL) != 0U)
        return 1;                       /* clipped sample: skip it */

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

bool qmc5883l_ready(void)
{
    return qmc.ready;
}

uint8_t qmc5883l_chip_id(void)
{
    return qmc.chip_id;
}
