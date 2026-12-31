#include "ist8310.h"
#include "compass.h"
#include "hal_errno.h"
#include "hal_timer.h"
#include <stddef.h>

/*
 * IST8310 register map:
 *   0x00        WHO_AM_I = 0x10 (writable, can be corrupted by bus noise)
 *   0x03..0x08  X/Y/Z data, little-endian pairs
 *   0x0A        CNTL1: 0x01 = start single measurement
 *   0x0B        CNTL2: 0x01 = soft reset
 *   0x41        AVGCNTL: averaging (X/Z in bits 2:0, Y in bits 5:3)
 *   0x42        PDCNTL: pulse duration, 0xC0 = normal
 *
 * The chip does not run continuously: after each data read, CNTL1 is written
 * again to start the next conversion (same scheme as the ArduPilot driver).
 * Data is published in the chip's own axes; interfaces/compass maps it to
 * the FRD body frame.
 *
 * Address: datasheet default 0x0E, but this GPS module answers at 0x0C.
 * Both addresses are supported; the interface tries 0x0C first.
 */

#define IST_REG_WHO_AM_I        0x00U
#define IST_REG_DATA_X_L        0x03U
#define IST_REG_CNTL1           0x0AU
#define IST_REG_CNTL2           0x0BU
#define IST_REG_AVGCNTL         0x41U
#define IST_REG_PDCNTL          0x42U

#define IST_WHO_AM_I_VALUE      0x10U

#define IST_CNTL1_SINGLE        0x01U
#define IST_CNTL2_SOFT_RESET    0x01U

/* 16x averaging on X, Z and Y */
#define IST_AVGCNTL_16          0x24U
#define IST_PDCNTL_NORMAL       0xC0U

/* 0.3 uT/LSB = 3 mG/LSB */
#define IST_MG_PER_LSB          3

static struct
{
    hal_i2c_bus_t bus;
    uint8_t addr;
    bool ready;
    uint8_t who_am_i;

    /* background read; the buffers must live until a transfer ends */
    enum { BG_IDLE, BG_POINTER, BG_DATA, BG_CONVERT } bg;
    bool    old_data;           /* the last read failed: no conversion since */
    bool    fresh;
    uint8_t tx[2];
    uint8_t rx[6];
} ist;

static int ist_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { reg, value };
    return hal_i2c_write(ist.bus, ist.addr, tx, sizeof(tx));
}

static int ist_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    return hal_i2c_write_read(ist.bus, ist.addr, &reg, 1, buf, len);
}

static int ist_start_conversion(void)
{
    return ist_write_reg(IST_REG_CNTL1, IST_CNTL1_SINGLE);
}

int ist8310_init(hal_i2c_bus_t bus, uint8_t addr_7bit)
{
    ist.bus = bus;
    ist.addr = addr_7bit;
    ist.ready = false;
    ist.who_am_i = 0;
    ist.bg = BG_IDLE;
    ist.old_data = false;

    /* Address-only probe: 0 = ACK. */
    if (hal_i2c_write(bus, addr_7bit, NULL, 0) != 0)
        return IST8310_ERR_NOT_FOUND;

    /* Check WHO_AM_I before resetting: another magnetometer (AK8963) also
     * lives at 0x0C on some boards and must not be reset by mistake. */
    if (ist_read_regs(IST_REG_WHO_AM_I, &ist.who_am_i, 1) != 0)
        return IST8310_ERR_BUS;

    if (ist.who_am_i != IST_WHO_AM_I_VALUE)
        return IST8310_ERR_ID;

    /* The WHO_AM_I register is writable and can be corrupt across power
     * cycles, so reset the part and verify it again. */
    if (ist_write_reg(IST_REG_CNTL2, IST_CNTL2_SOFT_RESET) != 0)
        return IST8310_ERR_BUS;
    hal_timer_delay_ms(10);

    if (ist_read_regs(IST_REG_WHO_AM_I, &ist.who_am_i, 1) != 0)
        return IST8310_ERR_BUS;

    if (ist.who_am_i != IST_WHO_AM_I_VALUE)
        return IST8310_ERR_ID;

    if (ist_write_reg(IST_REG_AVGCNTL, IST_AVGCNTL_16) != 0)
        return IST8310_ERR_BUS;
    if (ist_write_reg(IST_REG_PDCNTL, IST_PDCNTL_NORMAL) != 0)
        return IST8310_ERR_BUS;

    /* First conversion.  The orchestrator reads it on the next update. */
    if (ist_start_conversion() != 0)
        return IST8310_ERR_BUS;
    hal_timer_delay_ms(10);

    ist.ready = true;
    return IST8310_OK;
}

static void publish(const uint8_t buf[6]);

int ist8310_update(void)
{
    if (!ist.ready)
        return IST8310_ERR_NOT_READY;

    uint8_t buf[6];
    if (ist_read_regs(IST_REG_DATA_X_L, buf, sizeof(buf)) != 0)
        return IST8310_ERR_BUS;

    /* Start the next conversion immediately after reading the result. */
    if (ist_start_conversion() != 0)
        return IST8310_ERR_BUS;

    publish(buf);
    return 0;
}

static int bg_failed(void)
{
    ist.bg = BG_IDLE;
    ist.old_data = true;
    return IST8310_ERR_BUS;
}

int ist8310_bg_start(void)
{
    if (!ist.ready || ist.bg != BG_IDLE)
        return IST8310_ERR_NOT_READY;

    ist.tx[0] = IST_REG_DATA_X_L;
    if (hal_i2c_xfer_start(ist.bus, ist.addr, ist.tx, NULL, 1) != 0)
        return bg_failed();
    ist.bg = BG_POINTER;
    return 0;
}

int ist8310_bg_poll(void)
{
    if (ist.bg == BG_IDLE)
        return IST8310_ERR_NOT_READY;

    int ret = hal_i2c_xfer_result(ist.bus);
    if (ret == -EAGAIN)
        return IST8310_BUSY;
    if (ret != 0)
        return bg_failed();

    switch (ist.bg)
    {
    case BG_POINTER:
        if (hal_i2c_xfer_start(ist.bus, ist.addr, NULL, ist.rx, sizeof(ist.rx)) != 0)
            return bg_failed();
        ist.bg = BG_DATA;
        return IST8310_BUSY;

    case BG_DATA:
        ist.tx[0] = IST_REG_CNTL1;
        ist.tx[1] = IST_CNTL1_SINGLE;
        if (hal_i2c_xfer_start(ist.bus, ist.addr, ist.tx, NULL, 2) != 0)
            return bg_failed();
        ist.bg = BG_CONVERT;
        /* Stamped here, where the next conversion starts, so that a sample is
         * always one period old (heading.h relies on it). */
        ist.fresh = !ist.old_data;
        if (ist.fresh)
            publish(ist.rx);
        return IST8310_BUSY;

    default:
        ist.bg = BG_IDLE;
        ist.old_data = false;
        return ist.fresh ? 0 : 1;
    }
}

static void publish(const uint8_t buf[6])
{
    int16_t raw_x = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
    int16_t raw_y = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
    int16_t raw_z = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));

    compass_data_t d;
    d.mag_raw[0] = raw_x;
    d.mag_raw[1] = raw_y;
    d.mag_raw[2] = raw_z;
    d.mag_mg[0] = (int32_t)raw_x * IST_MG_PER_LSB;
    d.mag_mg[1] = (int32_t)raw_y * IST_MG_PER_LSB;
    d.mag_mg[2] = (int32_t)raw_z * IST_MG_PER_LSB;
    d.heading_cdeg = 0;
    d.timestamp_ms = (uint32_t)hal_time_ms();
    d.valid = true;

    compass_publish(&d);
}

uint8_t ist8310_last_id(void)
{
    return ist.who_am_i;
}

uint8_t ist8310_address(void)
{
    return ist.addr;
}
