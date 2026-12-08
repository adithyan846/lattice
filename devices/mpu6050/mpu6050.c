/***********************************************************************************
 * FILE ID         : mpu6050.c
 * VERSION         : 1.0.0
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : MPU6050 accelerometer / gyroscope I2C device driver
 *
 * Responsibilities:
 *   - MPU6050 identification, reset and configuration
 *   - I2C register communication through HAL
 *   - Single 14-byte burst read of accel, temperature and gyro
 *   - Robust accelerometer/gyroscope calibration
 *   - Conversion to milli-dps and milli-g (integer only)
 *   - Publishing measurements through the IMU interface
 *
 * Ported from tests/mpu6050usinghal.c (v8), which is the sequence verified on
 * hardware.  The calibration and temperature handling are unchanged; the
 * application-level scanning, printf output and infinite stream loop are gone.
 *
 * NOTE:
 *   I2C peripheral configuration must be performed by the platform layer
 *   before calling mpu6050_init().
 ***********************************************************************************/

#include "mpu6050.h"
#include "imu.h"

#include "hal_i2c.h"
#include "hal_timer.h"

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ============================================================================
 * MPU6050 REGISTER DEFINITIONS
 * ========================================================================== */

#define MPU6050_REG_SMPLRT_DIV      0x19U
#define MPU6050_REG_CONFIG          0x1AU
#define MPU6050_REG_GYRO_CONFIG     0x1BU
#define MPU6050_REG_ACCEL_CONFIG    0x1CU
#define MPU6050_REG_ACCEL_XOUT_H    0x3BU
#define MPU6050_REG_PWR_MGMT_1      0x6BU
#define MPU6050_REG_WHO_AM_I        0x75U

#define MPU6050_WHO_AM_I_VALUE      0x68U

/* PWR_MGMT_1: device reset, then wake with the X-gyro PLL as clock source. */
#define MPU6050_PWR_MGMT_1_RESET    0x80U
#define MPU6050_PWR_MGMT_1_WAKE     0x01U

/* Configuration copied from the working bring-up. */
#define MPU6050_SMPLRT_DIV_VALUE    0x07U   /* 1 kHz / (1 + 7) = 125 Hz */
#define MPU6050_CONFIG_VALUE        0x03U   /* DLPF ~44 Hz              */
#define MPU6050_GYRO_CONFIG_VALUE   0x00U   /* +/-250 dps               */
#define MPU6050_ACCEL_CONFIG_VALUE  0x00U   /* +/-2 g                   */

/* ============================================================================
 * TIMING CONFIGURATION
 * ========================================================================== */

#define MPU6050_RESET_DELAY_MS      100
#define MPU6050_WAKE_DELAY_MS       10
#define MPU6050_SETTLE_DELAY_MS     50

/* ============================================================================
 * SENSOR CONFIGURATION
 *
 * Sensitivities for the ranges selected above.  Integer maths only: soft-float
 * on this toolchain returns wrong, non-repeatable results.
 * ========================================================================== */

#define MPU6050_ACCEL_LSB_PER_G     16384   /* +/-2 g   */
#define MPU6050_GYRO_LSB_PER_DPS    131     /* +/-250 dps */
#define MPU6050_ACCEL_1G            16384

/* Accel, temperature and gyro: 14 bytes starting at ACCEL_XOUT_H. */
#define MPU6050_DATA_BURST_LEN      14U

/* ============================================================================
 * CALIBRATION CONFIGURATION
 * ========================================================================== */

#define MPU6050_CAL_SAMPLES         400     /* ~4 s at 10 ms spacing */
#define MPU6050_CAL_SPACING_MS      10
#define MPU6050_CAL_GYRO_TOL        400     /* raw LSB from median (~3 dps)   */
#define MPU6050_CAL_ACCEL_TOL       2000    /* raw LSB from median (~120 mg)  */
#define MPU6050_CAL_MIN_GOOD_PCT    60      /* required % of inlier samples   */
#define MPU6050_CAL_ATTEMPTS        3
#define MPU6050_CAL_MAX_READ_ERRORS 50

/* ============================================================================
 * DEVICE DATA STRUCTURES
 * ========================================================================== */

typedef struct
{
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t t;
    int16_t gx;
    int16_t gy;
    int16_t gz;
} mpu6050_raw_t;

/*
 * Internal MPU6050 device state.
 *
 * This structure is private to the device driver.
 * Higher-level software must not depend on it.
 */

typedef struct
{
    hal_i2c_bus_t bus;
    uint8_t addr_7bit;
    uint8_t who_am_i;
    bool genuine;
    bool ready;

    mpu6050_offsets_t offsets;
    int32_t last_temp_centi_c;
} mpu6050_dev_t;

/* ============================================================================
 * INTERNAL DEVICE STATE
 * ========================================================================== */

static mpu6050_dev_t mpu6050_device;

/* Calibration working buffers (static to keep them off the stack). */
static int16_t mpu6050_cal_buf[6][MPU6050_CAL_SAMPLES];   /* ax ay az gx gy gz */
static int16_t mpu6050_sort_tmp[MPU6050_CAL_SAMPLES];

/* ============================================================================
 * BASIC HELPERS
 * ========================================================================== */

static void delay_ms(uint32_t ms)
{
    hal_timer_delay_ms(ms);
}

static int iabs(int x)
{
    return x < 0 ? -x : x;
}

/* Big-endian pair from the MPU6050 output registers. */
static int16_t be16s(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/* ============================================================================
 * I2C REGISTER OPERATIONS
 * ========================================================================== */

static int mpu6050_write_reg(mpu6050_dev_t *dev, uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { reg, value };

    if (hal_i2c_write(dev->bus, dev->addr_7bit, tx, sizeof(tx)) != 0)
        return MPU6050_ERR_BUS;

    return MPU6050_OK;
}

static int mpu6050_read_regs(mpu6050_dev_t *dev, uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (hal_i2c_write_read(dev->bus, dev->addr_7bit, &reg, 1, buf, len) != 0)
        return MPU6050_ERR_BUS;

    return MPU6050_OK;
}

static int mpu6050_write_verify(mpu6050_dev_t *dev, uint8_t reg, uint8_t value)
{
    uint8_t readback = 0;

    int ret = mpu6050_write_reg(dev, reg, value);
    if (ret != MPU6050_OK)
        return ret;

    ret = mpu6050_read_regs(dev, reg, &readback, 1);
    if (ret != MPU6050_OK)
        return ret;

    return (readback == value) ? MPU6050_OK : MPU6050_ERR_BUS;
}

/* ============================================================================
 * RAW SENSOR DATA ACQUISITION
 * ========================================================================== */

static int mpu6050_read_raw(mpu6050_dev_t *dev, mpu6050_raw_t *sample)
{
    uint8_t raw[MPU6050_DATA_BURST_LEN];

    int ret = mpu6050_read_regs(dev, MPU6050_REG_ACCEL_XOUT_H, raw, sizeof(raw));
    if (ret != MPU6050_OK)
        return ret;

    sample->ax = be16s(&raw[0]);
    sample->ay = be16s(&raw[2]);
    sample->az = be16s(&raw[4]);
    sample->t  = be16s(&raw[6]);
    sample->gx = be16s(&raw[8]);
    sample->gy = be16s(&raw[10]);
    sample->gz = be16s(&raw[12]);

    return MPU6050_OK;
}

/* ============================================================================
 * CALIBRATION
 * ========================================================================== */

/* Median via shell sort on a copy, so the calibration samples stay intact. */
static int16_t median(const int16_t *values, int count)
{
    for (int i = 0; i < count; i++)
        mpu6050_sort_tmp[i] = values[i];

    for (int gap = count / 2; gap > 0; gap /= 2)
    {
        for (int i = gap; i < count; i++)
        {
            int16_t value = mpu6050_sort_tmp[i];
            int j = i;

            while (j >= gap && mpu6050_sort_tmp[j - gap] > value)
            {
                mpu6050_sort_tmp[j] = mpu6050_sort_tmp[j - gap];
                j -= gap;
            }

            mpu6050_sort_tmp[j] = value;
        }
    }

    return mpu6050_sort_tmp[count / 2];
}

/*
 * Robust calibration:
 *   1. collect samples with the board flat
 *   2. median per axis (immune to glitches and short bumps)
 *   3. keep only samples close to the median on all six axes
 *   4. offsets = mean of the kept samples
 *
 * Gravity axis = the accel axis with the largest median; it should read +-1 g.
 * If no attempt produces enough steady samples, fall back to the median gyro
 * bias only (accel uncorrected), exactly like the verified bring-up app.
 */
int mpu6050_calibrate(void)
{
    if (!mpu6050_device.ready)
        return MPU6050_ERR_NOT_READY;

    for (int attempt = 0; attempt < MPU6050_CAL_ATTEMPTS; attempt++)
    {
        mpu6050_raw_t sample;
        int n = 0;
        int errors = 0;

        /* Let the gyro settle and give the operator time to hold still. */
        delay_ms(500);

        while (n < MPU6050_CAL_SAMPLES)
        {
            if (mpu6050_read_raw(&mpu6050_device, &sample) != MPU6050_OK)
            {
                if (++errors > MPU6050_CAL_MAX_READ_ERRORS)
                    return MPU6050_ERR_BUS;

                continue;
            }

            mpu6050_cal_buf[0][n] = sample.ax;
            mpu6050_cal_buf[1][n] = sample.ay;
            mpu6050_cal_buf[2][n] = sample.az;
            mpu6050_cal_buf[3][n] = sample.gx;
            mpu6050_cal_buf[4][n] = sample.gy;
            mpu6050_cal_buf[5][n] = sample.gz;
            n++;

            delay_ms(MPU6050_CAL_SPACING_MS);
        }

        int16_t med[6];
        for (int axis = 0; axis < 6; axis++)
            med[axis] = median(mpu6050_cal_buf[axis], n);

        int32_t sum[6] = { 0 };
        int good = 0;

        for (int i = 0; i < n; i++)
        {
            bool keep = true;

            for (int axis = 0; axis < 6 && keep; axis++)
            {
                int tolerance = (axis < 3) ? MPU6050_CAL_ACCEL_TOL
                                           : MPU6050_CAL_GYRO_TOL;

                if (iabs(mpu6050_cal_buf[axis][i] - med[axis]) > tolerance)
                    keep = false;
            }

            if (!keep)
                continue;

            for (int axis = 0; axis < 6; axis++)
                sum[axis] += mpu6050_cal_buf[axis][i];

            good++;
        }

        if (good * 100 < n * MPU6050_CAL_MIN_GOOD_PCT)
            continue;

        int32_t mean[6];
        for (int axis = 0; axis < 6; axis++)
            mean[axis] = sum[axis] / good;

        int up = 0;
        for (int axis = 1; axis < 3; axis++)
        {
            if (iabs(mean[axis]) > iabs(mean[up]))
                up = axis;
        }

        int32_t ideal[3] = { 0, 0, 0 };
        ideal[up] = (mean[up] >= 0) ? MPU6050_ACCEL_1G : -MPU6050_ACCEL_1G;

        mpu6050_device.offsets.accel[0] = (int16_t)(mean[0] - ideal[0]);
        mpu6050_device.offsets.accel[1] = (int16_t)(mean[1] - ideal[1]);
        mpu6050_device.offsets.accel[2] = (int16_t)(mean[2] - ideal[2]);
        mpu6050_device.offsets.gyro[0]  = (int16_t)mean[3];
        mpu6050_device.offsets.gyro[1]  = (int16_t)mean[4];
        mpu6050_device.offsets.gyro[2]  = (int16_t)mean[5];

        return MPU6050_OK;
    }

    /* Noisy board: keep the gyro bias from the last attempt, accel uncorrected. */
    mpu6050_device.offsets.accel[0] = 0;
    mpu6050_device.offsets.accel[1] = 0;
    mpu6050_device.offsets.accel[2] = 0;
    mpu6050_device.offsets.gyro[0]  = median(mpu6050_cal_buf[3], MPU6050_CAL_SAMPLES);
    mpu6050_device.offsets.gyro[1]  = median(mpu6050_cal_buf[4], MPU6050_CAL_SAMPLES);
    mpu6050_device.offsets.gyro[2]  = median(mpu6050_cal_buf[5], MPU6050_CAL_SAMPLES);

    return MPU6050_OK;
}

/* ============================================================================
 * DEVICE INITIALISATION
 * ========================================================================== */

static int mpu6050_init_device(mpu6050_dev_t *dev, hal_i2c_bus_t bus, uint8_t addr)
{
    int ret;

    dev->bus = bus;
    dev->addr_7bit = addr;
    dev->who_am_i = 0;
    dev->genuine = false;
    dev->ready = false;
    dev->last_temp_centi_c = 0;
    dev->offsets.accel[0] = 0;
    dev->offsets.accel[1] = 0;
    dev->offsets.accel[2] = 0;
    dev->offsets.gyro[0] = 0;
    dev->offsets.gyro[1] = 0;
    dev->offsets.gyro[2] = 0;

    ret = mpu6050_read_regs(dev, MPU6050_REG_WHO_AM_I, &dev->who_am_i, 1);
    if (ret != MPU6050_OK)
        return ret;

    /* 0x68 is a genuine MPU6050.  Anything else that is not a dead/floating
     * read is treated as a clone / MPU6500-family part (different temp
     * formula), exactly like the verified bring-up app. */
    if (dev->who_am_i == 0x00 || dev->who_am_i == 0xFF)
        return MPU6050_ERR_WHO_AM_I;

    dev->genuine = (dev->who_am_i == MPU6050_WHO_AM_I_VALUE);

    ret = mpu6050_write_reg(dev, MPU6050_REG_PWR_MGMT_1, MPU6050_PWR_MGMT_1_RESET);
    if (ret != MPU6050_OK)
        return ret;

    delay_ms(MPU6050_RESET_DELAY_MS);

    ret = mpu6050_write_verify(dev, MPU6050_REG_PWR_MGMT_1, MPU6050_PWR_MGMT_1_WAKE);
    if (ret != MPU6050_OK)
        return ret;

    delay_ms(MPU6050_WAKE_DELAY_MS);

    ret = mpu6050_write_verify(dev, MPU6050_REG_SMPLRT_DIV, MPU6050_SMPLRT_DIV_VALUE);
    if (ret != MPU6050_OK)
        return ret;

    ret = mpu6050_write_verify(dev, MPU6050_REG_CONFIG, MPU6050_CONFIG_VALUE);
    if (ret != MPU6050_OK)
        return ret;

    ret = mpu6050_write_verify(dev, MPU6050_REG_GYRO_CONFIG, MPU6050_GYRO_CONFIG_VALUE);
    if (ret != MPU6050_OK)
        return ret;

    ret = mpu6050_write_verify(dev, MPU6050_REG_ACCEL_CONFIG, MPU6050_ACCEL_CONFIG_VALUE);
    if (ret != MPU6050_OK)
        return ret;

    delay_ms(MPU6050_SETTLE_DELAY_MS);

    dev->ready = true;

    return MPU6050_OK;
}

/* ============================================================================
 * PUBLIC DEVICE API
 * ========================================================================== */

int mpu6050_init(hal_i2c_bus_t bus)
{
    return mpu6050_init_addr(bus, MPU6050_I2C_ADDR_DEFAULT);
}

int mpu6050_init_addr(hal_i2c_bus_t bus, uint8_t addr_7bit)
{
    int ret = mpu6050_init_device(&mpu6050_device, bus, addr_7bit);

    if (ret != MPU6050_OK)
    {
        mpu6050_device.ready = false;
        return ret;
    }

    return MPU6050_OK;
}

int mpu6050_update(void)
{
    mpu6050_raw_t sample;

    if (!mpu6050_device.ready)
        return MPU6050_ERR_NOT_READY;

    int ret = mpu6050_read_raw(&mpu6050_device, &sample);
    if (ret != MPU6050_OK)
        return ret;

    int32_t accel[3] =
    {
        (int32_t)sample.ax - mpu6050_device.offsets.accel[0],
        (int32_t)sample.ay - mpu6050_device.offsets.accel[1],
        (int32_t)sample.az - mpu6050_device.offsets.accel[2],
    };

    int32_t gyro[3] =
    {
        (int32_t)sample.gx - mpu6050_device.offsets.gyro[0],
        (int32_t)sample.gy - mpu6050_device.offsets.gyro[1],
        (int32_t)sample.gz - mpu6050_device.offsets.gyro[2],
    };

    imu_data_t data = {0};

    data.accel_raw[0] = sample.ax;
    data.accel_raw[1] = sample.ay;
    data.accel_raw[2] = sample.az;
    data.gyro_raw[0] = sample.gx;
    data.gyro_raw[1] = sample.gy;
    data.gyro_raw[2] = sample.gz;

    for (int axis = 0; axis < 3; axis++)
    {
        data.accel_mg[axis] =
            (accel[axis] * 1000) / MPU6050_ACCEL_LSB_PER_G;

        data.gyro_mdps[axis] =
            (gyro[axis] * 1000) / MPU6050_GYRO_LSB_PER_DPS;
    }

    /* Temperature in 0.01 C.  Clones use the MPU6500-family formula. */
    int32_t temp_centi_c = mpu6050_device.genuine
        ? (((int32_t)sample.t * 100) / 340 + 3653)
        : (((int32_t)sample.t * 100) / 334 + 2100);

    mpu6050_device.last_temp_centi_c = temp_centi_c;

    data.timestamp_ms = (uint32_t)hal_time_ms();
    data.valid = true;

    imu_publish(&data);

    return MPU6050_OK;
}

int mpu6050_get_offsets(mpu6050_offsets_t *offsets)
{
    if (offsets == NULL)
        return MPU6050_ERR_INVALID;

    *offsets = mpu6050_device.offsets;

    return MPU6050_OK;
}

int mpu6050_set_offsets(const mpu6050_offsets_t *offsets)
{
    if (offsets == NULL)
        return MPU6050_ERR_INVALID;

    mpu6050_device.offsets = *offsets;

    return MPU6050_OK;
}

uint8_t mpu6050_last_who_am_i(void)
{
    return mpu6050_device.who_am_i;
}

int32_t mpu6050_last_temperature_centi_c(void)
{
    return mpu6050_device.last_temp_centi_c;
}

bool mpu6050_is_genuine(void)
{
    return mpu6050_device.genuine;
}
