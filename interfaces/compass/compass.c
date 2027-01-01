#include "compass.h"
#include "ist8310.h"
#include "qmc5883l.h"
#include "hmc5883l.h"
#include "lis3mdl.h"
#include "board.h"
#include "fix16.h"
#include "hal_i2c.h"

#include <stddef.h>

/*
 * COMPASS INTERFACE
 *
 * Magnetometer on the GPS module, wired to BOARD_I2C_COMPASS_BUS (board/ports.h).
 * Auto-detects in this order:
 *     IST8310   0x0C / 0x0E  (this GPS module answers at 0x0C)
 *     QMC5883L  0x0D  (common on M10Q GPS + compass boards)
 *     HMC5883L  0x1E  (identification registers 'H43')
 *     LIS3MDL   0x1C / 0x1E (WHO_AM_I 0x3D)
 *
 * The driver publishes the magnetic field in the chip's own axes; this file
 * maps it to the FRD body frame and derives a level magnetic heading.
 */

/* A healthy read takes about 1.2 ms at 100 kHz (IST8310, 12 bytes).  A stuck bus
 * may cost no more than this, so that a 2 ms loop pass can catch up. */
#define COMPASS_READ_LIMIT_US   1500U

static compass_data_t latest_data;
static bool data_available = false;

static compass_device_t selected_device = COMPASS_DEVICE_NONE;
static uint8_t last_id = 0;

/* ============================================================================
 * CHIP AXES -> FRD BODY FRAME
 *
 * Same convention as interfaces/imu:
 *     x = forward, y = right, z = down
 *
 * Compass IC orientation on the GPS module has to be checked on the bench:
 *   nose NORTH  -> heading about 0 deg, mag x positive
 *   nose EAST   -> heading about 90 deg, mag y negative
 *   board flat  -> mag z positive (field points down into the ground in the
 *                  northern hemisphere)
 * Flip the signs / swap axes below if a different mounting is used.
 *
 * Measured 2027-01-01 with tests/heading_bench.c, six poses, GPS module on its
 * mast: nose = chip +Y, right = chip +X, down = chip +Z (half differences 396,
 * 414, 400 mG).  Turning the module on the mast makes these lines wrong.
 * ========================================================================== */
#define COMPASS_FRD_X_FROM   1
#define COMPASS_FRD_X_SIGN   (+1)
#define COMPASS_FRD_Y_FROM   0
#define COMPASS_FRD_Y_SIGN   (+1)
#define COMPASS_FRD_Z_FROM   2
#define COMPASS_FRD_Z_SIGN   (+1)

#ifndef COMPASS_INPUT_IS_FRD
static void map_axes_i32(int32_t v[3])
{
    int32_t in[3] = { v[0], v[1], v[2] };
    v[0] = COMPASS_FRD_X_SIGN * in[COMPASS_FRD_X_FROM];
    v[1] = COMPASS_FRD_Y_SIGN * in[COMPASS_FRD_Y_FROM];
    v[2] = COMPASS_FRD_Z_SIGN * in[COMPASS_FRD_Z_FROM];
}

static int16_t map_i16(int32_t sign, int16_t x)
{
    if (sign >= 0)
        return x;
    return (x == INT16_MIN) ? INT16_MAX : (int16_t)(-x);
}

static void map_axes_i16(int16_t v[3])
{
    int16_t in[3] = { v[0], v[1], v[2] };
    v[0] = map_i16(COMPASS_FRD_X_SIGN, in[COMPASS_FRD_X_FROM]);
    v[1] = map_i16(COMPASS_FRD_Y_SIGN, in[COMPASS_FRD_Y_FROM]);
    v[2] = map_i16(COMPASS_FRD_Z_SIGN, in[COMPASS_FRD_Z_FROM]);
}
#endif

static fix16_t mg_to_fix16_gauss(int32_t mg)
{
    /* 1000 mG = 1 Gauss; keep the value small enough for Q16.16. */
    int64_t scaled = (int64_t)mg * 65536;
    if (scaled >= 0)
        scaled += 500;
    else
        scaled -= 500;
    return (fix16_t)(scaled / 1000);
}

static int32_t compute_heading_cdeg(int32_t mx_mg, int32_t my_mg)
{
    fix16_t x = mg_to_fix16_gauss(mx_mg);
    fix16_t y = mg_to_fix16_gauss(my_mg);

    if (x == 0 && y == 0)
        return 0;

    /* heading = atan2(-y, x): nose east gives north on body -y -> +90. */
    fix16_t heading = fix16_atan2(fix16_sub(0, y), x);
    if (heading < 0)
        heading = fix16_add(heading, F16(360.0));

    int64_t cdeg = ((int64_t)heading * 100 + 32768) >> 16;
    if (cdeg < 0)
        cdeg = 0;
    if (cdeg >= 36000)
        cdeg -= 36000;
    return (int32_t)cdeg;
}

int compass_init(void)
{
    data_available = false;
    selected_device = COMPASS_DEVICE_NONE;
    last_id = 0;

    int ret;
    bool saw_device = false;

    /* 1. IST8310 at 0x0C (this module) or 0x0E (datasheet default). */
    ret = ist8310_init(BOARD_I2C_COMPASS_BUS, IST8310_I2C_ADDR_ALT);
    if (ret != IST8310_OK)
        ret = ist8310_init(BOARD_I2C_COMPASS_BUS, IST8310_I2C_ADDR_DEFAULT);
    if (ret == IST8310_OK)
    {
        selected_device = COMPASS_DEVICE_IST8310;
        last_id = ist8310_last_id();
        return COMPASS_OK;
    }
    if (ret == IST8310_ERR_BUS)
        saw_device = true;
    else if (ret == IST8310_ERR_ID)
        last_id = ist8310_last_id();

    /* 2. QMC5883L at 0x0D. */
    ret = qmc5883l_init(BOARD_I2C_COMPASS_BUS);
    if (ret == QMC5883L_OK)
    {
        selected_device = COMPASS_DEVICE_QMC5883L;
        last_id = qmc5883l_chip_id();
        return COMPASS_OK;
    }
    if (ret == QMC5883L_ERR_BUS)
        saw_device = true;

    /* 3. HMC5883L at 0x1E. */
    ret = hmc5883l_init(BOARD_I2C_COMPASS_BUS);
    if (ret == HMC5883L_OK)
    {
        selected_device = COMPASS_DEVICE_HMC5883L;
        last_id = hmc5883l_last_id();
        return COMPASS_OK;
    }
    if (ret == HMC5883L_ERR_BUS)
        saw_device = true;
    else if (ret == HMC5883L_ERR_ID)
        last_id = hmc5883l_last_id();

    /* 4. LIS3MDL at 0x1C, then 0x1E. */
    ret = lis3mdl_init(BOARD_I2C_COMPASS_BUS, LIS3MDL_I2C_ADDR_DEFAULT);
    if (ret != LIS3MDL_OK)
        ret = lis3mdl_init(BOARD_I2C_COMPASS_BUS, LIS3MDL_I2C_ADDR_ALT);
    if (ret == LIS3MDL_OK)
    {
        selected_device = COMPASS_DEVICE_LIS3MDL;
        last_id = lis3mdl_last_id();
        return COMPASS_OK;
    }
    if (ret == LIS3MDL_ERR_BUS)
        saw_device = true;
    else if (ret == LIS3MDL_ERR_ID)
        last_id = lis3mdl_last_id();

    return saw_device ? COMPASS_ERR_INIT : COMPASS_ERR_NOT_FOUND;
}

static int read_device(void)
{
    switch (selected_device)
    {
    case COMPASS_DEVICE_IST8310:
        return ist8310_update();

    case COMPASS_DEVICE_QMC5883L:
        return qmc5883l_update();

    case COMPASS_DEVICE_HMC5883L:
        return hmc5883l_update();

    case COMPASS_DEVICE_LIS3MDL:
        return lis3mdl_update();

    default:
        return COMPASS_ERR_NOT_FOUND;
    }
}

int compass_update(void)
{
    hal_i2c_set_limit_us(COMPASS_READ_LIMIT_US);
    int ret = read_device();
    hal_i2c_set_limit_us(0);                /* the MPU6050 may share this bus */
    return ret;
}

bool compass_can_background(void)
{
    return selected_device == COMPASS_DEVICE_IST8310;
}

int compass_bg_start(void)
{
    if (!compass_can_background())
        return COMPASS_ERR_NOT_FOUND;
    return ist8310_bg_start() == 0 ? COMPASS_OK : COMPASS_ERR_BUS;
}

int compass_bg_poll(void)
{
    int ret = ist8310_bg_poll();
    return ret == IST8310_BUSY ? COMPASS_BUSY : ret < 0 ? COMPASS_ERR_BUS : ret;
}

void compass_publish(const compass_data_t *data)
{
    if (data == NULL)
        return;

    latest_data = *data;

#ifndef COMPASS_INPUT_IS_FRD
    map_axes_i32(latest_data.mag_mg);
    map_axes_i16(latest_data.mag_raw);
#endif

    latest_data.heading_cdeg =
        compute_heading_cdeg(latest_data.mag_mg[0], latest_data.mag_mg[1]);
    latest_data.valid = true;
    data_available = true;
}

bool compass_get_latest(compass_data_t *data)
{
    if (data == NULL || !data_available)
        return false;

    *data = latest_data;
    return true;
}

compass_device_t compass_device_selected(void)
{
    return selected_device;
}

const char *compass_device_name(void)
{
    switch (selected_device)
    {
    case COMPASS_DEVICE_IST8310:  return "IST8310";
    case COMPASS_DEVICE_QMC5883L: return "QMC5883L";
    case COMPASS_DEVICE_HMC5883L: return "HMC5883L";
    case COMPASS_DEVICE_LIS3MDL:  return "LIS3MDL";
    default:                      return "none";
    }
}

uint8_t compass_last_device_id(void)
{
    return last_id;
}
