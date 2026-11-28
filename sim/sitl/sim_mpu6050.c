#include "sim_mpu6050.h"

#include "sim_plant.h"
#include "imu.h"

#include <stdint.h>
#include <stdbool.h>

static bool sim_mpu6050_ready = false;
static int16_t sim_mpu6050_gyro_offset[3] = {0, 0, 0};
static int16_t sim_mpu6050_accel_offset[3] = {0, 0, 0};

int sim_mpu6050_init(hal_i2c_bus_t bus)
{
    return sim_mpu6050_init_addr(bus, 0x68);
}

int sim_mpu6050_init_addr(hal_i2c_bus_t bus, uint8_t addr_7bit)
{
    (void)bus;
    (void)addr_7bit;

    sim_mpu6050_ready = false;

    if (!sim_plant_read_imu(NULL))
        return -1;

    sim_mpu6050_ready = true;
    return 0;
}

int sim_mpu6050_update(void)
{
    if (!sim_mpu6050_ready)
        return -1;

    imu_data_t data;

    if (!sim_plant_read_imu(&data))
        return 1;

    for (uint32_t axis = 0; axis < 3; axis++)
    {
        int32_t accel_corrected = data.accel_raw[axis] - sim_mpu6050_accel_offset[axis];
        int32_t gyro_corrected  = data.gyro_raw[axis] - sim_mpu6050_gyro_offset[axis];

        data.accel_mg[axis] = (accel_corrected * 1000) / 16384;
        data.gyro_mdps[axis] = (gyro_corrected * 1000) / 131;
    }

    data.timestamp_ms = 0;
    data.valid = true;

    imu_publish(&data);

    return 0;
}

int sim_mpu6050_calibrate(void)
{
    if (!sim_mpu6050_ready)
        return -1;

    /* Simple: collect 2000 samples at 500 Hz = 4 seconds. */
    const uint32_t samples = 2000;
    int64_t gyro_sum[3] = {0, 0, 0};
    int64_t accel_sum[3] = {0, 0, 0};
    uint32_t count = 0;

    while (count < samples)
    {
        imu_data_t data;

        if (sim_plant_read_imu(&data))
        {
            for (uint32_t axis = 0; axis < 3; axis++)
            {
                gyro_sum[axis] += data.gyro_raw[axis];
                accel_sum[axis] += data.accel_raw[axis];
            }
            count++;
        }
    }

    for (uint32_t axis = 0; axis < 3; axis++)
    {
        sim_mpu6050_gyro_offset[axis] = (int16_t)(gyro_sum[axis] / (int64_t)samples);
        /* Accelerometer at level: z should read -1g = -16384.  The offset is
         * what we need to subtract to get 0 at level, so target is -16384. */
        int32_t target = (axis == 2) ? -16384 : 0;
        sim_mpu6050_accel_offset[axis] = (int16_t)(accel_sum[axis] / (int64_t)samples - target);
    }

    return 0;
}

int sim_mpu6050_get_offsets(void *offsets)
{
    if (offsets == NULL)
        return -1;

    typedef struct { int16_t accel[3]; int16_t gyro[3]; } offsets_t;

    ((offsets_t *)offsets)->accel[0] = sim_mpu6050_accel_offset[0];
    ((offsets_t *)offsets)->accel[1] = sim_mpu6050_accel_offset[1];
    ((offsets_t *)offsets)->accel[2] = sim_mpu6050_accel_offset[2];
    ((offsets_t *)offsets)->gyro[0] = sim_mpu6050_gyro_offset[0];
    ((offsets_t *)offsets)->gyro[1] = sim_mpu6050_gyro_offset[1];
    ((offsets_t *)offsets)->gyro[2] = sim_mpu6050_gyro_offset[2];

    return 0;
}

int sim_mpu6050_set_offsets(const void *offsets)
{
    if (offsets == NULL)
        return -1;

    typedef struct { int16_t accel[3]; int16_t gyro[3]; } offsets_t;

    sim_mpu6050_accel_offset[0] = ((const offsets_t *)offsets)->accel[0];
    sim_mpu6050_accel_offset[1] = ((const offsets_t *)offsets)->accel[1];
    sim_mpu6050_accel_offset[2] = ((const offsets_t *)offsets)->accel[2];
    sim_mpu6050_gyro_offset[0] = ((const offsets_t *)offsets)->gyro[0];
    sim_mpu6050_gyro_offset[1] = ((const offsets_t *)offsets)->gyro[1];
    sim_mpu6050_gyro_offset[2] = ((const offsets_t *)offsets)->gyro[2];

    return 0;
}

uint8_t sim_mpu6050_last_who_am_i(void)
{
    return 0x68;
}

bool sim_mpu6050_is_genuine(void)
{
    return true;
}