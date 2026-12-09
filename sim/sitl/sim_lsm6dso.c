#include "sim_lsm6dso.h"

#include "sim_plant.h"
#include "imu.h"

#include <stdint.h>
#include <stdbool.h>

static bool sim_lsm6dso_ready = false;

int sim_lsm6dso_init(hal_spi_bus_t bus)
{
    (void)bus;

    sim_lsm6dso_ready = false;

    if (!sim_plant_read_imu(NULL))
    {
        /* Plant not initialised. */
        return -1;
    }

    sim_lsm6dso_ready = true;
    return 0;
}

int sim_lsm6dso_update(void)
{
    if (!sim_lsm6dso_ready)
        return -1;

    imu_data_t data;

    if (!sim_plant_read_imu(&data))
        return 1; /* no new data */

    data.timestamp_ms = 0;
    data.valid = true;

    imu_publish(&data);

    return 0;
}

uint8_t sim_lsm6dso_last_who_am_i(void)
{
    return 0x6C;
}