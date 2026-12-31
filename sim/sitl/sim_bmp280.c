#include "sim_bmp280.h"

#include "sim_plant.h"
#include "barometer.h"

#include <stdint.h>
#include <stdbool.h>

static bool sim_bmp280_ready = false;
static bool sim_bmp280_continuous = false;

int sim_bmp280_init(hal_spi_bus_t bus)
{
    (void)bus;

    sim_bmp280_ready = false;
    sim_bmp280_continuous = false;

    if (!sim_plant_read_baro(NULL))
        return -1;

    sim_bmp280_ready = true;
    return 0;
}

int sim_bmp280_update(void)
{
    if (!sim_bmp280_ready)
        return -1;

    barometer_data_t data;

    if (!sim_plant_read_baro(&data))
        return 1;

    data.valid = true;
    barometer_publish(&data);

    return 0;
}

int sim_bmp280_start_continuous(void)
{
    if (!sim_bmp280_ready)
        return -1;

    sim_bmp280_continuous = true;
    return 0;
}

int sim_bmp280_poll(void)
{
    if (!sim_bmp280_ready || !sim_bmp280_continuous)
        return -1;

    return sim_bmp280_update();
}

uint8_t sim_bmp280_last_chip_id(void)
{
    return 0x58;
}