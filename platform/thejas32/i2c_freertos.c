#include "hal_i2c.h"
#include "hal_errno.h"
#include "i2c.h"
#include "config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#define THEJAS32_SYS_CLK_HZ    100000000UL
#define THEJAS32_I2C_DEFAULT_HZ 100000UL
#define THEJAS32_I2C_MAX_READ_LEN 16

static uint8_t hal_bus_to_vega[2] = {I2C_0, I2C_1};
static bool g_bus_initialized[2] = {false, false};
static uint32_t g_bus_freq[2] = {0, 0};
static SemaphoreHandle_t g_bus_mutex[2] = {NULL, NULL};

static inline int i2c_lock(hal_i2c_bus_t bus, uint32_t timeout_ms)
{
    if (timeout_ms == 0) {
        xSemaphoreTake(g_bus_mutex[bus], portMAX_DELAY);
        return 0;
    }
    if (xSemaphoreTake(g_bus_mutex[bus], pdMS_TO_TICKS(timeout_ms)) != pdTRUE)
        return -ETIMEDOUT;
    return 0;
}

static inline void i2c_unlock(hal_i2c_bus_t bus)
{
    xSemaphoreGive(g_bus_mutex[bus]);
}

int hal_i2c_init(hal_i2c_bus_t bus, uint32_t freq_hz)
{
    if (bus > HAL_I2C_BUS_1)
        return -EINVAL;
    if (freq_hz == 0)
        freq_hz = THEJAS32_I2C_DEFAULT_HZ;
    if (freq_hz > 400000UL)
        return -EINVAL;

    uint8_t vega_i2c = hal_bus_to_vega[bus];

    i2c_configure(vega_i2c, THEJAS32_SYS_CLK_HZ, freq_hz);

    g_bus_freq[bus] = freq_hz;
    g_bus_initialized[bus] = true;

    g_bus_mutex[bus] = xSemaphoreCreateMutex();
    if (g_bus_mutex[bus] == NULL)
        return -ENOMEM;

    return 0;
}

int hal_i2c_deinit(hal_i2c_bus_t bus)
{
    if (bus > HAL_I2C_BUS_1)
        return -EINVAL;
    if (!g_bus_initialized[bus])
        return 0;

    g_bus_initialized[bus] = false;
    g_bus_freq[bus] = 0;

    vSemaphoreDelete(g_bus_mutex[bus]);
    g_bus_mutex[bus] = NULL;

    return 0;
}

int hal_i2c_write(hal_i2c_bus_t bus, uint8_t addr_7bit,
                  const uint8_t *data, uint32_t len)
{
    if (bus > HAL_I2C_BUS_1 || !g_bus_initialized[bus])
        return -ENODEV;
    if (!data && len > 0)
        return -EINVAL;
    if (len == 0)
        return 0;

    int ret = i2c_lock(bus, 100);
    if (ret != 0)
        return ret;

    uint8_t vega_i2c = hal_bus_to_vega[bus];
    uint8_t addr_byte = (uint8_t)((addr_7bit << 1) | I2C_WRITE);

    i2c_start(vega_i2c, 0, I2C_WRITE);

    if (i2c_data_write(vega_i2c, &addr_byte, 1) != 0) {
        i2c_stop(vega_i2c);
        i2c_unlock(bus);
        return -EIO;
    }

    if (i2c_data_write(vega_i2c, (UC *)data, (UC)len) != 0) {
        i2c_stop(vega_i2c);
        i2c_unlock(bus);
        return -EIO;
    }

    i2c_stop(vega_i2c);
    i2c_unlock(bus);
    return 0;
}

int hal_i2c_read(hal_i2c_bus_t bus, uint8_t addr_7bit,
                 uint8_t *data, uint32_t len)
{
    if (bus > HAL_I2C_BUS_1 || !g_bus_initialized[bus])
        return -ENODEV;
    if (!data)
        return -EINVAL;
    if (len == 0)
        return 0;
    if (len > THEJAS32_I2C_MAX_READ_LEN)
        return -ENOTSUP;

    int ret = i2c_lock(bus, 100);
    if (ret != 0)
        return ret;

    uint8_t vega_i2c = hal_bus_to_vega[bus];
    uint8_t addr_byte = (uint8_t)((addr_7bit << 1) | I2C_READ);

    i2c_start(vega_i2c, 0, I2C_WRITE);

    if (i2c_data_write(vega_i2c, &addr_byte, 1) != 0) {
        i2c_stop(vega_i2c);
        i2c_unlock(bus);
        return -EIO;
    }

    ret = i2c_data_read(vega_i2c, (UC *)data, (UC)len);
    i2c_stop(vega_i2c);
    i2c_unlock(bus);

    return ret == 0 ? 0 : -EIO;
}

int hal_i2c_write_read(hal_i2c_bus_t bus, uint8_t addr_7bit,
                       const uint8_t *write_data, uint32_t write_len,
                       uint8_t *read_data, uint32_t read_len)
{
    if (bus > HAL_I2C_BUS_1 || !g_bus_initialized[bus])
        return -ENODEV;
    if (!write_data && write_len > 0)
        return -EINVAL;
    if (!read_data && read_len > 0)
        return -EINVAL;
    if (write_len == 0 && read_len == 0)
        return 0;
    if (read_len > THEJAS32_I2C_MAX_READ_LEN)
        return -ENOTSUP;

    int ret = i2c_lock(bus, 100);
    if (ret != 0)
        return ret;

    uint8_t vega_i2c = hal_bus_to_vega[bus];
    uint8_t addr_byte;

    i2c_start(vega_i2c, 0, I2C_WRITE);

    addr_byte = (uint8_t)((addr_7bit << 1) | I2C_WRITE);
    i2c_data_write(vega_i2c, &addr_byte, 1);

    if (write_len > 0) {
        if (i2c_data_write(vega_i2c, (UC *)write_data, (UC)write_len) != 0) {
            i2c_stop(vega_i2c);
            i2c_unlock(bus);
            return -EIO;
        }
    }

    i2c_start(vega_i2c, 0, I2C_WRITE);

    addr_byte = (uint8_t)((addr_7bit << 1) | I2C_READ);
    i2c_data_write(vega_i2c, &addr_byte, 1);

    ret = i2c_data_read(vega_i2c, (UC *)read_data, (UC)read_len);
    i2c_stop(vega_i2c);
    i2c_unlock(bus);

    return ret == 0 ? 0 : -EIO;
}

/* Not needed here: this build has its own locks and the BSP driver. */
void hal_i2c_set_limit_us(uint32_t us)
{
    (void)us;
}
