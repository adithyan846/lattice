#include "sim_hal.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* ============================================================================
 * SIMULATED HAL STATE
 * ========================================================================== */

static uint32_t g_sim_time_us = 0;
static bool g_sim_hal_init = false;

static uint8_t g_uart_tx_buf[4096];
static uint32_t g_uart_tx_head = 0;
static uint32_t g_uart_tx_tail = 0;

static uint16_t g_pwm_motor_us[4] = {1000, 1000, 1000, 1000};
static hal_gpio_level_t g_gpio_led = HAL_GPIO_LEVEL_LOW;

/* ============================================================================
 * LIFECYCLE
 * ========================================================================== */

void sim_hal_init(void)
{
    if (g_sim_hal_init)
        return;

    g_sim_time_us = 0;
    g_uart_tx_head = 0;
    g_uart_tx_tail = 0;

    for (uint32_t i = 0; i < 4; i++)
        g_pwm_motor_us[i] = 1000;

    g_gpio_led = HAL_GPIO_LEVEL_LOW;

    g_sim_hal_init = true;
}

void sim_hal_set_time_us(uint32_t t_us)
{
    g_sim_time_us = t_us;
}

uint32_t sim_hal_time_us(void)
{
    return g_sim_time_us;
}

/* ============================================================================
 * TIME (HAL API)
 * ========================================================================== */

uint32_t hal_time_us(void)
{
    return g_sim_time_us;
}

uint64_t hal_time_ms(void)
{
    return (uint64_t)g_sim_time_us / 1000ULL;
}

/* ============================================================================
 * UART (HAL API)
 * ========================================================================== */

int hal_uart_init(hal_uart_t uart, const void *config)
{
    (void)uart;
    (void)config;
    return 0;
}

int hal_uart_write(hal_uart_t uart, const uint8_t *data, uint32_t len)
{
    (void)uart;

    if (!data || len == 0)
        return 0;

    for (uint32_t i = 0; i < len; i++)
    {
        uint32_t next = (g_uart_tx_head + 1) % sizeof(g_uart_tx_buf);

        if (next == g_uart_tx_tail)
        {
            /* Buffer full; drop oldest. */
            g_uart_tx_tail = (g_uart_tx_tail + 1) % sizeof(g_uart_tx_buf);
        }

        g_uart_tx_buf[g_uart_tx_head] = data[i];
        g_uart_tx_head = next;
    }

    return 0;
}

int hal_uart_read(hal_uart_t uart, uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    (void)uart;
    (void)timeout_ms;

    if (!data || len == 0)
        return 0;

    uint32_t count = 0;

    while (count < len && g_uart_tx_tail != g_uart_tx_head)
    {
        data[count] = g_uart_tx_buf[g_uart_tx_tail];
        g_uart_tx_tail = (g_uart_tx_tail + 1) % sizeof(g_uart_tx_buf);
        count++;
    }

    return (int)count;
}

int hal_uart_deinit(hal_uart_t uart)
{
    (void)uart;
    return 0;
}

/* ============================================================================
 * UART (SITL ACCESSORS)
 * ========================================================================== */

size_t sim_hal_uart_read_available(void)
{
    if (g_uart_tx_head >= g_uart_tx_tail)
        return g_uart_tx_head - g_uart_tx_tail;

    return sizeof(g_uart_tx_buf) - g_uart_tx_tail + g_uart_tx_head;
}

void sim_hal_uart_peek(char *buf, size_t len)
{
    if (!buf || len == 0)
        return;

    size_t avail = sim_hal_uart_read_available();
    size_t copy = avail < len ? avail : len;

    uint32_t tail = g_uart_tx_tail;

    for (size_t i = 0; i < copy; i++)
    {
        buf[i] = (char)g_uart_tx_buf[tail];
        tail = (tail + 1) % sizeof(g_uart_tx_buf);
    }

    buf[copy] = '\0';
}

/* ============================================================================
 * GPIO (HAL API)
 * ========================================================================== */

int hal_gpio_init(void)
{
    return 0;
}

int hal_gpio_set_dir(hal_gpio_pin_t pin, void *dir)
{
    (void)pin;
    (void)dir;
    return 0;
}

int hal_gpio_write(hal_gpio_pin_t pin, hal_gpio_level_t level)
{
    if (pin == 24) /* BOARD_LED_RED_PIN */
        g_gpio_led = level;

    return 0;
}

int hal_gpio_read(hal_gpio_pin_t pin, hal_gpio_level_t *level)
{
    if (pin == 24 && level)
        *level = g_gpio_led;

    return 0;
}

int hal_gpio_toggle(hal_gpio_pin_t pin)
{
    if (pin == 24)
        g_gpio_led = (g_gpio_led == HAL_GPIO_LEVEL_HIGH)
                     ? HAL_GPIO_LEVEL_LOW
                     : HAL_GPIO_LEVEL_HIGH;

    return 0;
}

int hal_gpio_pulse_duration(hal_gpio_pin_t pin, hal_gpio_level_t level, uint32_t *out_us)
{
    (void)pin;
    (void)level;
    (void)out_us;
    return -1;
}

/* ============================================================================
 * GPIO (SITL ACCESSORS)
 * ========================================================================== */

int sim_hal_gpio_write(hal_gpio_pin_t pin, hal_gpio_level_t level)
{
    return hal_gpio_write(pin, level);
}

bool sim_hal_gpio_read(hal_gpio_pin_t pin)
{
    hal_gpio_level_t l;
    hal_gpio_read(pin, &l);
    return l == HAL_GPIO_LEVEL_HIGH;
}

/* ============================================================================
 * PWM (HAL API)
 * ========================================================================== */

int hal_pwm_init(void *ch, const void *config)
{
    (void)ch;
    (void)config;
    return 0;
}

int hal_pwm_write(const uint32_t *pulse_us, uint32_t count)
{
    if (!pulse_us || count == 0 || count > 4)
        return -1;

    for (uint32_t i = 0; i < count; i++)
    {
        uint32_t v = pulse_us[i];

        if (v < 1000)
            v = 1000;
        if (v > 2000)
            v = 2000;

        g_pwm_motor_us[i] = (uint16_t)v;
    }

    return 0;
}

int hal_pwm_set_pulse_us(void *ch, uint32_t pulse_us)
{
    (void)ch;
    (void)pulse_us;
    return 0;
}

int hal_pwm_start(void)
{
    return 0;
}

int hal_pwm_stop(void)
{
    return 0;
}

int hal_pwm_deinit(void *ch)
{
    (void)ch;
    return 0;
}

/* ============================================================================
 * PWM (SITL ACCESSORS)
 * ========================================================================== */

int sim_hal_pwm_write(const uint32_t *pulse_us, uint32_t count)
{
    return hal_pwm_write(pulse_us, count);
}

void sim_hal_pwm_get(uint16_t motor_us[4])
{
    if (motor_us)
    {
        motor_us[0] = g_pwm_motor_us[0];
        motor_us[1] = g_pwm_motor_us[1];
        motor_us[2] = g_pwm_motor_us[2];
        motor_us[3] = g_pwm_motor_us[3];
    }
}

/* ============================================================================
 * I2C (HAL API - no-op for SITL)
 * ========================================================================== */

int hal_i2c_init(void *bus, uint32_t freq_hz)
{
    (void)bus;
    (void)freq_hz;
    return 0;
}

int hal_i2c_write(void *bus, uint8_t addr, const uint8_t *data, uint32_t len)
{
    (void)bus;
    (void)addr;
    (void)data;
    (void)len;
    return 0;
}

int hal_i2c_read(void *bus, uint8_t addr, uint8_t *data, uint32_t len)
{
    (void)bus;
    (void)addr;
    (void)data;
    (void)len;
    return 0;
}

int hal_i2c_write_read(void *bus, uint8_t addr,
                       const uint8_t *wdata, uint32_t wlen,
                       uint8_t *rdata, uint32_t rlen)
{
    (void)bus;
    (void)addr;
    (void)wdata;
    (void)wlen;
    (void)rdata;
    (void)rlen;
    return 0;
}

int hal_i2c_deinit(void *bus)
{
    (void)bus;
    return 0;
}

/* ============================================================================
 * I2C (SITL ACCESSORS)
 * ========================================================================== */

int sim_hal_i2c_write(hal_i2c_bus_t bus, uint8_t addr, const uint8_t *data, uint32_t len)
{
    (void)bus;
    (void)addr;
    (void)data;
    (void)len;
    return 0;
}

int sim_hal_i2c_read(hal_i2c_bus_t bus, uint8_t addr, uint8_t *data, uint32_t len)
{
    (void)bus;
    (void)addr;
    (void)data;
    (void)len;
    return 0;
}

int sim_hal_i2c_write_read(hal_i2c_bus_t bus, uint8_t addr,
                           const uint8_t *wdata, uint32_t wlen,
                           uint8_t *rdata, uint32_t rlen)
{
    (void)bus;
    (void)addr;
    (void)wdata;
    (void)wlen;
    (void)rdata;
    (void)rlen;
    return 0;
}

/* ============================================================================
 * SPI (HAL API - no-op for SITL)
 * ========================================================================== */

int hal_spi_init(void *bus, const void *config)
{
    (void)bus;
    (void)config;
    return 0;
}

int hal_spi_deinit(void *bus)
{
    (void)bus;
    return 0;
}

int hal_spi_transfer(void *bus, const uint8_t *tx, uint8_t *rx, uint32_t len, uint32_t timeout_ms)
{
    (void)bus;
    (void)tx;
    (void)rx;
    (void)len;
    (void)timeout_ms;
    return 0;
}

int hal_spi_write_read(void *bus, const uint8_t *tx, uint32_t tx_len,
                       uint8_t *rx, uint32_t rx_len, uint32_t timeout_ms)
{
    (void)bus;
    (void)tx;
    (void)tx_len;
    (void)rx;
    (void)rx_len;
    (void)timeout_ms;
    return 0;
}

int hal_spi_write(void *bus, const uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    (void)bus;
    (void)data;
    (void)len;
    (void)timeout_ms;
    return 0;
}

int hal_spi_read(void *bus, uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    (void)bus;
    (void)data;
    (void)len;
    (void)timeout_ms;
    return 0;
}

int hal_spi_set_cs(void *bus, bool assert)
{
    (void)bus;
    (void)assert;
    return 0;
}

int hal_spi_set_frequency(void *bus, uint32_t freq_hz)
{
    (void)bus;
    (void)freq_hz;
    return 0;
}

int hal_spi_set_baud_div(void *bus, void *div)
{
    (void)bus;
    (void)div;
    return 0;
}

int hal_spi_set_mode(void *bus, void *mode)
{
    (void)bus;
    (void)mode;
    return 0;
}

int hal_spi_set_bit_order(void *bus, void *order)
{
    (void)bus;
    (void)order;
    return 0;
}

int hal_spi_check_overrun(void *bus)
{
    (void)bus;
    return 0;
}

bool hal_spi_is_busy(void *bus)
{
    (void)bus;
    return false;
}

/* ============================================================================
 * SPI (SITL ACCESSORS)
 * ========================================================================== */

int sim_hal_spi_transfer(hal_spi_bus_t bus, const uint8_t *tx, uint8_t *rx, uint32_t len, uint32_t timeout_ms)
{
    (void)bus;
    (void)tx;
    (void)rx;
    (void)len;
    (void)timeout_ms;
    return 0;
}