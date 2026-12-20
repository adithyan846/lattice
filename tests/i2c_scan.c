/***********************************************************************************
 * FILE ID         : i2c_scan.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : I2C bus scanner (bench test, not part of the flight app)
 *
 * Probes every 7-bit address on I2C0 and I2C1 with an address-only write.
 * A device that ACKs is printed with the likely chip for the compass / IMU
 * addresses used by this project.  Nothing is read or written, so it is safe
 * to run with the GPS module and any sensors connected.
 *
 * Build (bare-metal HAL):
 *   make TARGET_NAME=i2c_scan LATTICE_SRCS="tests/i2c_scan.c \
 *        platform/thejas32/gpio.c platform/thejas32/timer.c \
 *        platform/thejas32/uart.c platform/thejas32/div64.c"
 *   make TARGET_NAME=i2c_scan SERIAL_PORT=/dev/ttyUSB0 flash
 ***********************************************************************************/

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "board.h"
#include "hal_i2c.h"
#include "hal_errno.h"
#include "hal_uart.h"
#include "hal_timer.h"

#define SCAN_FIRST_ADDR     0x08U
#define SCAN_LAST_ADDR      0x77U
#define SCAN_HZ             100000U

static void out(const char *s)
{
    hal_uart_write(HAL_UART_0, (const uint8_t *)s, (uint32_t)strlen(s));
}

static void out_hex8(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    char t[2] = { hex[(v >> 4) & 0x0F], hex[v & 0x0F] };
    hal_uart_write(HAL_UART_0, (const uint8_t *)t, 2);
}

static const char *known_chip(uint8_t addr)
{
    switch (addr)
    {
    case 0x0C: return "IST8310 / AK8963 compass";
    case 0x0D: return "QMC5883L compass";
    case 0x0E: return "IST8310 compass";
    case 0x1C: return "LIS3MDL compass";
    case 0x1E: return "HMC5883L / LIS3MDL compass";
    case 0x68: return "MPU6050 / MPU9250 (AD0 low)";
    case 0x69: return "MPU6050 / MPU9250 (AD0 high)";
    case 0x76: return "BMP280 / BMP388";
    case 0x77: return "BMP280 / BMP388";
    default:   return "unknown";
    }
}

static uint32_t scan_bus(hal_i2c_bus_t bus, uint32_t freq_hz)
{
    out("\r\nScanning I2C");
    out_hex8((uint8_t)bus);
    out(" at ");
    {
        char buf[12];
        int i = 0;
        uint32_t v = freq_hz;
        do { buf[i++] = (char)('0' + (v % 10U)); v /= 10U; } while (v > 0U);
        while (i > 0)
            hal_uart_write(HAL_UART_0, (const uint8_t *)&buf[--i], 1);
    }
    out(" Hz, addresses 0x08..0x77\r\n");

    int ret = hal_i2c_init(bus, freq_hz);
    if (ret != 0)
    {
        out("  hal_i2c_init failed, code ");
        if (ret < 0) out("-");
        out("(see HAL errno)\r\n");
        return 0;
    }

    uint32_t found = 0;
    for (uint8_t addr = SCAN_FIRST_ADDR; addr <= SCAN_LAST_ADDR; addr++)
    {
        int r = hal_i2c_write(bus, addr, NULL, 0);
        if (r == 0)
        {
            found++;
            out("  ACK  0x");
            out_hex8(addr);
            out("  ");
            out(known_chip(addr));

            /* Register 0x00 is WHO_AM_I / WIA on the compass parts. */
            uint8_t reg = 0x00;
            uint8_t id = 0;
            if (hal_i2c_write_read(bus, addr, &reg, 1, &id, 1) == 0)
            {
                out("  ID[0x00]=0x");
                out_hex8(id);
                if (id == 0x10)
                    out(" (IST8310)");
                else if (id == 0x48)
                    out(" (AK8963/AK8975)");
                else if (id == 0x3D)
                    out(" (LIS3MDL)");
            }
            out("\r\n");
        }
        else if (r == -ETIMEDOUT)
        {
            out("  TIMEOUT at 0x");
            out_hex8(addr);
            out(" - bus stuck / no pull-ups\r\n");
            break;
        }
        /* -ENXIO (address NACK) is the normal "nothing there" result. */
    }

    if (found == 0)
        out("  no devices ACKed\r\n");

    return found;
}

int main(void)
{
    hal_uart_config_t cfg = { .baud_rate = 115200, .data_bits = 8,
                              .stop_bits = 1, .parity = false };
    hal_uart_init(HAL_UART_0, &cfg);
    hal_timer_delay_ms(50);

    out("\r\n========================================\r\n");
    out("Lattice I2C address scanner\r\n");
    out("========================================\r\n");

    /* board_init() also starts the sensor SPI buses; harmless for a scan. */
    int br = board_init();
    if (br != 0)
    {
        out("board_init failed (SPI/I2C), scanning I2C anyway\r\n");
    }

    uint32_t total = 0;
    total += scan_bus(HAL_I2C_BUS_0, SCAN_HZ);
    total += scan_bus(HAL_I2C_BUS_1, SCAN_HZ);

    out("\r\nTotal devices found: ");
    {
        char buf[12];
        int i = 0;
        uint32_t v = total;
        do { buf[i++] = (char)('0' + (v % 10U)); v /= 10U; } while (v > 0U);
        while (i > 0)
            hal_uart_write(HAL_UART_0, (const uint8_t *)&buf[--i], 1);
    }
    out("\r\n");
    out("Expected compass: 0x0E (IST8310) on I2C0\r\n");
    out("Rescanning every 3 s...\r\n");

    for (;;)
    {
        hal_timer_delay_ms(3000);
        out("\r\n--- rescan ---\r\n");
        total = 0;
        total += scan_bus(HAL_I2C_BUS_0, SCAN_HZ);
        total += scan_bus(HAL_I2C_BUS_1, SCAN_HZ);
    }

    return 0;
}
