/***********************************************************************************
 * FILE ID         : compass_live.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Live compass test (bench test, not part of the flight app)
 *
 * Detects the magnetometer on I2C0 and prints heading + magnetic field at
 * 5 Hz.  Use it to check wiring and the compass axis signs.
 *
 * Build / flash:
 *   make TARGET_NAME=compass_test LATTICE_SRCS="tests/compass_live.c \
 *        interfaces/compass/compass.c devices/ist8310/ist8310.c \
 *        devices/qmc5883l/qmc5883l.c devices/hmc5883l/hmc5883l.c \
 *        devices/lis3mdl/lis3mdl.c control/fix16.c \
 *        platform/thejas32/board/board.c platform/thejas32/gpio.c \
 *        platform/thejas32/timer.c platform/thejas32/uart.c \
 *        platform/thejas32/pwm.c platform/thejas32/div64.c \
 *        platform/thejas32/i2c.c platform/thejas32/spi_baremetal.c"
 *   make TARGET_NAME=compass_test SERIAL_PORT=/dev/ttyUSB0 flash
 ***********************************************************************************/

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "board.h"
#include "compass.h"
#include "hal_uart.h"
#include "hal_timer.h"

static void out(const char *s)
{
    hal_uart_write(HAL_UART_0, (const uint8_t *)s, (uint32_t)strlen(s));
}

static void out_i32(int32_t v)
{
    char buf[12];
    int i = 0;
    uint32_t u = (v < 0) ? (uint32_t)(-(int64_t)v) : (uint32_t)v;
    if (v < 0) out("-");
    do { buf[i++] = (char)('0' + (u % 10U)); u /= 10U; } while (u > 0U);
    while (i > 0)
        hal_uart_write(HAL_UART_0, (const uint8_t *)&buf[--i], 1);
}

static void out_hex8(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    char t[2] = { hex[v >> 4], hex[v & 15U] };
    hal_uart_write(HAL_UART_0, (const uint8_t *)t, 2);
}

int main(void)
{
    hal_uart_config_t cfg = { .baud_rate = 115200, .data_bits = 8,
                              .stop_bits = 1, .parity = false };
    hal_uart_init(HAL_UART_0, &cfg);
    hal_timer_delay_ms(50);

    out("\r\nLattice compass live test\r\n");
    (void)board_init();

    int ret = compass_init();
    out("compass_init = ");
    out_i32(ret);
    out(", chip = ");
    out(compass_device_name());
    out(", ID = 0x");
    out_hex8(compass_last_device_id());
    out("\r\n");

    if (ret != COMPASS_OK)
    {
        out("No supported compass found. Check I2C0 SDA/SCL, power, GND.\r\n");
        for (;;) hal_timer_delay_ms(1000);
    }

    for (;;)
    {
        int r = compass_update();
        compass_data_t d;
        if (r == 0 && compass_get_latest(&d) && d.valid)
        {
            out("heading=");
            out_i32(d.heading_cdeg / 100);
            out(".");
            int32_t frac = d.heading_cdeg % 100;
            out_i32(frac / 10);
            out_i32(frac % 10);
            out(" deg  mag[mG]=");
            out_i32(d.mag_mg[0]);
            out(",");
            out_i32(d.mag_mg[1]);
            out(",");
            out_i32(d.mag_mg[2]);
            out("  raw=");
            out_i32(d.mag_raw[0]);
            out(",");
            out_i32(d.mag_raw[1]);
            out(",");
            out_i32(d.mag_raw[2]);
            out("\r\n");
        }
        else if (r < 0)
        {
            out("read error ");
            out_i32(r);
            out("\r\n");
        }
        hal_timer_delay_ms(200);
    }

    return 0;
}
