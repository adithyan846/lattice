/***********************************************************************************
 * FILE ID         : gps.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : GPS test on the UART set in board/ports.h: raw bytes at every speed, set-up, live fix
 *
 * Repeats for ever, so wires can be moved while watching.  Each round first only
 * listens (needs GPS TX -> ARIES RX), then runs the normal driver set-up, which
 * also needs the other wire (ARIES TX -> GPS RX).
 * Does not touch the ESC outputs.
 *
 * Run:  make flash TEST=gps   then   picocom -b 115200 /dev/ttyUSB0
 ***********************************************************************************/
#include "test_console.h"
#include "board.h"
#include "gps.h"

#if !BOARD_GPS_ENABLED
#error "ports.h: no port for the GPS, nothing to test"
#endif

#define LISTEN_MS   1200U           /* a GPS talks at least once a second */

static const uint32_t bauds[] = { 9600U, 38400U, 57600U, 115200U };

/* Bytes heard at one speed; *nmea counts "$G", the start of a GPS text line. */
static uint32_t listen(uint32_t baud, uint32_t *nmea)
{
    const hal_uart_config_t cfg = { .baud_rate = baud, .data_bits = 8, .stop_bits = 1, .parity = false };
    uint32_t total = 0, start;
    uint8_t buf[32], prev = 0;

    *nmea = 0;
    if (hal_uart_init(BOARD_GPS_UART, &cfg) != 0)
        return 0;
    start = (uint32_t)hal_time_ms();
    while ((uint32_t)hal_time_ms() - start < LISTEN_MS)
    {
        int n = hal_uart_read(BOARD_GPS_UART, buf, sizeof(buf), 0);
        for (int i = 0; i < n; i++, total++)
        {
            if (prev == '$' && buf[i] == 'G')
                (*nmea)++;
            prev = buf[i];
        }
    }
    return total;
}

int main(void)
{
    tc_init();
    hal_timer_delay_ms(300);
    tc_print("\r\n==== Lattice hardware test: GPS (UART" PORT_TEXT(PORT_GPS_UART) ") ====\r\n");

    for (uint32_t round = 1;; round++)
    {
        uint32_t heard = 0;
        tc_print("\r\nround "); tc_u32(round); tc_print(", listening only:\r\n");
        for (uint32_t i = 0; i < sizeof(bauds) / sizeof(bauds[0]); i++)
        {
            uint32_t nmea, n = listen(bauds[i], &nmea);
            heard += n;
            tc_print("  "); tc_u32(bauds[i]);
            tc_print(" baud: "); tc_u32(n);
            tc_print(" bytes, "); tc_u32(nmea); tc_print(" GPS text lines\r\n");
        }

        bool ok = gps_init() == 0;
        tc_result(heard > 0, "bytes arrive from the GPS",
                  "silent: GPS TX -> UART" PORT_TEXT(PORT_GPS_UART) " RX, power, GND");
        tc_result(ok, "GPS accepted our set-up",
                  heard ? "it talks but does not hear us: UART" PORT_TEXT(PORT_GPS_UART) " TX -> GPS RX"
                        : "no answer");
        if (!ok)
            continue;

        for (uint32_t s = 0; s < 20U; s++)
        {
            uint32_t start = (uint32_t)hal_time_ms();
            while ((uint32_t)hal_time_ms() - start < 1000U)
                (void)gps_update();
            gps_data_t d;
            if (!gps_get_latest(&d) || !gps_alive((uint32_t)hal_time_ms()))
            {
                tc_print("  position messages stopped\r\n");
                break;
            }
            tc_print("  live at "); tc_u32(gps_baud());
            tc_print(" baud: fix "); tc_print(gps_fix_name(d.fix));
            tc_print(", satellites "); tc_u32(d.num_sv);
            tc_print("\r\n");
        }
    }
    return 0;
}
