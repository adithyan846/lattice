/***********************************************************************************
 * FILE ID         : ibus_rc.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Dummy standalone test for the FlySky iBUS receiver driver.
 *
 * Direct translation of the Arduino IBusBM reference sketch, using the Lattice
 * HAL instead of Arduino Serial:
 *
 *     IBusBM IBus;                         ->  (devices/ibus/ibus.c)
 *     Serial.begin(115200);               ->  VEGA SDK printf on UART0 console
 *     IBus.begin(Serial1);                ->  ibus_init(HAL_UART_1)
 *     rc[i] = IBus.readChannel(i);        ->  ibus_read_channel(i)
 *     delay(50);                          ->  hal_timer_delay_ms(50)
 *
 * The Arduino library decodes frames from a background UART interrupt; here the
 * parser is pumped explicitly by calling ibus_update() each loop.
 *
 * Build: compile this instead of app/src/main.c + app/src/orchestrator.c, with
 *        devices/ibus/ibus.c and the HAL/platform sources.
 *
 *   >>> This only prints channels; it drives no motors. <<<
 ***********************************************************************************/

#include <stdint.h>

#include "stdlib.h"          /* VEGA SDK printf (same as the other tests) */

#include "ibus.h"
#include "hal_timer.h"

int main(void)
{
    int rc[6] = { 0 };

    printf("\r\nFlySky iBUS RC Receiver Test\r\n");

    /* Initialise iBUS on UART1 (the console stays on UART0). */
    int ret = ibus_init(HAL_UART_1);

    if (ret != IBUS_OK)
    {
        /* On the current THEJAS32 platform, hal_uart_init() only supports
         * UART0, so UART1 returns an error here.  The receiver needs a
         * non-blocking UART1 receive path added to platform/thejas32/uart.c. */
        printf("ibus_init(UART1) failed: %d\r\n", ret);
        printf("(platform UART1 RX not implemented yet)\r\n");
    }
    else
    {
        printf("iBUS receiver started on UART1\r\n");
    }

    for (;;)
    {
        /* Pump the parser: drain the UART and decode any complete frames. */
        ibus_update();

        /* Read the first 6 channels, like the reference sketch. */
        for (int i = 0; i < 6; i++)
            rc[i] = (int)ibus_read_channel((uint8_t)i);

        printf("CH1 Roll: %d", rc[0]);
        printf(" | CH2 Pitch: %d", rc[1]);
        printf(" | CH3 Throttle: %d", rc[2]);
        printf(" | CH4 Yaw: %d", rc[3]);
        printf(" | CH5 AUX1: %d", rc[4]);
        printf(" | CH6 AUX2: %d", rc[5]);

        if (!ibus_link_ok((uint32_t)hal_time_ms()))
            printf("   [no link]");

        printf("\r\n");

        hal_timer_delay_ms(50);
    }

    return 0;
}
