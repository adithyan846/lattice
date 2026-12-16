#include "config.h"
#include "uart.h"

#include "uart_line.h"
#include "vega_uart2_test.h"

#if VEGA_UART2_BAUD == 0
#error "VEGA_UART2_BAUD must be non-zero"
#endif

#if VEGA_UART2_CLOCK_HZ == 0
#error "VEGA_UART2_CLOCK_HZ must be non-zero"
#endif

static void uart_write_text(UC port, const char *text)
{
    char error = UART_NO_ERROR;

    while (*text != '\0') {
        uart_putchar(port, (UC)*text, &error);
        ++text;
    }
}

void vega_uart2_test_init(void)
{
    /*
     * Only UART2 is configured. UART0 is left as initialized by the
     * bootloader so the existing 115200 console continues to work.
     */
    uart_set_baud_rate(UART_2, VEGA_UART2_BAUD, VEGA_UART2_CLOCK_HZ);
    uart_write_text(UART_0, "VEGA UART2 test ready\r\n");
}

void vega_uart2_test_process_byte(char byte)
{
    static uart_line_t line;
    static int line_initialized = 0;
    const char *completed = 0;

    if (!line_initialized) {
        uart_line_reset(&line);
        line_initialized = 1;
    }

    if (uart_line_push(&line, byte, &completed) && uart_line_is_ping(completed)) {
        uart_write_text(UART_2, "AERIS_V3_READY\n");
    }
}

int main(void)
{
    vega_uart2_test_init();

    for (;;) {
        char error = UART_NO_ERROR;
        UC byte = uart_getchar(UART_2, &error);

        vega_uart2_test_process_byte((char)byte);
    }

    return 0;
}
