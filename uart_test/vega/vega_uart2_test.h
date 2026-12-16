#ifndef VEGA_UART2_TEST_H
#define VEGA_UART2_TEST_H

/* Override from the build command line if bench validation requires it. */
#ifndef VEGA_UART2_BAUD
#define VEGA_UART2_BAUD 115200UL
#endif

#ifndef VEGA_UART2_CLOCK_HZ
#define VEGA_UART2_CLOCK_HZ 100000000UL
#endif

void vega_uart2_test_init(void);
void vega_uart2_test_process_byte(char byte);

#endif /* VEGA_UART2_TEST_H */
