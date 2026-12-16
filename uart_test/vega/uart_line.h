#ifndef UART_LINE_H
#define UART_LINE_H

#include <stddef.h>

/* Maximum line buffer size including the terminating NUL. */
#define UART_LINE_MAX 32

typedef struct {
    char data[UART_LINE_MAX];
    size_t length;
    int overflow;
} uart_line_t;

void uart_line_reset(uart_line_t *line);

/*
 * Feed one received byte.
 * Returns 1 when a complete, non-overflow line is available and stores its
 * pointer in *completed (valid until the next reset or push). Returns 0
 * otherwise. '\r' is ignored; '\n' terminates the line. Overlong lines are
 * discarded until the next '\n'.
 */
int uart_line_push(uart_line_t *line, char byte, const char **completed);

/* Returns 1 only for an exact "PING" command. */
int uart_line_is_ping(const char *line);

#endif /* UART_LINE_H */
