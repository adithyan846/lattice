#include <string.h>

#include "uart_line.h"

void uart_line_reset(uart_line_t *line)
{
    line->data[0] = '\0';
    line->length = 0;
    line->overflow = 0;
}

int uart_line_push(uart_line_t *line, char byte, const char **completed)
{
    if (byte == '\r') {
        return 0;
    }

    if (byte == '\n') {
        if (line->overflow) {
            uart_line_reset(line);
            return 0;
        }
        line->data[line->length] = '\0';
        if (completed != NULL) {
            *completed = line->data;
        }
        line->length = 0;
        return 1;
    }

    if (line->overflow) {
        return 0;
    }

    if (line->length + 1 < UART_LINE_MAX) {
        line->data[line->length++] = byte;
    } else {
        line->overflow = 1;
    }
    return 0;
}

int uart_line_is_ping(const char *line)
{
    return line != NULL && strcmp(line, "PING") == 0;
}
