#include <stdio.h>
#include <string.h>

#include "uart_line.h"

static int failures = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++failures;                                                      \
        }                                                                    \
    } while (0)

static int feed_text(uart_line_t *line, const char *text, const char **completed)
{
    int complete = 0;
    const char *p;

    for (p = text; *p != '\0'; ++p) {
        complete = uart_line_push(line, *p, completed);
    }
    return complete;
}

static void test_fragmented_crlf_ping(void)
{
    uart_line_t line;
    const char *out = NULL;

    uart_line_reset(&line);
    CHECK(uart_line_push(&line, 'P', &out) == 0);
    CHECK(uart_line_push(&line, 'I', &out) == 0);
    CHECK(uart_line_push(&line, 'N', &out) == 0);
    CHECK(uart_line_push(&line, 'G', &out) == 0);
    CHECK(uart_line_push(&line, '\r', &out) == 0);
    CHECK(uart_line_push(&line, '\n', &out) == 1);
    CHECK(out != NULL);
    CHECK(strcmp(out, "PING") == 0);
    CHECK(uart_line_is_ping(out) == 1);
}

static void test_command_matching(void)
{
    uart_line_t line;
    const char *out = NULL;

    uart_line_reset(&line);
    CHECK(feed_text(&line, "pong\n", &out) == 1);
    CHECK(out != NULL && strcmp(out, "pong") == 0);
    CHECK(uart_line_is_ping(out) == 0);

    CHECK(feed_text(&line, "\n", &out) == 1);
    CHECK(out != NULL && strcmp(out, "") == 0);
    CHECK(uart_line_is_ping(out) == 0);

    CHECK(uart_line_is_ping("PING ") == 0);
    CHECK(uart_line_is_ping(NULL) == 0);
}

static void test_sequential_lines(void)
{
    uart_line_t line;
    const char *out = NULL;
    const char *text = "PING\r\nJUNK\nPING\n";
    const char *p;
    int complete_count = 0;
    int ping_count = 0;

    uart_line_reset(&line);
    for (p = text; *p != '\0'; ++p) {
        if (uart_line_push(&line, *p, &out)) {
            ++complete_count;
            if (uart_line_is_ping(out)) {
                ++ping_count;
            }
        }
    }
    CHECK(complete_count == 3);
    CHECK(ping_count == 2);
}

static void test_overlong_line_discarded_until_newline(void)
{
    uart_line_t line;
    const char *out = NULL;
    int i;

    uart_line_reset(&line);
    for (i = 0; i < UART_LINE_MAX + 5; ++i) {
        CHECK(uart_line_push(&line, 'A', &out) == 0);
    }
    CHECK(uart_line_push(&line, '\n', &out) == 0);
    CHECK(feed_text(&line, "PING\n", &out) == 1);
    CHECK(out != NULL && strcmp(out, "PING") == 0);
}

static void test_max_length_line_accepted(void)
{
    uart_line_t line;
    const char *out = NULL;
    int i;

    uart_line_reset(&line);
    for (i = 0; i < UART_LINE_MAX - 1; ++i) {
        CHECK(uart_line_push(&line, 'x', &out) == 0);
    }
    CHECK(uart_line_push(&line, '\n', &out) == 1);
    CHECK(out != NULL && strlen(out) == UART_LINE_MAX - 1);
}

static void test_reset_discards_partial(void)
{
    uart_line_t line;
    const char *out = NULL;

    uart_line_reset(&line);
    CHECK(feed_text(&line, "PIN", &out) == 0);
    uart_line_reset(&line);
    CHECK(feed_text(&line, "PING\n", &out) == 1);
    CHECK(out != NULL && strcmp(out, "PING") == 0);
}

int main(void)
{
    test_fragmented_crlf_ping();
    test_command_matching();
    test_sequential_lines();
    test_overlong_line_discarded_until_newline();
    test_max_length_line_accepted();
    test_reset_discards_partial();

    if (failures != 0) {
        fprintf(stderr, "%d check(s) failed\n", failures);
        return 1;
    }
    printf("VEGA uart_line tests: all checks passed\n");
    return 0;
}
