#include <stdio.h>
#include <string.h>

#include "line_framer.h"

static int failures = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++failures;                                                      \
        }                                                                    \
    } while (0)

static void test_fragmented_crlf(void)
{
    line_framer_t framer;
    const char *out = NULL;

    line_framer_reset(&framer);
    CHECK(line_framer_push(&framer, 'A', &out) == 0);
    CHECK(line_framer_push(&framer, 'E', &out) == 0);
    CHECK(line_framer_push(&framer, 'R', &out) == 0);
    CHECK(line_framer_push(&framer, 'I', &out) == 0);
    CHECK(line_framer_push(&framer, 'S', &out) == 0);
    CHECK(line_framer_push(&framer, '_', &out) == 0);
    CHECK(line_framer_push(&framer, '\r', &out) == 0);
    CHECK(line_framer_push(&framer, '\n', &out) == 1);
    CHECK(out != NULL && strcmp(out, "AERIS_") == 0);
}

static void test_multiple_responses_in_one_stream(void)
{
    line_framer_t framer;
    const char *out = NULL;
    const char *stream = "AERIS_V3_READY\r\nAERIS_V3_READY\n";
    const char *p;
    int count = 0;

    line_framer_reset(&framer);
    for (p = stream; *p != '\0'; ++p) {
        if (line_framer_push(&framer, *p, &out)) {
            CHECK(out != NULL && strcmp(out, "AERIS_V3_READY") == 0);
            ++count;
        }
    }
    CHECK(count == 2);
}

static void test_partial_line_survives_until_newline(void)
{
    line_framer_t framer;
    const char *out = NULL;

    line_framer_reset(&framer);
    CHECK(line_framer_push(&framer, 'A', &out) == 0);
    CHECK(line_framer_push(&framer, 'B', &out) == 0);
    CHECK(line_framer_push(&framer, '\n', &out) == 1);
    CHECK(out != NULL && strcmp(out, "AB") == 0);
}

static void test_overlong_input_recovers_at_next_newline(void)
{
    line_framer_t framer;
    const char *out = NULL;
    int i;

    line_framer_reset(&framer);
    for (i = 0; i < LINE_FRAMER_MAX + 5; ++i) {
        CHECK(line_framer_push(&framer, 'Z', &out) == 0);
    }
    CHECK(line_framer_push(&framer, '\n', &out) == 0);
    CHECK(line_framer_push(&framer, 'O', &out) == 0);
    CHECK(line_framer_push(&framer, 'K', &out) == 0);
    CHECK(line_framer_push(&framer, '\n', &out) == 1);
    CHECK(out != NULL && strcmp(out, "OK") == 0);
}

static void test_max_length_line_accepted(void)
{
    line_framer_t framer;
    const char *out = NULL;
    int i;

    line_framer_reset(&framer);
    for (i = 0; i < LINE_FRAMER_MAX - 1; ++i) {
        CHECK(line_framer_push(&framer, 'Q', &out) == 0);
    }
    CHECK(line_framer_push(&framer, '\n', &out) == 1);
    CHECK(out != NULL && strlen(out) == LINE_FRAMER_MAX - 1);
}

int main(void)
{
    test_fragmented_crlf();
    test_multiple_responses_in_one_stream();
    test_partial_line_survives_until_newline();
    test_overlong_input_recovers_at_next_newline();
    test_max_length_line_accepted();

    if (failures != 0) {
        fprintf(stderr, "%d check(s) failed\n", failures);
        return 1;
    }
    printf("ESP32 line_framer tests: all checks passed\n");
    return 0;
}
