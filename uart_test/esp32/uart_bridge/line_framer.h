#ifndef LINE_FRAMER_H
#define LINE_FRAMER_H

#include <stddef.h>

/* Maximum line buffer size including the terminating NUL. */
#define LINE_FRAMER_MAX 128

typedef struct {
    char data[LINE_FRAMER_MAX];
    size_t length;
    int overflow;
} line_framer_t;

static inline void line_framer_reset(line_framer_t *framer)
{
    framer->data[0] = '\0';
    framer->length = 0;
    framer->overflow = 0;
}

/*
 * Feed one received byte.
 * Returns 1 when a complete, non-overflow line is available and stores its
 * pointer in *completed (valid until the next reset or push). Returns 0
 * otherwise. '\r' is ignored; '\n' terminates the line. Overlong lines are
 * discarded until the next '\n'.
 */
static inline int line_framer_push(line_framer_t *framer, char byte,
                                   const char **completed)
{
    if (byte == '\r') {
        return 0;
    }

    if (byte == '\n') {
        if (framer->overflow) {
            line_framer_reset(framer);
            return 0;
        }
        framer->data[framer->length] = '\0';
        if (completed != NULL) {
            *completed = framer->data;
        }
        framer->length = 0;
        return 1;
    }

    if (framer->overflow) {
        return 0;
    }

    if (framer->length + 1 < LINE_FRAMER_MAX) {
        framer->data[framer->length++] = byte;
    } else {
        framer->overflow = 1;
    }
    return 0;
}

#endif /* LINE_FRAMER_H */
