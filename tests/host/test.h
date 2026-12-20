/***********************************************************************************
 * FILE ID         : test.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Minimal host unit-test helpers (no external framework).
 *
 * Each test file is its own program (the firmware modules keep static state),
 * built and run by `make test-host`.  A failed CHECK prints file:line and the
 * expression and the program exits non-zero at the end.
 ***********************************************************************************/
#ifndef LATTICE_TEST_H
#define LATTICE_TEST_H

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

static int t_failed;
static int t_checks;
static const char *t_current = "";

#define CHECK(cond)                                                            \
    do {                                                                       \
        t_checks++;                                                            \
        if (!(cond)) {                                                         \
            t_failed++;                                                        \
            printf("  FAIL %s:%d [%s] %s\n", __FILE__, __LINE__, t_current,    \
                   #cond);                                                     \
        }                                                                      \
    } while (0)

#define CHECK_EQ(a, b)                                                         \
    do {                                                                       \
        long long _a = (long long)(a), _b = (long long)(b);                    \
        t_checks++;                                                            \
        if (_a != _b) {                                                        \
            t_failed++;                                                        \
            printf("  FAIL %s:%d [%s] %s == %s  (%lld != %lld)\n", __FILE__,   \
                   __LINE__, t_current, #a, #b, _a, _b);                       \
        }                                                                      \
    } while (0)

#define RUN(fn)                                                                \
    do {                                                                       \
        int _before = t_failed;                                                \
        t_current = #fn;                                                       \
        fn();                                                                  \
        printf("%s %s\n", t_failed == _before ? "  ok  " : "  FAIL", #fn);     \
    } while (0)

#define TEST_MAIN_END()                                                        \
    do {                                                                       \
        printf("%s: %d checks, %d failed\n", __FILE__, t_checks, t_failed);    \
        return t_failed ? 1 : 0;                                               \
    } while (0)

#endif
