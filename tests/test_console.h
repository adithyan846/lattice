/***********************************************************************************
 * FILE ID         : test_console.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Console helpers shared by the hardware test programs in tests/
 *                   (header only: a test build compiles one tests/<name>.c).
 *
 * Prints go through the Lattice UART HAL on UART0 at 115200 (the BSP printf
 * uses a wrong baud divisor on ARIES v3).  Results are printed as
 *     [PASS] what was checked
 *     [FAIL] what was checked  -> what to look at
 * and a summary line at the end, so a run can be read in `make monitor`.
 ***********************************************************************************/
#ifndef LATTICE_TEST_CONSOLE_H
#define LATTICE_TEST_CONSOLE_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "hal_uart.h"
#include "hal_timer.h"

static uint32_t tc_pass, tc_fail;

static inline void tc_init(void)
{
    hal_uart_config_t cfg = { .baud_rate = 115200, .data_bits = 8, .stop_bits = 1, .parity = false };
    (void)hal_uart_init(HAL_UART_0, &cfg);
}

static inline void tc_print(const char *s)
{
    (void)hal_uart_write(HAL_UART_0, (const uint8_t *)s, (uint32_t)strlen(s));
}

static inline void tc_u32(uint32_t v)
{
    char b[11];
    int i = 10;
    b[i] = '\0';
    do { b[--i] = (char)('0' + v % 10U); v /= 10U; } while (v != 0U);
    tc_print(&b[i]);
}

static inline void tc_i32(int32_t v)
{
    if (v < 0) { tc_print("-"); tc_u32((uint32_t)(-(v + 1)) + 1U); }
    else tc_u32((uint32_t)v);
}

static inline void tc_hex(uint32_t v, int digits)
{
    char b[9];
    for (int i = digits - 1; i >= 0; i--) { b[i] = "0123456789ABCDEF"[v & 0xFU]; v >>= 4; }
    b[digits] = '\0';
    tc_print(b);
}

static inline void tc_result(bool ok, const char *what, const char *hint)
{
    tc_print(ok ? "  [PASS] " : "  [FAIL] ");
    tc_print(what);
    if (!ok && hint != NULL) { tc_print("  -> "); tc_print(hint); }
    tc_print("\r\n");
    if (ok) tc_pass++; else tc_fail++;
}

static inline void tc_summary(const char *name)
{
    tc_print("\r\n==== ");
    tc_print(name);
    tc_print(": ");
    tc_u32(tc_pass);
    tc_print(" passed, ");
    tc_u32(tc_fail);
    tc_print(tc_fail ? " FAILED ====\r\n" : " failed - ALL PASS ====\r\n");
}

/* Wait for the user to type `want` on the USB console (any case).  Returns
 * false after timeout_ms (0 = wait forever). */
static inline bool tc_wait_key(char want, uint32_t timeout_ms)
{
    uint32_t t0 = (uint32_t)hal_time_ms();
    for (;;)
    {
        uint8_t c;
        if (hal_uart_read(HAL_UART_0, &c, 1, 0) == 1 &&
            (c == (uint8_t)want || c == (uint8_t)(want ^ 0x20)))
            return true;
        if (timeout_ms && (uint32_t)hal_time_ms() - t0 >= timeout_ms)
            return false;
    }
}

#endif
