/*
 * rc_baud_diag.c - what really arrives on UART1 (iBUS receiver), per divisor.
 *
 * Use (replaces main.c for one test):
 *   cp app/src/main.c app/src/main.c.keep
 *   cp tests/rc_baud_diag.c app/src/main.c
 *   make build && make flash      (read the console at 115200)
 *   cp app/src/main.c.keep app/src/main.c
 *
 * For each divisor it polls UART1 flat out for 1 s (no printing while
 * sampling), then reports: bytes, line errors (overrun/parity/framing/break),
 * how many 0x20 0x40 frame headers were seen and how many full frames had a
 * valid checksum.  The divisor that gives ~140 good frames/s is the right one.
 * It also reads back UART0's divisor (the console the bootloader set up),
 * which shows the real UART clock.
 */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "board.h"
#include "hal_uart.h"
#include "hal_timer.h"
#include "config.h"
#include "uart.h"

static void pr(const char *s) { hal_uart_write(HAL_UART_0, (const uint8_t *)s, (uint32_t)strlen(s)); }
static void pr_u(uint32_t v)
{
    char b[11]; int i = 0;
    do { b[i++] = (char)('0' + v % 10U); v /= 10U; } while (v);
    while (i) hal_uart_write(HAL_UART_0, (const uint8_t *)&b[--i], 1);
}
static void pr_h(uint8_t v)
{
    static const char h[] = "0123456789ABCDEF";
    char t[3] = { h[v >> 4], h[v & 15], ' ' };
    hal_uart_write(HAL_UART_0, (const uint8_t *)t, 3);
}

static uint8_t buf[4096];

static void set_div(uint32_t div)
{
    volatile UART_REG_TYPE *u = &UartReg(1);
    u->UART_LCR = 0x83;
    u->UART_DR  = div & 0xFF;
    u->UART_IE  = (div >> 8) & 0xFF;
    u->UART_LCR = 0x03;
    u->UART_IE  = 0;
    u->UART_IIR_FCR = 0;
    __asm__ __volatile__ ("fence");
    for (int i = 0; i < 64 && (u->UART_LSR & 1); i++) (void)u->UART_DR;
}

/* Raw timer read: no UART pump here, we poll the register ourselves. */
#define TMR2 (*(volatile uint32_t *)(TIMER_BASE_ADDRESS + 40 + 4))   /* TIMER_2 CurrentValue */

static void sample(uint32_t div)
{
    volatile UART_REG_TYPE *u = &UartReg(1);
    set_div(div);

    uint32_t n = 0, errs = 0, ovr = 0, frm = 0, brk = 0;
    uint32_t t0 = TMR2;                         /* counts DOWN at 100 MHz */
    while ((uint32_t)(t0 - TMR2) < 100000000U)  /* 1 s */
    {
        uint32_t lsr = u->UART_LSR;
        if (lsr & 0x02) ovr++;
        if (lsr & 0x08) frm++;
        if (lsr & 0x10) brk++;
        if (lsr & 0x01)
        {
            uint8_t b = (uint8_t)u->UART_DR;
            if (lsr & 0x0E) errs++;
            if (n < sizeof(buf)) buf[n] = b;
            n++;
        }
    }

    uint32_t hdr = 0, good = 0, m = n < sizeof(buf) ? n : sizeof(buf);
    for (uint32_t i = 0; i + 1 < m; i++)
    {
        if (buf[i] != 0x20 || buf[i + 1] != 0x40) continue;
        hdr++;
        if (i + 32 > m) continue;
        uint16_t s = 0xFFFF;
        for (uint32_t k = 0; k < 30; k++) s = (uint16_t)(s - buf[i + k]);
        if (s == (uint16_t)(buf[i + 30] | (buf[i + 31] << 8))) good++;
    }

    pr("div "); pr_u(div);
    pr(" (~"); pr_u(100000000U / (16U * div)); pr(" baud @100MHz): bytes="); pr_u(n);
    pr(" err="); pr_u(errs); pr(" ovr="); pr_u(ovr); pr(" frm="); pr_u(frm); pr(" brk="); pr_u(brk);
    pr(" hdr="); pr_u(hdr); pr(" GOOD="); pr_u(good); pr("\r\n   first: ");
    for (uint32_t i = 0; i < m && i < 24; i++) pr_h(buf[i]);
    pr("\r\n");
    if (good)
    {
        for (uint32_t i = 0; i + 32 <= m; i++)
            if (buf[i] == 0x20 && buf[i + 1] == 0x40)
            {
                pr("   channels: ");
                for (int c = 0; c < 6; c++) { pr_u(buf[i + 2 + 2 * c] | (buf[i + 3 + 2 * c] << 8)); pr(" "); }
                pr("\r\n");
                break;
            }
    }
}

int main(void)
{
    board_init();
    (void)hal_time_us();                        /* starts the TIMER_2 timebase */
    hal_uart_config_t c = { .baud_rate = 115200, .data_bits = 8, .stop_bits = 1, .parity = false };
    hal_uart_init(HAL_UART_0, &c);
    hal_uart_init(HAL_UART_1, &c);

    pr("\r\n=== RC BAUD DIAG (UART1) ===\r\n");

    /* UART0 divisor, read only if LCR reads back as plain 8N1. */
    volatile UART_REG_TYPE *u0 = &UartReg(0);
    while ((u0->UART_LSR & 0x40) == 0) { }      /* TX fully idle */
    uint32_t lcr0 = u0->UART_LCR & 0xFF;
    if (lcr0 == 0x03)
    {
        u0->UART_LCR = 0x83;
        uint32_t d = (u0->UART_DR & 0xFF) | ((u0->UART_IE & 0xFF) << 8);
        u0->UART_LCR = 0x03;
        __asm__ __volatile__ ("fence");
        pr("UART0 (console) divisor = "); pr_u(d); pr("\r\n");
    }
    else
    {
        pr("UART0 LCR reads 0x"); pr_h((uint8_t)lcr0); pr("- divisor not read\r\n");
    }

    static const uint32_t divs[] = { 54, 14, 13, 27, 55, 53 };
    for (;;)
    {
        for (unsigned i = 0; i < sizeof(divs) / sizeof(divs[0]); i++)
            sample(divs[i]);
        pr("---\r\n");
    }
}

void vApplicationMallocFailedHook(void) { for (;;); }
void vApplicationIdleHook(void) { }
void vApplicationTickHook(void) { }
