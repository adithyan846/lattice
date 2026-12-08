/*
 * imu_gyro_diag.c - find where the gyro spikes come from (board kept STILL).
 *
 * Use (replaces main.c for one test):
 *   cp app/src/main.c app/src/main.c.keep
 *   cp tests/imu_gyro_diag.c app/src/main.c
 *   make build && make flash      (read the console at 115200)
 *   cp app/src/main.c.keep app/src/main.c
 *
 * After imu_init() it records every gyro sample for 5 s (nothing printed while
 * recording), then prints:
 *   - per 100 ms window: samples and the largest |gyro| on any axis (mdps)
 *     -> a start-up transient shows as big values in the first windows only
 *   - every sample over 5 dps with its time and raw X/Y/Z
 *     -> a lone spike between quiet samples = a glitch, not real motion
 * Tilt does not matter; only movement does.
 */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "board.h"
#include "hal_uart.h"
#include "hal_timer.h"
#include "imu.h"

#define REC_MS        5000U
#define MAX_SAMPLES   9000U
#define SPIKE_MDPS    5000

static int16_t  gx[MAX_SAMPLES], gy[MAX_SAMPLES], gz[MAX_SAMPLES];
static uint16_t t_ms[MAX_SAMPLES];

static void pr(const char *s) { hal_uart_write(HAL_UART_0, (const uint8_t *)s, (uint32_t)strlen(s)); }
static void pr_i(int32_t v)
{
    char b[12]; int i = 0;
    uint32_t u = v < 0 ? (uint32_t)(-(int64_t)v) : (uint32_t)v;
    if (v < 0) pr("-");
    do { b[i++] = (char)('0' + u % 10U); u /= 10U; } while (u);
    while (i) hal_uart_write(HAL_UART_0, (const uint8_t *)&b[--i], 1);
}
static int32_t iabs(int32_t v) { return v < 0 ? -v : v; }
static int32_t mdps(int16_t raw) { return (int32_t)raw * 70; }   /* +/-2000 dps */

int main(void)
{
    board_init();
    hal_uart_config_t c = { .baud_rate = 115200, .data_bits = 8, .stop_bits = 1, .parity = false };
    hal_uart_init(HAL_UART_0, &c);

    pr("\r\n=== GYRO SPIKE DIAG (keep the board still) ===\r\n");
    uint32_t t_init = (uint32_t)hal_time_ms();
    int r = imu_init();
    uint32_t t0 = (uint32_t)hal_time_ms();
    pr("imu_init "); pr_i(r); pr(" ("); pr(imu_device_name()); pr("), took ");
    pr_i((int32_t)(t0 - t_init)); pr(" ms\r\n");
    if (r != 0) for (;;) { }

    uint32_t n = 0, errors = 0, nodata = 0;
    while ((uint32_t)hal_time_ms() - t0 < REC_MS && n < MAX_SAMPLES)
    {
        int u = imu_update();
        if (u < 0) { errors++; continue; }
        if (u > 0) { nodata++; continue; }
        imu_data_t d;
        if (!imu_get_latest(&d)) continue;
        gx[n] = d.gyro_raw[0]; gy[n] = d.gyro_raw[1]; gz[n] = d.gyro_raw[2];
        t_ms[n] = (uint16_t)((uint32_t)hal_time_ms() - t0);
        n++;
    }

    pr("samples "); pr_i((int32_t)n); pr("  bus errors "); pr_i((int32_t)errors);
    pr("  no-new-data polls "); pr_i((int32_t)nodata); pr("\r\n");

    pr("\r\nper 100 ms: window_start_ms samples max|gyro|_mdps\r\n");
    for (uint32_t w = 0; w < REC_MS; w += 100U)
    {
        int32_t mx = 0; uint32_t cnt = 0;
        for (uint32_t i = 0; i < n; i++)
        {
            if (t_ms[i] < w || t_ms[i] >= w + 100U) continue;
            cnt++;
            int32_t a = iabs(mdps(gx[i])), b = iabs(mdps(gy[i])), cc = iabs(mdps(gz[i]));
            if (a > mx) mx = a;
            if (b > mx) mx = b;
            if (cc > mx) mx = cc;
        }
        pr("  "); pr_i((int32_t)w); pr(" "); pr_i((int32_t)cnt); pr(" "); pr_i(mx); pr("\r\n");
    }

    pr("\r\nsamples over 5 dps: index t_ms rawX rawY rawZ  (prev / next rawX rawY rawZ)\r\n");
    uint32_t shown = 0;
    for (uint32_t i = 0; i < n && shown < 60U; i++)
    {
        if (iabs(mdps(gx[i])) < SPIKE_MDPS && iabs(mdps(gy[i])) < SPIKE_MDPS &&
            iabs(mdps(gz[i])) < SPIKE_MDPS)
            continue;
        shown++;
        pr("  "); pr_i((int32_t)i); pr(" "); pr_i(t_ms[i]); pr("  ");
        pr_i(gx[i]); pr(" "); pr_i(gy[i]); pr(" "); pr_i(gz[i]);
        if (i > 0)     { pr("   prev "); pr_i(gx[i-1]); pr(" "); pr_i(gy[i-1]); pr(" "); pr_i(gz[i-1]); }
        if (i + 1 < n) { pr("   next "); pr_i(gx[i+1]); pr(" "); pr_i(gy[i+1]); pr(" "); pr_i(gz[i+1]); }
        pr("\r\n");
    }
    pr("spike samples shown: "); pr_i((int32_t)shown); pr("\r\n=== done ===\r\n");
    for (;;) { }
}

void vApplicationMallocFailedHook(void) { for (;;); }
void vApplicationIdleHook(void) { }
void vApplicationTickHook(void) { }
