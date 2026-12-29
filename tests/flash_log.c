/***********************************************************************************
 * FILE ID         : flash_log.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Flight log in the boot flash: timing at 500 Hz, sensors unaffected, power cut, USB download
 *
 * Runs app/src/flog.c on the board without flight control.  The ESC outputs are
 * never started and no motor can turn; still, take the props off and leave the
 * battery unplugged.  Before it, run on the FLIGHT firmware (read-only):
 *     python3 tools/flog_tool.py check --bin build/firmware.bin
 * and go on only if the RESULT line says "as expected".
 *
 * Run:  make flash TEST=flash_log   then   picocom -b 115200 /dev/ttyUSB0
 * Keys: L  10 s of sensors alone, then 20 s with logging: compares the two
 *       E  erase all logs
 *       S  state
 * Close picocom, then:  python3 tools/flog_tool.py list / download
 * (the roll, sticks and motors are 0 here: flight control is not running).
 *
 * Writes only to 0x080000-0x1FDFFF.  Pulling the USB cable during L is part of
 * the test; do not pull it while `make flash` runs.
 ***********************************************************************************/
#include "test_console.h"
#include "barometer.h"
#include "board.h"
#include "flog.h"
#include "imu.h"
#include "tune_link.h"

#define PERIOD_US   2000U       /* the 500 Hz flight loop */

typedef struct
{
    uint32_t imu_samples, imu_errors, baro_samples, baro_errors;
    uint32_t flog_us_max, late_us_max;
} run_t;

static bool g_imu, g_baro;

static void loop_for(uint32_t seconds, run_t *r)
{
    memset(r, 0, sizeof(*r));
    uint32_t next = hal_time_us() + PERIOD_US;
    for (uint32_t i = 0; i < seconds * 500U; i++)
    {
        while ((int32_t)(hal_time_us() - next) < 0) { }
        uint32_t late = hal_time_us() - next;
        if (late > r->late_us_max) r->late_us_max = late;
        next += PERIOD_US;

        if (g_imu)
        {
            int ret = imu_update();
            if (ret == 0) r->imu_samples++;
            if (ret < 0)  r->imu_errors++;
        }
        if (g_baro && i % 5U == 0U)
        {
            int ret = barometer_poll();
            if (ret == 0) r->baro_samples++;
            if (ret < 0)  r->baro_errors++;
        }
        uint32_t t0 = hal_time_us();
        flog_service();
        uint32_t took = hal_time_us() - t0;
        if (took > r->flog_us_max) r->flog_us_max = took;
    }
}

static void print_run(const char *name, const run_t *r)
{
    tc_print(name);
    tc_print(" IMU ");           tc_u32(r->imu_samples);
    tc_print(" (errors ");       tc_u32(r->imu_errors);
    tc_print("), baro ");        tc_u32(r->baro_samples);
    tc_print(" (errors ");       tc_u32(r->baro_errors);
    tc_print("), longest flog_service ");  tc_u32(r->flog_us_max);
    tc_print(" us, latest tick "); tc_u32(r->late_us_max);
    tc_print(" us\r\n");
}

static void print_state(void)
{
    static const char *const name[] = { "OFF", "READY", "RECORDING", "FULL", "FAILED", "ERASING" };
    flog_status_t s;
    flog_get_status(&s);
    tc_print("  state ");        tc_print(name[s.state]);
    tc_print(", error ");        tc_i32(s.last_error);
    tc_print(", newest log ");   tc_u32(s.log_number);
    tc_print(", free ");         tc_u32(s.free_bytes / 1024U);
    tc_print(" KB, written ");   tc_u32(s.records);
    tc_print(", dropped ");      tc_u32(s.dropped);
    tc_print("\r\n");
}

static void test_log(void)
{
    run_t alone, logging, tail;
    flog_status_t before, after;
    flog_get_status(&before);
    if (before.state != FLOG_READY)
    {
        print_state();
        tc_print("  not ready: E erases all logs\r\n");
        return;
    }
    tc_print("  10 s of sensors alone, then 20 s with logging\r\n");
    loop_for(10, &alone);
    flog_bench_record(true);
    loop_for(20, &logging);
    flog_bench_record(false);
    loop_for(4, &tail);
    flog_get_status(&after);
    print_run("  alone:  ", &alone);
    print_run("  logging:", &logging);

    tc_result(after.state == FLOG_READY && after.records - before.records >= 1100U &&
              after.dropped == before.dropped, "about 1150 records written, none dropped", "see the state line");
    tc_result(logging.flog_us_max <= 1000U, "flog_service() stays under half a tick (1000 us)",
              "do not connect it to the flight loop; send the numbers");
    tc_result(logging.late_us_max < PERIOD_US, "no 2 ms tick missed", "loop held up");
    tc_result(logging.imu_errors <= alone.imu_errors && logging.baro_errors <= alone.baro_errors &&
              logging.imu_samples + 20U >= 2U * alone.imu_samples,
              "IMU and barometer read as well as without logging", "do they share something with the flash?");
    print_state();
}

static void test_erase(void)
{
    if (!flog_erase_all())
    {
        tc_print("  refused in this state\r\n");
        print_state();
        return;
    }
    tc_print("  erasing (about 40 s)\r\n");
    uint32_t t0 = (uint32_t)hal_time_ms(), next = hal_time_us();
    flog_status_t s;
    do
    {
        next += PERIOD_US;
        while ((int32_t)(hal_time_us() - next) < 0) { }
        flog_service();
        flog_get_status(&s);
    } while (s.state == FLOG_ERASING && (uint32_t)hal_time_ms() - t0 < 300000U);
    tc_print("  took "); tc_u32(((uint32_t)hal_time_ms() - t0) / 1000U); tc_print(" s\r\n");
    tc_result(s.state == FLOG_READY && s.free_bytes == BOARD_FLASH_LOG_SIZE, "all logs erased", "see the state line");
    print_state();
}

int main(void)
{
    tc_init();
    hal_timer_delay_ms(500);
    tc_print("\r\n==== Lattice hardware test: flight log in the boot flash ====\r\n");
    tc_result(board_init() == 0, "board", NULL);
    g_imu = imu_init() == 0;
    g_baro = barometer_init() == 0 && barometer_start_continuous() == 0;
    tc_result(g_imu, "IMU found", "the sensor comparison needs it");
    tc_result(g_baro, "barometer found", "the sensor comparison needs it");

    uint32_t t0 = hal_time_us();
    flog_init();
    t0 = hal_time_us() - t0;
    flog_status_t s;
    flog_get_status(&s);
    tc_result(s.state == FLOG_READY || s.state == FLOG_FULL, "flash chip is the 2 MB AT25SF161, log area read",
              "error -19: another chip, -110: no answer");
    tc_print("  flog_init took "); tc_u32(t0 / 1000U); tc_print(" ms\r\n");
    print_state();
    tc_print("Keys: L log, E erase, S state.  Or close this and use tools/flog_tool.py\r\n");

    tune_link_init();
    for (;;)
    {
        uint8_t c;
        tune_link_service();
        if (hal_uart_read(HAL_UART_0, &c, 1, 0) != 1 || tune_link_feed_usb(c))
            continue;
        if (c == 'l' || c == 'L') test_log();
        if (c == 'e' || c == 'E') test_erase();
        if (c == 's' || c == 'S') print_state();
    }
    return 0;
}
