/***********************************************************************************
 * FILE ID         : test_flog.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of app/src/flog.c: format, 10 minutes, full log,
 *                   flash faults, erase rules and power cuts, on a fake flash
 *                   whose commands take time and can be cut half way.
 *
 * test_flog --image FILE writes a flash image for test_flog_tool.py instead.
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "flog.h"
#include "events.h"
#include "orchestrator.h"
#include "ibus.h"
#include "imu.h"
#include "board.h"
#include "hal_errno.h"
#include "hal_flash.h"
#include "hal_timer.h"

#define TICK_US     2000U
#define SECTOR      HAL_FLASH_SECTOR_SIZE
#define MAX_LOGS    16U

/* ---- the flight stack, as seen by flog.c ---- */
static orchestrator_state_t s_state;
static orchestrator_status_t s_st;
static orchestrator_tuning_t s_tu;
static imu_data_t s_imu;
static uint16_t s_ch[14];
static uint64_t s_us;

bool orchestrator_is_armed(void)    { return s_state == ORCH_STATE_ARMED; }
bool orchestrator_is_airborne(void) { return orchestrator_is_armed(); }
void orchestrator_get_status(orchestrator_status_t *st) { *st = s_st; st->state = s_state; }
void orchestrator_get_tuning(orchestrator_tuning_t *t)  { *t = s_tu; }
bool imu_get_latest(imu_data_t *d)          { *d = s_imu; return true; }
uint16_t ibus_read_channel(uint8_t ch)      { return s_ch[ch]; }

static void flight_values(void)
{
    memset(&s_st, 0, sizeof(s_st));
    memset(&s_tu, 0, sizeof(s_tu));
    memset(&s_imu, 0, sizeof(s_imu));
    s_st.rc_ok = s_st.baro_ok = s_st.imu_ok = true;
    s_st.roll_deg = F16(-12.5);
    s_st.pitch_deg = F16(3.25);
    s_st.altitude_cm = 91234;               /* above sea level: does not fit 16 bits */
    s_tu.gyro[0] = F16(100.5); s_tu.gyro[1] = F16(-20.0); s_tu.gyro[2] = F16(0.3);
    s_imu.accel_mg[0] = 15; s_imu.accel_mg[1] = -250; s_imu.accel_mg[2] = -1003;
    s_ch[IBUS_CH_ROLL] = 1501; s_ch[IBUS_CH_PITCH] = 1400;
    s_ch[IBUS_CH_THROTTLE] = 1650; s_ch[IBUS_CH_YAW] = 2000;
    for (int m = 0; m < 4; m++)
        s_st.applied_us[m] = (uint16_t)(1100 + 200 * m);
}

/* One main-loop pass.  flog_service() must not wait: the fake clock stands
 * still during the call, so any wait for the chip would never end, and a wait
 * by delay would move the clock. */
static bool s_waited, s_two_commands, s_erased_armed;

static void pass(void)
{
    uint32_t p = fake_flog_programs(), e = fake_flog_erases();
    s_us += TICK_US;
    fake_time_set_us(s_us);
    flog_service();
    if (hal_time_us() != (uint32_t)s_us)
        s_waited = true;
    if (fake_flog_programs() - p + fake_flog_erases() - e > 1U)
        s_two_commands = true;
    if (s_state == ORCH_STATE_ARMED && fake_flog_erases() != e)
        s_erased_armed = true;
}

static void run_ms(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += TICK_US / 1000U)
        pass();
}

static flog_status_t status(void)
{
    flog_status_t st;
    flog_get_status(&st);
    return st;
}

static uint8_t g_before[FAKE_FLASH_SIZE];

/* Firmware, bootloader and parameters: compared after every test. */
static void setup(void)
{
    fake_flash_reset();
    for (uint32_t i = BOARD_FLASH_WRITE_START; i < BOARD_FLASH_WRITE_END; i++)
        fake_flash_mem()[i] = (uint8_t)(i * 13U);
    memcpy(g_before, fake_flash_mem(), sizeof(g_before));
    flight_values();
    s_state = ORCH_STATE_DISARMED;
    s_waited = s_two_commands = s_erased_armed = false;
    flog_init();
}

static void check_rules(void)
{
    CHECK(memcmp(g_before, fake_flash_mem(), BOARD_FLASH_LOG_START) == 0);
    CHECK(memcmp(g_before + BOARD_FLASH_LOG_END, fake_flash_mem() + BOARD_FLASH_LOG_END,
                 FAKE_FLASH_SIZE - BOARD_FLASH_LOG_END) == 0);
    CHECK_EQ(fake_flog_refused(), 0);
    CHECK_EQ(fake_flog_while_busy(), 0);
    CHECK_EQ(fake_flash_writes_outside_window(), 0);
    CHECK(!s_waited);
    CHECK(!s_two_commands);
    CHECK(!s_erased_armed);
}

static void reboot(void)
{
    fake_flog_power_on();
    s_state = ORCH_STATE_DISARMED;
    flog_init();
}

static void fly_ms(uint32_t ms)
{
    s_state = ORCH_STATE_ARMED;
    run_ms(ms);
    s_state = ORCH_STATE_DISARMED;
    run_ms(4000);
}

/* ---- a small independent reader ---- */
static uint32_t rd(const uint8_t *p, int n)
{
    uint32_t v = 0;
    while (n--) v = (v << 8) | p[n];
    return v;
}

static uint16_t crc(const uint8_t *p, uint32_t n)
{
    uint32_t c = 0xFFFF;
    for (uint32_t i = 0; i < n * 8U; i++)
    {
        uint32_t bit = (p[i / 8U] >> (7U - i % 8U)) & 1U;
        c = ((c << 1) ^ ((((c >> 15) & 1U) ^ bit) ? 0x1021U : 0U)) & 0xFFFFU;
    }
    return (uint16_t)c;
}

typedef struct { uint32_t number, samples, events, bad, first_sector; const uint8_t *first_sample; } log_t;

static uint32_t read_logs(log_t *logs)
{
    const uint8_t *area = fake_flash_mem() + BOARD_FLASH_LOG_START;
    uint32_t count = 0;
    memset(logs, 0, sizeof(log_t) * MAX_LOGS);
    for (uint32_t off = 0; off < BOARD_FLASH_LOG_SIZE; off += HAL_FLASH_PAGE_SIZE)
    {
        const uint8_t *h = area + off;
        if (rd(h, 2) != 0x314CU || rd(h + 14, 2) != crc(h, 14))
            continue;
        if (rd(h + 4, 2) == 0U)
        {
            if (count == MAX_LOGS)
                break;
            logs[count].number = rd(h + 2, 2);
            logs[count++].first_sector = off / SECTOR;
        }
        if (count == 0U)
            continue;
        log_t *l = &logs[count - 1U];
        for (uint32_t r = 0; r < 6U; r++)
        {
            const uint8_t *d = h + 16U + 40U * r;
            if (d[0] == 0xFFU && d[1] == 0xFFU && rd(d + 38, 2) == 0xFFFFU)
                continue;
            if (rd(d + 38, 2) != crc(d, 38)) { l->bad++; continue; }
            if (d[0] == 0x53U) { if (l->samples++ == 0U) l->first_sample = d; }
            else l->events += d[1];
        }
    }
    return count;
}

/* ============================================================================ */

static void test_windows(void)
{
    setup();
    uint8_t b[16] = { 0 };
    CHECK(hal_flash_log_writable(0, BOARD_FLASH_LOG_SIZE));
    CHECK(!hal_flash_log_writable(0, BOARD_FLASH_LOG_SIZE + 1U));
    CHECK(!hal_flash_log_writable(BOARD_FLASH_LOG_SIZE, 1));
    CHECK(!hal_flash_log_writable(BOARD_FLASH_LOG_SIZE - 8U, 9));
    CHECK(!hal_flash_log_writable(0xFFFFFFF0U, 0x20U));             /* wraps round */
    CHECK(!hal_flash_log_writable(16U, 0xFFFFFFFFU));
    CHECK(!hal_flash_log_writable(0, 0));
    CHECK_EQ(hal_flash_log_program_start(BOARD_FLASH_LOG_SIZE, b, 16), -EINVAL);
    CHECK_EQ(hal_flash_log_program_start((uint32_t)(0U - BOARD_FLASH_LOG_START), b, 16), -EINVAL);
    CHECK_EQ(hal_flash_log_program_start(250, b, 16), -EINVAL);     /* page boundary */
    CHECK_EQ(hal_flash_log_erase_start(BOARD_FLASH_LOG_SIZE), -EINVAL);
    CHECK_EQ(hal_flash_log_erase_start(16), -EINVAL);
    /* and the parameter functions still cannot reach the log */
    CHECK(!hal_flash_writable(BOARD_FLASH_LOG_END - 1U, 1));
    CHECK(!hal_flash_writable(BOARD_FLASH_LOG_START, 16));
    CHECK(memcmp(g_before, fake_flash_mem(), FAKE_FLASH_SIZE) == 0);
}

static void test_record_values(void)
{
    setup();
    CHECK_EQ(status().state, FLOG_READY);
    run_ms(1000);
    CHECK_EQ(fake_flog_programs(), 0);              /* disarmed: writes nothing */
    fly_ms(2000);
    CHECK_EQ(status().state, FLOG_READY);
    CHECK_EQ(status().dropped, 0);

    log_t l[MAX_LOGS];
    CHECK_EQ(read_logs(l), 1);
    CHECK_EQ(l[0].bad, 0);
    CHECK(l[0].samples >= 248U && l[0].samples <= 252U);    /* 2 s + 3 s tail at 50 Hz */
    const uint8_t *d = l[0].first_sample;
    CHECK_EQ(d[1], 3U | 0x08U | 0x20U | 0x40U | 0x80U);
    CHECK_EQ((int16_t)rd(d + 4, 2), 1005);
    CHECK_EQ((int16_t)rd(d + 6, 2), -200);
    CHECK_EQ((int16_t)rd(d + 10, 2), 15);
    CHECK_EQ((int16_t)rd(d + 12, 2), -250);
    CHECK_EQ((int16_t)rd(d + 14, 2), -1003);
    CHECK_EQ((int16_t)rd(d + 16, 2), -1250);
    CHECK_EQ((int16_t)rd(d + 18, 2), 325);
    CHECK_EQ(rd(d + 20, 2), 0xFFFF);                /* no compass */
    CHECK_EQ(rd(d + 22, 3) & 0xFFFU, 1501);
    CHECK_EQ(rd(d + 22, 3) >> 12, 1400);
    CHECK_EQ(rd(d + 25, 3) >> 12, 2000);
    CHECK_EQ(rd(d + 31, 3) >> 12, 1700);            /* motor 4 */
    CHECK_EQ(rd(d + 36, 2), 0xFFFF);                /* no battery sensor */
    const uint8_t *page = fake_flash_mem() + BOARD_FLASH_LOG_START;
    CHECK_EQ((int32_t)rd(page + 10, 4), 91234);
    check_rules();
}

static void test_every_event_once(void)
{
    setup();
    uint16_t start = events_latest();
    for (int i = 0; i < 40; i++)                    /* more than the ring holds */
        events_post(EV_INFO, EV_PARAM_CHANGED, (uint16_t)i, i);
    s_state = ORCH_STATE_ARMED;
    run_ms(1000);
    for (int i = 0; i < 25; i++) { events_post(EV_WARNING, EV_IMU_ERROR, 0, i); pass(); }
    run_ms(500);
    s_state = ORCH_STATE_DISARMED;
    events_post(EV_INFO, EV_STATE, 2, 0);
    run_ms(4000);
    log_t l[MAX_LOGS];
    CHECK_EQ(read_logs(l), 1);
    CHECK_EQ(l[0].events, EVENTS_RING_SIZE + 25U + 1U);
    fly_ms(500);                                    /* nothing new: not repeated */
    CHECK_EQ(read_logs(l), 2);
    CHECK_EQ(l[1].events, 0);
    CHECK_EQ(status().dropped, 0);
    (void)start;
    check_rules();
}

static void test_ten_minutes_then_full(void)
{
    setup();
    s_state = ORCH_STATE_ARMED;
    run_ms(10U * 60U * 1000U);
    CHECK_EQ(status().state, FLOG_RECORDING);
    CHECK_EQ(status().dropped, 0);
    CHECK(status().records >= 10U * 60U * FLOG_RATE_HZ);
    printf("       after 10 min: %u bytes free\n", status().free_bytes);
    uint32_t s = 600;
    while (status().state == FLOG_RECORDING && s < 2000U) { run_ms(1000); s++; }
    printf("       full after %u s\n", s);
    CHECK_EQ(status().state, FLOG_FULL);            /* stopped, did not wrap */
    CHECK_EQ(status().last_error, 0);
    uint32_t n = fake_flog_programs();
    memcpy(g_before + BOARD_FLASH_LOG_START, fake_flash_mem() + BOARD_FLASH_LOG_START, BOARD_FLASH_LOG_SIZE);
    run_ms(5000);                                   /* still flying */
    fly_ms(1000);                                   /* and the next flight */
    reboot();
    CHECK_EQ(status().state, FLOG_FULL);
    fly_ms(1000);
    CHECK_EQ(fake_flog_programs(), n);
    CHECK_EQ(fake_flog_erases(), 0);
    CHECK(memcmp(g_before, fake_flash_mem(), FAKE_FLASH_SIZE) == 0);
    check_rules();
}

static void test_slowest_chip_keeps_up(void)
{
    setup();
    fake_flog_set_times(1800, 220000);              /* datasheet maximum */
    s_state = ORCH_STATE_ARMED;
    run_ms(20000);
    CHECK_EQ(status().dropped, 0);
    check_rules();
}

static void expect_failed(int error)
{
    CHECK_EQ(status().state, FLOG_FAILED);
    CHECK_EQ(status().last_error, error);
    uint32_t n = fake_flog_programs();
    run_ms(5000);
    CHECK_EQ(fake_flog_programs(), n);              /* left alone from here on */
    CHECK(!s_waited);
}

static void test_flash_faults_stop_logging(void)
{
    setup();
    s_state = ORCH_STATE_ARMED;
    run_ms(1000);
    for (uint32_t n = fake_flog_programs(); fake_flog_programs() == n; )
        pass();
    fake_flog_stuck_busy(true);                     /* in the middle of a command */
    run_ms(100);
    expect_failed(-ETIMEDOUT);

    setup();
    fake_flog_stuck_busy(true);                     /* before one */
    s_state = ORCH_STATE_ARMED;
    run_ms(100);
    expect_failed(-EBUSY);

    setup();
    fake_flog_bad_bit(1000);
    s_state = ORCH_STATE_ARMED;
    run_ms(2000);
    expect_failed(-EIO);
    fake_flog_bad_bit(-1);
    reboot();                                       /* the next flight is logged again */
    CHECK_EQ(status().state, FLOG_READY);
    fly_ms(1000);
    log_t l[MAX_LOGS];
    CHECK_EQ(read_logs(l), 2);
    CHECK_EQ(l[1].number, 2);
    CHECK_EQ(l[1].bad, 0);
    check_rules();

    setup();
    fake_flog_wrong_chip(true);
    reboot();
    CHECK_EQ(status().state, FLOG_FAILED);
    CHECK(!flog_erase_all());                       /* not our chip: no erase either */
    fly_ms(1000);
    CHECK_EQ(fake_flog_programs(), 0);
    CHECK_EQ(fake_flog_erases(), 0);
}

static void test_erase(void)
{
    setup();
    fly_ms(3000);
    s_state = ORCH_STATE_ARMED;
    CHECK(!flog_erase_all());                       /* armed */
    run_ms(1000);
    CHECK(!flog_erase_all());
    s_state = ORCH_STATE_DISARMED;
    run_ms(100);
    CHECK(!flog_erase_all());                       /* still writing the tail */
    run_ms(4000);
    CHECK_EQ(fake_flog_erases(), 0);
    CHECK(flog_erase_all());
    uint32_t ms = 0;
    while (status().state == FLOG_ERASING && ms < 200000U) { run_ms(100); ms += 100; }
    printf("       erase took %u s with 60 ms per sector\n", ms / 1000U);
    CHECK_EQ(status().state, FLOG_READY);
    CHECK_EQ(status().free_bytes, BOARD_FLASH_LOG_SIZE);
    CHECK(memcmp(g_before, fake_flash_mem(), FAKE_FLASH_SIZE) == 0);    /* blank again */
    fly_ms(1000);
    log_t l[MAX_LOGS];
    CHECK_EQ(read_logs(l), 1);
    check_rules();
}

static void test_arming_stops_the_erase(void)
{
    setup();
    fly_ms(3000);
    fly_ms(3000);
    CHECK(flog_erase_all());
    run_ms(2000);
    uint32_t n = fake_flog_erases();
    CHECK(n > 0U);
    s_state = ORCH_STATE_ARMED;
    run_ms(400);
    CHECK_EQ(fake_flog_erases(), n);
    CHECK_EQ(status().state, FLOG_RECORDING);
    fly_ms(1000);
    log_t l[MAX_LOGS];
    CHECK_EQ(read_logs(l), 3);                      /* both old logs are still there */
    CHECK_EQ(l[0].bad + l[1].bad + l[2].bad, 0);
    CHECK_EQ(l[2].number, 3);
    check_rules();
}

/* Cut the power at many places in the third log.  The two earlier logs must
 * stay the same byte for byte, every record that was verified must be
 * readable, and the next flight must be logged normally. */
static void test_power_cut_while_writing(void)
{
    log_t l[MAX_LOGS];
    for (uint32_t k = 0; k < 400U; k++)
    {
        setup();
        fly_ms(700);
        fly_ms(900);
        read_logs(l);
        uint32_t old_end = BOARD_FLASH_LOG_SIZE - status().free_bytes;
        memcpy(g_before + BOARD_FLASH_LOG_START, fake_flash_mem() + BOARD_FLASH_LOG_START, old_end);
        uint32_t samples = l[0].samples + l[1].samples, done = status().records;

        fake_flog_cut_at(1U + k % 130U, k * 7919U);
        s_state = ORCH_STATE_ARMED;
        for (int i = 0; i < 5000 && !fake_flog_power_is_off(); i++)
            pass();
        CHECK(fake_flog_power_is_off());
        done = status().records - done;             /* verified before the cut */
        CHECK(memcmp(g_before, fake_flash_mem(), BOARD_FLASH_LOG_START + old_end) == 0);

        reboot();
        CHECK_EQ(status().state, FLOG_READY);
        fly_ms(500);
        CHECK_EQ(status().state, FLOG_READY);
        CHECK(memcmp(g_before, fake_flash_mem(), BOARD_FLASH_LOG_START + old_end) == 0);
        uint32_t n = read_logs(l);
        CHECK_EQ(l[0].samples + l[1].samples, samples);
        uint32_t kept = n == 4U ? l[2].samples : 0U;
        CHECK(n == 4U || done == 0U);               /* only log 3 can be missing */
        CHECK(kept >= done && kept <= done + 1U);   /* no event records here */
        CHECK_EQ(l[n - 1U].bad, 0);
        CHECK(l[n - 1U].samples > 150U);
        CHECK(l[n - 1U].number > l[n - 2U].number);
        check_rules();
        if (t_failed) { printf("       at cut %u\n", k); return; }
    }
}

static void test_power_cut_while_erasing(void)
{
    static uint8_t old[BOARD_FLASH_LOG_SIZE];
    log_t l[MAX_LOGS];
    for (uint32_t k = 0; k < 24U; k++)
    {
        setup();
        for (int i = 0; i < 4; i++)
            fly_ms(3000);
        uint32_t used = (BOARD_FLASH_LOG_SIZE - status().free_bytes) / SECTOR;
        const uint8_t *area = fake_flash_mem() + BOARD_FLASH_LOG_START;
        memcpy(old, area, sizeof(old));
        fake_flog_set_times(700, 1000);             /* quick: hundreds of sectors */
        uint32_t left = k % (used + 1U);            /* sectors not reached yet    */
        fake_flog_cut_at(BOARD_FLASH_LOG_SIZE / SECTOR - left, k * 104729U);
        if (left == BOARD_FLASH_LOG_SIZE / SECTOR)
            continue;
        CHECK(flog_erase_all());
        for (int i = 0; i < 200000 && !fake_flog_power_is_off(); i++)
            pass();
        CHECK(fake_flog_power_is_off());
        CHECK(memcmp(old, area, left * SECTOR) == 0);

        reboot();
        CHECK_EQ(status().state, FLOG_READY);
        fly_ms(1000);
        CHECK_EQ(status().state, FLOG_READY);
        CHECK(memcmp(old, area, left * SECTOR) == 0);
        uint32_t n = read_logs(l);
        CHECK(n >= 1U);
        CHECK_EQ(l[n - 1U].bad, 0);
        CHECK(l[n - 1U].first_sector >= left);
        CHECK(l[n - 1U].samples >= 198U);

        CHECK(flog_erase_all());                    /* a second try finishes it */
        for (int i = 0; i < 200000 && status().state == FLOG_ERASING; i++)
            pass();
        CHECK(memcmp(g_before, fake_flash_mem(), FAKE_FLASH_SIZE) == 0);
        check_rules();
        if (t_failed) { printf("       at cut %u\n", k); return; }
    }
}

/* The area may hold data that is not ours: never overwritten, never erased
 * without being asked. */
static void test_foreign_data(void)
{
    setup();
    uint8_t *area = fake_flash_mem() + BOARD_FLASH_LOG_START;
    memset(area + 40U * SECTOR + 100U, 0x5A, 3000);         /* starts blank */
    memset(area + 39U * SECTOR, 0x00, 64);
    memcpy(g_before, fake_flash_mem(), sizeof(g_before));
    reboot();
    CHECK_EQ(status().free_bytes, BOARD_FLASH_LOG_SIZE - 41U * SECTOR);
    fly_ms(1000);
    CHECK(memcmp(g_before, fake_flash_mem(), BOARD_FLASH_LOG_START + 41U * SECTOR) == 0);

    for (uint32_t s = 0; s < BOARD_FLASH_LOG_SIZE / SECTOR; s++)
        area[s * SECTOR + 200U] = 0;
    reboot();
    CHECK_EQ(status().state, FLOG_FULL);
    CHECK_EQ(fake_flog_erases(), 0);
}

static void test_clock_wrap(void)
{
    s_us = 0xFFFFFFFFULL - 1000000ULL;              /* hal_time_us() wraps at 71 min */
    fake_time_set_us(s_us);
    setup();
    fly_ms(3000);
    log_t l[MAX_LOGS];
    CHECK_EQ(read_logs(l), 1);
    CHECK(l[0].samples >= 298U && l[0].samples <= 302U);
    CHECK_EQ(status().state, FLOG_READY);
    check_rules();
}

static int write_image(const char *path)
{
    setup();
    events_post(EV_INFO, EV_BOOT, 2, 30);
    s_state = ORCH_STATE_ARMED;
    events_post(EV_NOTICE, EV_STATE, 3, 0);
    run_ms(1000);
    events_post(EV_CRITICAL, EV_RC_LOST, 2, 0);
    s_st.altitude_cm = 91434;                       /* 2 m up */
    s_st.compass_valid = true;
    s_st.compass_heading_cdeg = 27010;
    flog_set_battery_mv(11850);
    fly_ms(1000);
    fake_flog_cut_at(50, 5);                        /* log 2 ends in a power cut */
    s_state = ORCH_STATE_ARMED;
    while (!fake_flog_power_is_off())
        pass();
    reboot();
    fly_ms(1000);
    FILE *f = fopen(path, "wb");
    if (f == NULL)
        return 1;
    size_t n = fwrite(fake_flash_mem(), 1, FAKE_FLASH_SIZE, f);
    return fclose(f) != 0 || n != FAKE_FLASH_SIZE;
}

int main(int argc, char **argv)
{
    if (argc == 3 && strcmp(argv[1], "--image") == 0)
        return write_image(argv[2]);
    RUN(test_windows);
    RUN(test_record_values);
    RUN(test_every_event_once);
    RUN(test_ten_minutes_then_full);
    RUN(test_slowest_chip_keeps_up);
    RUN(test_flash_faults_stop_logging);
    RUN(test_erase);
    RUN(test_arming_stops_the_erase);
    RUN(test_power_cut_while_writing);
    RUN(test_power_cut_while_erasing);
    RUN(test_foreign_data);
    RUN(test_clock_wrap);
    TEST_MAIN_END();
}
