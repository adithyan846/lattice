/***********************************************************************************
 * FILE ID         : test_flight_compass.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test: the compass is read in the background, also while
 *                   armed, and neither a failed read nor a stuck bus costs the
 *                   500 Hz loop a pass.  A compass that shares its bus with the
 *                   MPU6050 is read with waits, so it is off while armed.
 *
 * Runs the real orchestrator.c, gcs_link.c, compass.c, ist8310.c and the register
 * code of i2c.c and i2c_async.c against a pretend I2C controller with an IST8310 behind it.  The
 * bus jams at any moment: between reads, in the middle of one, before arming, in
 * the pass that arms, or before power-on.
 *
 * TIME: every register access costs 1 us, every clock read 2 us, and every pass
 * 500 us of pretend work (an assumption, not a measurement).  Console prints cost
 * NOTHING here, but do on the board: 2 ms or more for the line printed on arming.
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "orchestrator.h"
#include "gcs_link.h"
#include "events.h"
#include "imu.h"
#include "barometer.h"
#include "bmp280.h"
#include "compass.h"
#include "hal_i2c.h"
#include "hal_timer.h"
#include "board.h"

#include <stdlib.h>

#define WORK_US     500U
#define PASS_US     2000U

/* ---- a flat, still drone; the IMU read marks the start of every pass ---- */
static uint32_t passes, first_us, last_us, late_max;

int board_init(void)                            { return 0; }
int imu_init(void)                              { return 0; }
int imu_update(void)
{
    uint32_t now = hal_time_us();
    if (passes == 0U)
        first_us = now;
    /* passes is also the number of periods since the first one */
    int32_t late = (int32_t)(now - first_us - passes * PASS_US);
    if (late > (int32_t)late_max)
        late_max = (uint32_t)late;
    passes++;
    last_us = now;
    (void)hal_timer_delay_us(WORK_US);
    return 0;
}
int imu_calibrate(void)                         { return 0; }
static imu_device_t imu_dev = IMU_DEVICE_LSM6DSO;
imu_device_t imu_device_selected(void)          { return imu_dev; }
const char *imu_device_name(void)               { return "fake"; }
uint8_t imu_last_device_id(void)                { return 0; }
bool imu_get_latest(imu_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->accel_mg[2] = -1000;
    d->valid = true;
    return true;
}
int barometer_init(void)                        { return 0; }     /* no arming without one */
int barometer_update(void)                      { return 0; }
int barometer_start_continuous(void)            { return 0; }
int barometer_poll(void)                        { return 0; }
bool barometer_get_latest(barometer_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->timestamp_ms = (uint32_t)hal_time_ms();
    d->valid = true;
    return true;
}
uint8_t bmp280_last_chip_id(void)               { return 0; }
bool tune_link_feed_usb(uint8_t b)              { (void)b; return false; }
bool tune_link_usb_active(void)                 { return false; }
void thejas32_uart_poll(void)                   { }

/* the other compass chips are not there */
int qmc5883l_init(hal_i2c_bus_t b)              { return hal_i2c_write(b, 0x0D, NULL, 0) ? -1 : 0; }
int qmc5883l_update(void)                       { return -1; }
uint8_t qmc5883l_chip_id(void)                  { return 0; }
int hmc5883l_init(hal_i2c_bus_t b)              { return hal_i2c_write(b, 0x1E, NULL, 0) ? -1 : 0; }
int hmc5883l_update(void)                       { return -1; }
uint8_t hmc5883l_last_id(void)                  { return 0; }
int lis3mdl_init(hal_i2c_bus_t b, uint8_t a)    { return hal_i2c_write(b, a, NULL, 0) ? -1 : 0; }
int lis3mdl_update(void)                        { return -1; }
uint8_t lis3mdl_last_id(void)                   { return 0; }

/* ============================================================================
 * THE I2C CONTROLLER AND THE IST8310
 * ========================================================================== */
#define BYTE_US         90U                     /* 9 bits at 100 kHz */

static bool     jammed;
static int32_t  jam_at = -1;                    /* jam at this register access, -1 = no */
static uint32_t accesses;
static uint32_t nacks, addresses;                /* the chip does not answer this often */

static struct
{
    uint8_t  sr0, sr1;
    struct { uint8_t bits; uint32_t at; } soon[2];
    bool     reading, addressed;
    uint32_t n, rd_len, rx_pos, rx_n;
    uint8_t  reg, rx[16];
} c = { .sr0 = 0x58 };                          /* FIFOs empty, transmitter idle */

static uint8_t chip_reg(uint8_t r)
{
    return r == 0x00U ? 0x10U : r == 0x03U ? 100U : r == 0x07U ? 120U : 0U;
}

static int in_i2c;                              /* no background step inside another */
static uint32_t now_us(void)
{
    in_i2c++;
    uint32_t t = hal_time_us();
    in_i2c--;
    return t;
}

static void access_bus(void)
{
    accesses++;
    if (jam_at >= 0 && jam_at-- == 0)
        jammed = true;
    in_i2c++;
    (void)hal_timer_delay_us(1);
    in_i2c--;
}

static void soon(int slot, uint8_t bits, uint32_t us)
{
    c.soon[slot].bits = bits;
    c.soon[slot].at = now_us() + us;
}

static uint8_t fake_rd(uint32_t off)
{
    access_bus();
    for (int i = 0; i < 2 && !jammed; i++)
        if (c.soon[i].bits != 0U && (int32_t)(now_us() - c.soon[i].at) >= 0)
        {
            c.sr0 |= c.soon[i].bits;
            c.soon[i].bits = 0;
            c.sr1 = c.addressed ? 0U : 1U;
        }
    if (off == 0x01) return c.sr0;
    if (off == 0x02) return c.sr1;
    if (off == 0x05)
    {
        uint8_t b = c.rx_pos < c.rx_n ? c.rx[c.rx_pos++] : 0xFFU;
        if (c.rx_pos >= c.rx_n) c.sr0 |= 0x40U;
        return b;
    }
    return 0;
}

static void fake_wr(uint32_t off, uint8_t v)
{
    access_bus();
    if (off == 0x0A && !jammed)                             /* TXCLR */
        c.sr0 |= 0x18U;
    else if (off == 0x00 && (v & 1U))                       /* START */
    {
        c.n = 0;
        c.rd_len = v >> 2;
        c.reading = c.rd_len != 0U;
        c.sr0 &= (uint8_t)~(0x01U | 0x02U | 0x80U);
        soon(0, 0x01, 10);
    }
    else if (off == 0x00 && (v & 2U))                       /* STOP */
        soon(0, 0x02, 10);
    else if (off == 0x04)                                   /* a byte goes out */
    {
        c.sr0 &= (uint8_t)~0x18U;
        if (c.n == 0U)
        {
            addresses++;
            c.addressed = (v >> 1) == 0x0CU && nacks == 0U;
            if (nacks > 0U)
                nacks--;
        }
        else if (c.n == 1U)
            c.reg = v;
        c.n++;
        soon(0, c.addressed ? 0x18 : 0x18 | 0x02, BYTE_US);
        if (c.reading && c.addressed)
        {
            for (uint32_t i = 0; i < c.rd_len; i++)
                c.rx[i] = chip_reg((uint8_t)(c.reg + i));
            c.rx_pos = 0;
            c.rx_n = c.rd_len;
            c.sr0 &= (uint8_t)~0x40U;
            soon(1, 0x80 | 0x02, BYTE_US * (c.rd_len + 1U));
        }
    }
}

/* ---- the real register code, on that controller ---- */
#define I2C_FAKE_REGS
#define REG(bus, off)       ((void)(bus), fake_rd(off))
#define wr(bus, off, v)     fake_wr(off, v)
#define cycles()            (now_us() * 100U)
#include "../../platform/thejas32/i2c.c"
#undef REG
#undef wr
#define I2C_ASYNC_FAKE_REGS
#define rd(off)             fake_rd(off)
#define wr(off, v)          fake_wr(off, v)
#include "../../platform/thejas32/i2c_async.c"
#undef rd
#undef wr
#undef cycles

/* As on the board: every clock read moves the background transfer on. */
static void on_clock_read(void)
{
    if (in_i2c)
        return;
    in_i2c++;
    thejas32_i2c_async_poll();
    in_i2c--;
}

/* ============================================================================
 * THE FLIGHT LOOP
 * ========================================================================== */
static uint16_t g_aux1 = 1000;
static uint32_t bus_while_armed;                /* counted only when it must stay 0 */
static bool     background = true;

static void send_rc(void)
{
    uint8_t f[32] = { 0x20, 0x40 };
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 14; i++)
    {
        uint16_t v = i == 2 ? 1000U : i == 4 ? g_aux1 : 1500U;
        f[2 + 2 * i] = (uint8_t)v;
        f[3 + 2 * i] = (uint8_t)(v >> 8);
    }
    for (int i = 0; i < 30; i++) sum = (uint16_t)(sum - f[i]);
    f[30] = (uint8_t)sum;
    f[31] = (uint8_t)(sum >> 8);
    fake_uart_push_rx(HAL_UART_1, f, 32);
}

static void fly(uint32_t n)
{
    static uint32_t k;
    for (; n > 0U; n--, k++)
    {
        if (k % 4U == 0U)
            send_rc();
        if (k % 1000U == 0U)
            fake_uart_reset_rx();
        bool was_armed = orchestrator_is_armed();
        uint32_t before = accesses;
        orchestrator_step();
        gcs_link_service();
        if (!background && was_armed && orchestrator_is_armed())
            bus_while_armed += accesses - before;
    }
}

static void watch_start(void) { passes = 0; late_max = 0; }

/* Every 2 ms period since watch_start() has had its pass, in time. */
static void check_passes(const char *what)
{
    printf("       %s: %u passes in %u ms, latest start %u us late\n", what, passes,
           (last_us - first_us + PASS_US / 2U) / 1000U + 2U, late_max);
    CHECK_EQ((last_us - first_us + PASS_US / 2U) / PASS_US + 1U, passes);
    CHECK(late_max < PASS_US);
    CHECK_EQ(bus_while_armed, 0);
}

static orchestrator_status_t status(void)
{
    orchestrator_status_t st;
    orchestrator_get_status(&st);
    return st;
}

/* The newest $SYS line: its last field is the compass. */
static char text[FAKE_UART_BUF + 1U];
static void read_text(void)
{
    uint32_t n = fake_uart_tx_len(HAL_UART_0);
    memcpy(text, fake_uart_tx(HAL_UART_0), n);
    text[n] = '\0';
}

static char sys_compass(void)
{
    read_text();
    char *at = NULL;
    for (char *p = text; (p = strstr(p, "$SYS")) != NULL; p++)
        at = p;
    at = at != NULL ? strchr(at, '*') : NULL;
    return at != NULL ? at[-1] : '?';
}

static void find_state_event(event_t *e)
{
    for (uint16_t s = events_latest(); events_get(s, e) && e->code != EV_STATE; s--) { }
}

static void set_armed(bool on)
{
    g_aux1 = on ? 2000 : 1000;
    fly(20);
    CHECK_EQ(orchestrator_is_armed(), on);
}

static void bus_ok(void)
{
    jammed = false;
    jam_at = -1;
    c.sr0 = 0x58;
    c.soon[0].bits = c.soon[1].bits = 0;
}

/* New samples that arrive during n passes. */
static uint32_t samples(uint32_t n)
{
    uint32_t count = 0, last = 0;
    compass_data_t d;
    if (compass_get_latest(&d))
        last = d.timestamp_ms;
    while (n-- > 0U)
    {
        fly(1);
        if (compass_get_latest(&d) && d.timestamp_ms != last)
        {
            last = d.timestamp_ms;
            count++;
        }
    }
    return count;
}

static bool compass_good(void) { return status().compass_ok && status().compass_valid; }

/* ============================================================================
 * TESTS
 * ========================================================================== */
static void start(imu_device_t imu)
{
    bus_ok();
    for (int i = 0; i < 100; i++)               /* a running transfer ends */
        (void)hal_timer_delay_us(100), (void)hal_time_us();
    background = imu != IMU_DEVICE_MPU6050;
    imu_dev = imu;
    g_aux1 = 1000;
    (void)orchestrator_init();
    gcs_link_init();
    fly(3000);                                  /* gyro calibration */
}

static void test_healthy(void)
{
    start(IMU_DEVICE_LSM6DSO);
    watch_start();
    uint32_t n = samples(1000);                 /* 2 s at 20 Hz */
    CHECK(n >= 39U && n <= 41U);
    CHECK(compass_good());
    CHECK_EQ(status().compass_mag_mg[0], 300);
    fake_uart_tx_clear(HAL_UART_0);
    fly(600);
    CHECK_EQ(sys_compass(), '1');
    check_passes("disarmed, compass working");
}

static void test_read_while_armed(void)
{
    event_t e;
    watch_start();
    set_armed(true);
    find_state_event(&e);
    CHECK(e.code == EV_STATE && e.aux == ORCH_STATE_ARMED && e.value == 0);
    fake_uart_tx_clear(HAL_UART_0);
    uint32_t n = samples(5000);                 /* 10 s at 20 Hz */
    printf("       %u samples in 10 s\n", n);
    CHECK(n >= 199U && n <= 201U);
    CHECK(compass_good() && !status().compass_off_armed);
    CHECK_EQ(sys_compass(), '1');
    check_passes("10 s armed, compass working");
}

/* Armed: one read fails, in each of its three transfers.  Nothing is lost but
 * that sample and the next one, whose data would be older than it says. */
static void test_one_failed_read_armed(void)
{
    watch_start();
    for (uint32_t which = 0; which < 3U; which++)
    {
        compass_data_t d;
        (void)compass_get_latest(&d);
        uint32_t stamp = d.timestamp_ms, seen = addresses;
        while (compass_get_latest(&d) && d.timestamp_ms == stamp)
            fly(1);                             /* just after a sample: conversion runs */
        fly(5);
        seen = addresses;
        while (addresses < seen + which)
            fly(1);
        nacks = 1;
        for (int i = 0; i < 100; i++)
        {
            fly(1);
            CHECK(compass_good());
        }
        CHECK_EQ(nacks, 0);
        uint32_t n = samples(500);              /* 1 s */
        CHECK(n >= 19U && n <= 21U);
        CHECK(orchestrator_is_armed());
    }
    check_passes("one failed read at a time, armed");
}

/* Armed: many failed reads in a row, then the compass is back, still armed. */
static void test_failed_reads_in_a_row_armed(void)
{
    watch_start();
    nacks = 9;
    fly(240);
    CHECK(compass_good());                      /* 9 are not enough */
    CHECK(samples(200) > 0U);
    nacks = 1000;
    fly(300);
    CHECK(!status().compass_ok && !status().compass_valid);
    CHECK(orchestrator_is_armed());
    nacks = 0;
    CHECK(samples(200) >= 6U);
    CHECK(compass_good());

    jammed = true;                              /* and the same with a stuck bus */
    fly(5000);
    CHECK(!status().compass_ok);
    CHECK(orchestrator_is_armed());
    bus_ok();
    CHECK(samples(200) >= 5U);
    CHECK(compass_good());
    check_passes("compass lost and found again, armed");
    set_armed(false);
}

/* The bus jams at every single register access of a read, and the arm switch goes
 * on in the pass that reads, or some passes before or after it. */
static void test_stuck_before_and_during_arming(void)
{
    int runs = 0, stuck = 0;
    watch_start();
    for (int at = 0; at < 260; at += 3)
        for (int when = 0; when < 3; when++)
        {
            bus_ok();
            fly(200);
            CHECK(status().compass_ok);
            jam_at = at;
            fly((uint32_t)(when == 0 ? 0 : when == 1 ? rand() % 25 : 30));
            set_armed(true);
            jammed = true;
            fly(400);
            CHECK(orchestrator_is_armed());
            stuck += !status().compass_ok;
            set_armed(false);
            runs++;
        }
    printf("       %d armings, bus found stuck in %d of them\n", runs, stuck);
    CHECK_EQ(stuck, runs);
    check_passes("arming with a stuck bus");
    bus_ok();
}

/* A blocking call on a bus with a background transfer is refused. */
static void test_blocking_call_is_refused(void)
{
    uint8_t reg = 0, id = 0;
    CHECK_EQ(hal_i2c_xfer_start(HAL_I2C_BUS_0, 0x0C, &reg, NULL, 1), 0);
    CHECK_EQ(hal_i2c_write_read(HAL_I2C_BUS_0, 0x0C, &reg, 1, &id, 1), -EAGAIN);
    CHECK_EQ(hal_i2c_write(HAL_I2C_BUS_0, 0x0C, &reg, 1), -EAGAIN);
    CHECK(hal_i2c_xfer_result(HAL_I2C_BUS_1) != -EAGAIN);       /* the other bus is free */
    (void)hal_timer_delay_us(1000);
    for (int i = 0; i < 1000 && hal_i2c_xfer_result(HAL_I2C_BUS_0) == -EAGAIN; i++)
        (void)hal_time_us();
    CHECK_EQ(hal_i2c_xfer_result(HAL_I2C_BUS_0), 0);
    CHECK_EQ(hal_i2c_write_read(HAL_I2C_BUS_0, 0x0C, &reg, 1, &id, 1), 0);
    CHECK_EQ(id, 0x10);
}

/* MPU6050 on the compass bus: reads with waits, so none while armed. */
static void test_shared_bus_off_while_armed(void)
{
    event_t e;
    start(IMU_DEVICE_MPU6050);
    CHECK(compass_good());
    watch_start();
    set_armed(true);
    find_state_event(&e);
    CHECK(e.code == EV_STATE && e.aux == ORCH_STATE_ARMED && e.value == 1);
    fly(200);
    fake_uart_tx_clear(HAL_UART_0);
    fly(5000);
    CHECK(status().compass_off_armed);
    CHECK_EQ(sys_compass(), '2');
    char *armed = strstr(text, "$HB,ARMED");
    CHECK(armed != NULL && strstr(armed, "$MAG") == NULL);      /* no old values as if new */
    check_passes("shared bus, 10 s armed");
    set_armed(false);
    fly(100);
    CHECK(!status().compass_off_armed && status().compass_valid);

    /* Stuck for 10 s on the ground: a retry every 3 s, never a lost pass. */
    watch_start();
    jammed = true;
    fake_uart_tx_clear(HAL_UART_0);
    fly(5000);
    CHECK(!status().compass_ok && !status().compass_valid);
    CHECK_EQ(sys_compass(), '0');
    check_passes("shared bus, 10 s disarmed, stuck");
    bus_ok();
    fly(1600);                                  /* over one retry period */
    CHECK(compass_good());
}

/* Stuck since power-on: the search ends, and the loop leaves the bus alone. */
static void test_stuck_at_power_on(void)
{
    imu_dev = IMU_DEVICE_LSM6DSO;
    background = false;                         /* count the bus while armed */
    jammed = true;
    (void)orchestrator_init();
    gcs_link_init();
    fly(3000);
    uint32_t before = accesses;
    watch_start();
    fly(5000);
    set_armed(true);
    fly(5000);
    CHECK_EQ(accesses, before);
    CHECK(!status().compass_off_armed);         /* there is none to switch off */
    check_passes("stuck since power-on, 10 s disarmed and 10 s armed");
}

int main(void)
{
    srand(1);
    fake_uart_reset();
    fake_flash_reset();
    fake_pwm_reset();
    fake_time_set_us(1000000);
    fake_time_auto_us(2);
    fake_time_on_read(on_clock_read);
    CHECK_EQ(hal_i2c_init(HAL_I2C_BUS_0, 100000), 0);
    RUN(test_healthy);
    RUN(test_read_while_armed);
    RUN(test_one_failed_read_armed);
    RUN(test_failed_reads_in_a_row_armed);
    RUN(test_stuck_before_and_during_arming);
    RUN(test_shared_bus_off_while_armed);
    RUN(test_blocking_call_is_refused);
    RUN(test_stuck_at_power_on);
    TEST_MAIN_END();
}
