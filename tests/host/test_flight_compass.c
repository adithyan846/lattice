/***********************************************************************************
 * FILE ID         : test_flight_compass.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test: a stuck compass bus never costs the 500 Hz loop a
 *                   pass, and the bus is not touched at all while armed.
 *
 * Runs the real orchestrator.c, gcs_link.c, compass.c, ist8310.c and the register
 * code of i2c.c against a pretend I2C controller with an IST8310 behind it.  The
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
imu_device_t imu_device_selected(void)          { return IMU_DEVICE_LSM6DSO; }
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

static void access_bus(void)
{
    accesses++;
    if (jam_at >= 0 && jam_at-- == 0)
        jammed = true;
    (void)hal_timer_delay_us(1);
}

static void soon(int slot, uint8_t bits, uint32_t us)
{
    c.soon[slot].bits = bits;
    c.soon[slot].at = hal_time_us() + us;
}

static uint8_t fake_rd(uint32_t off)
{
    access_bus();
    for (int i = 0; i < 2 && !jammed; i++)
        if (c.soon[i].bits != 0U && (int32_t)(hal_time_us() - c.soon[i].at) >= 0)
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
            c.addressed = (v >> 1) == 0x0CU;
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
#define cycles()            (hal_time_us() * 100U)
#include "../../platform/thejas32/i2c.c"
#undef REG
#undef wr
#undef cycles

/* ============================================================================
 * THE FLIGHT LOOP
 * ========================================================================== */
static uint16_t g_aux1 = 1000;
static uint32_t bus_while_armed;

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
        if (was_armed && orchestrator_is_armed())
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

/* ============================================================================
 * TESTS
 * ========================================================================== */
static void test_healthy(void)
{
    (void)orchestrator_init();
    gcs_link_init();
    fly(3000);                                  /* gyro calibration */
    watch_start();
    uint32_t before = accesses;
    fly(1000);
    CHECK(accesses > before);
    CHECK(status().compass_ok && status().compass_valid);
    CHECK_EQ(status().compass_mag_mg[0], 300);
    fake_uart_tx_clear(HAL_UART_0);
    fly(600);
    CHECK_EQ(sys_compass(), '1');
    check_passes("disarmed, compass working");
}

static void test_off_while_armed(void)
{
    event_t e;
    watch_start();
    set_armed(true);
    CHECK(events_get(events_latest(), &e));
    CHECK(e.code == EV_STATE && e.aux == ORCH_STATE_ARMED && e.value == 1);
    fly(200);                                   /* lines queued before arming go out */
    fake_uart_tx_clear(HAL_UART_0);
    fly(5000);
    CHECK(status().compass_off_armed);
    CHECK_EQ(sys_compass(), '2');
    CHECK(strstr(text, "$MAG") == NULL);        /* no old values as if they were new */
    check_passes("10 s armed");
    set_armed(false);
    fly(100);
    CHECK(!status().compass_off_armed && status().compass_valid);
}

/* Stuck for 10 s on the ground: a retry every 3 s, never a lost pass. */
static void test_stuck_while_disarmed(void)
{
    watch_start();
    jammed = true;
    fake_uart_tx_clear(HAL_UART_0);
    fly(5000);
    CHECK(!status().compass_ok && !status().compass_valid);
    CHECK_EQ(sys_compass(), '0');
    check_passes("10 s disarmed, bus stuck");
    bus_ok();
    fly(1600);                                  /* over one retry period */
    CHECK(status().compass_ok && status().compass_valid);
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
            fly(1600);
            CHECK(status().compass_ok);
            jam_at = at;
            fly((uint32_t)(when == 0 ? 0 : when == 1 ? rand() % 25 : 30));
            set_armed(true);
            jammed = true;
            fly(200);
            CHECK(orchestrator_is_armed());
            set_armed(false);                   /* the next read meets the stuck bus */
            fly(30);
            stuck += !status().compass_ok;
            runs++;
        }
    printf("       %d armings, bus found stuck after %d of them\n", runs, stuck);
    CHECK_EQ(stuck, runs);
    check_passes("arming with a stuck bus");
    bus_ok();
}

/* Stuck since power-on: the search ends, and the loop leaves the bus alone. */
static void test_stuck_at_power_on(void)
{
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
    CHECK_EQ(hal_i2c_init(HAL_I2C_BUS_0, 100000), 0);
    RUN(test_healthy);
    RUN(test_off_while_armed);
    RUN(test_stuck_while_disarmed);
    RUN(test_stuck_before_and_during_arming);
    RUN(test_stuck_at_power_on);
    TEST_MAIN_END();
}
