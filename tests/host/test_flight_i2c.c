/***********************************************************************************
 * FILE ID         : test_flight_i2c.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test: nothing the ESP32 or a missing GPS does may hold
 *                   up the flight loop.
 *
 * Default ports: ESP32 on I2C1, GPS on UART2 (silent here).  Runs the real
 * preflight.c, orchestrator.c, tune_link.c, esp_link.c, i2c_async.c, gps.c and
 * m10q.c, ARMED, against a pretend THEJAS32 I2C controller and the real ESP32
 * half (i2c_link_slave.h).  The ESP32 is unplugged, jams the bus, or restarts at
 * every single byte of a packet.
 *
 * TIME: every register access costs 1 us and every clock read 2 us; other code
 * costs nothing.  So this shows WAITING.  The instructions the link itself runs
 * are counted by tests/host/link_cost.sh.  A wait without end trips the limit in
 * i2c_access().
 ***********************************************************************************/
#include "tune_link_helpers.h"
#include "orchestrator.h"
#include "params.h"
#include "preflight.h"
#include "esp_link.h"
#include "imu.h"
#include "barometer.h"
#include "bmp280.h"
#include "compass.h"
#include "hal_i2c.h"
#include "hal_timer.h"
#include "board.h"
#include "../../tools/tuner/lattice_esp32/i2c_link_slave.h"

#include <stdlib.h>

/* ---- sensors: a flat, still drone, no compass, no barometer ---- */
int board_init(void)                            { return 0; }
int imu_init(void)                              { return 0; }
int imu_update(void)                            { return 0; }
int imu_calibrate(void)                         { return 0; }
imu_device_t imu_device_selected(void)          { return IMU_DEVICE_LSM6DSO; }
const char *imu_device_name(void)               { return "fake"; }
uint8_t imu_last_device_id(void)                { return 0; }
bool imu_get_latest(imu_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->accel_mg[2] = -1000;
    d->timestamp_ms = (uint32_t)hal_time_ms();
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
bool bmp280_is_bme280(void)                     { return false; }
int compass_init(void)                          { return COMPASS_ERR_NOT_FOUND; }
int compass_update(void)                        { return COMPASS_ERR_BUS; }
bool compass_can_background(void)               { return false; }
int compass_bg_start(void)                      { return COMPASS_ERR_BUS; }
int compass_bg_poll(void)                       { return COMPASS_ERR_BUS; }
bool compass_get_latest(compass_data_t *d)      { (void)d; return false; }
const char *compass_device_name(void)           { return "none"; }
uint8_t compass_last_device_id(void)            { return 0; }

/* ============================================================================
 * THE ESP32 AND THE I2C CONTROLLER
 * ========================================================================== */
#define BYTE_US         23U             /* 9 bits at 400 kHz */

static i2c_link_slave_t esp;
static uint8_t  esp_rx[16384], fifo[ILS_REPLY_LEN];
static bool     present;
static bool     jammed;                 /* SDA or SCL held low: nothing completes */
static uint32_t boot_at_us;             /* restarting: answers again then, 0 = no */
static int32_t  die_at_byte = -1;       /* restart at this byte of the next transfer */
static bool     die_read, die_jams;     /* ... of a read; ... holding the bus low */

static struct
{
    uint8_t  sr0, sr1;
    uint8_t  set;                       /* these SR0 bits get set at `at` */
    uint32_t at;
    bool     addressed, reading, nack;
    uint32_t rd_len, rx_pos, rx_n;
    uint8_t  rx[16], pkt[160];
    uint32_t n;                         /* bytes of this transfer so far */
} c = { .sr0 = 0x58 };                  /* both FIFOs empty, transmitter idle */

static uint32_t accesses, accesses_max; /* between two clock reads */
static bool in_i2c;

static uint32_t t_us(void)              /* the clock, without polling the bus again */
{
    bool was = in_i2c;
    in_i2c = true;
    uint32_t t = hal_time_us();
    in_i2c = was;
    return t;
}

static void esp_boot(void)
{
    memset(&esp, 0, sizeof(esp));
    esp.rx = esp_rx;
    esp.rx_size = sizeof(esp_rx);
    ils_reply(&esp, fifo);
}

static void i2c_access(void)
{
    if (++accesses > 1000U)
    {
        printf("FAIL: waits on the I2C bus\n");
        exit(1);
    }
    (void)hal_timer_delay_us(1);
}

static void later(uint8_t bits, uint32_t us) { c.set = bits; c.at = t_us() + us; }

static bool dies_here(void)
{
    if (die_at_byte < 0 || die_read != c.reading || (uint32_t)die_at_byte != c.n)
        return false;
    die_at_byte = -1;
    present = false;
    jammed = die_jams;
    boot_at_us = t_us() + 400000U;
    return true;
}

static uint8_t fake_rd(uint32_t off)
{
    i2c_access();
    if (c.set != 0U && !jammed && (int32_t)(t_us() - c.at) >= 0)
    {
        c.sr0 |= c.set;
        c.set = 0;
        c.sr1 = c.nack ? 1U : 0U;
    }
    if (off == 0x01) return c.sr0;
    if (off == 0x02) return c.sr1;
    if (off == 0x05)
    {
        uint8_t b = c.rx_pos < c.rx_n ? c.rx[c.rx_pos++] : 0xFFU;
        if (c.rx_pos >= c.rx_n) c.sr0 |= 0x40;
        return b;
    }
    return 0;
}

static void fake_wr(uint32_t off, uint8_t v)
{
    i2c_access();
    if (off == 0x0A && !jammed)                             /* TXCLR */
        c.sr0 |= 0x18;
    else if (off == 0x00 && (v & 1U))                       /* START */
    {
        c.n = 0;
        c.addressed = false;
        c.nack = false;
        c.reading = (v >> 2) != 0U;
        c.rd_len = v >> 2;
        c.sr0 &= (uint8_t)~(0x01U | 0x02U | 0x80U);
        later(0x01, 5);
    }
    else if (off == 0x00 && (v & 2U))                       /* STOP */
    {
        if (!c.reading && c.addressed && !c.nack && present && !jammed && c.n > 1U)
        {
            ils_on_packet(&esp, c.pkt, c.n - 1U);
            ils_reply(&esp, fifo);
        }
        c.addressed = false;
        later(0x02, 5);
    }
    else if (off == 0x04)                                   /* a byte goes out */
    {
        (void)dies_here();
        if (c.n > 0U && c.n < sizeof(c.pkt)) c.pkt[c.n - 1U] = v;
        c.sr0 &= (uint8_t)~0x18U;
        c.nack = !present;
        if (c.n == 0U) c.addressed = present;
        c.n++;
        if (!c.reading || !present)
            later(0x18, BYTE_US);
        else
        {
            for (uint32_t i = 0; i < c.rd_len; i++, c.n++)
            {
                (void)dies_here();
                c.rx[i] = present ? fifo[i] : 0xFFU;        /* released bus reads 1 */
            }
            memset(fifo, 0xFF, sizeof(fifo));
            c.rx_pos = 0;
            c.rx_n = c.rd_len;
            c.sr0 &= (uint8_t)~0x40U;
            later(0x18 | 0x80 | 0x02, BYTE_US * (c.rd_len + 1U));
        }
    }
}

/* ---- the real register code, on that controller ---- */
#define I2C_ASYNC_FAKE_REGS
#define rd(off)         fake_rd(off)
#define wr(off, v)      fake_wr(off, v)
#define cycles()        (t_us() * 100U)
#include "../../platform/thejas32/i2c_async.c"
#undef rd
#undef wr
#undef cycles

int hal_i2c_init(hal_i2c_bus_t bus, uint32_t hz)
{
    CHECK_EQ(bus, HAL_I2C_BUS_1);
    CHECK_EQ(hz, 400000);
    return 0;
}

/* As on the board: every clock read moves the background transfer on. */
static void on_clock_read(void)
{
    if (in_i2c)
        return;
    in_i2c = true;
    if (boot_at_us != 0U && (int32_t)(t_us() - boot_at_us) >= 0)
    {
        boot_at_us = 0;
        jammed = false;
        present = true;
        esp_boot();
    }
    if (accesses > accesses_max) accesses_max = accesses;
    accesses = 0;
    thejas32_i2c_async_poll();
    if (accesses > accesses_max) accesses_max = accesses;
    accesses = 0;
    in_i2c = false;
}

/* ============================================================================
 * THE FLIGHT LOOP
 * ========================================================================== */
static uint16_t g_throttle = 1000, g_aux1 = 1000;
static uint32_t pass_max_us, link_max_us, ticks_missed;

static void send_rc(void)
{
    const uint16_t ch[14] = { 1500, 1500, g_throttle, 1500, g_aux1, 1000, 1500, 1500,
                              1500, 1500, 1500, 1500, 1500, 1500 };
    uint8_t f[32] = { 0x20, 0x40 };
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 14; i++)
    {
        f[2 + 2 * i] = (uint8_t)ch[i];
        f[3 + 2 * i] = (uint8_t)(ch[i] >> 8);
    }
    for (int i = 0; i < 30; i++) sum = (uint16_t)(sum - f[i]);
    f[30] = (uint8_t)sum;
    f[31] = (uint8_t)(sum >> 8);
    fake_uart_push_rx(HAL_UART_1, f, 32);
}

/* main.c's loop.  Watches what every pass takes. */
static void fly(uint32_t ms)
{
    static uint32_t n;
    for (uint32_t t = 0; t < ms; t += 2U, n++)
    {
        if (n % 4U == 0U)
            send_rc();
        if (n % 2000U == 0U)
        {
            fake_uart_reset_rx();
            fake_uart_tx_clear(HAL_UART_0);
        }
        orchestrator_step();                /* waits for the 2 ms tick */
        uint32_t t0 = t_us();
        tune_link_service();
        uint32_t link = t_us() - t0;
        if (link > link_max_us) link_max_us = link;

        static uint32_t last;
        uint32_t now = t_us();
        uint32_t pass = now - last;
        if (last != 0U && t > 0U && pass > pass_max_us) pass_max_us = pass;
        if (last != 0U && t > 0U && pass > 3000U) ticks_missed++;
        last = now;
        if (n % 50U == 0U)
        {
            static uint8_t sink[16384];
            (void)ils_read(&esp, sink, sizeof(sink));
        }
        if (present && n % 500U == 0U)
        {
            uint8_t f[80], hz[2] = { 100, 0 };
            (void)ils_write(&esp, f, h_build(f, C_PING, NULL, 0));
            (void)ils_write(&esp, f, h_build(f, C_STREAM, hz, 2));
        }
    }
}

static void check_loop(const char *what)
{
    orchestrator_status_t st;
    orchestrator_get_status(&st);
    printf("       %s: longest pass %u us, link %u us of it, %u register accesses at once\n",
           what, pass_max_us, link_max_us, accesses_max);
    CHECK_EQ(ticks_missed, 0);
    CHECK(pass_max_us <= 2200U);
    CHECK(link_max_us <= 150U);
    CHECK(accesses_max <= 80U);
    CHECK_EQ(st.state, g_aux1 > 1500U ? ORCH_STATE_ARMED : ORCH_STATE_DISARMED);
    pass_max_us = link_max_us = accesses_max = ticks_missed = 0;
}

static bool console_has(const char *s)
{
    static char text[FAKE_UART_BUF + 1U];
    uint32_t n = fake_uart_tx_len(HAL_UART_0);
    memcpy(text, fake_uart_tx(HAL_UART_0), n);
    text[n] = '\0';
    return strstr(text, s) != NULL;
}

/* ============================================================================
 * TESTS
 * ========================================================================== */
static void test_self_test_shows_both(void)
{
    preflight_result_t r;

    preflight_run(&r);                      /* neither is there */
    CHECK_EQ(r.gps, PREFLIGHT_WARN);
    CHECK_EQ(r.esp, PREFLIGHT_WARN);
    CHECK(console_has("[WARN] GPS - not working"));
    CHECK(console_has("[WARN] ESP32 on I2C1 - no answer"));

    fake_uart_tx_clear(HAL_UART_0);
    esp_boot();
    present = true;
    preflight_run(&r);
    CHECK_EQ(r.esp, PREFLIGHT_PASS);
    CHECK(console_has("[PASS] ESP32 on I2C1 - connected"));
    CHECK(console_has("ESP32 link "));      /* in the summary too */
}

static uint32_t gps_searches;

static void test_no_gps_disarmed(void)
{
    (void)orchestrator_init();
    params_init();
    tune_link_set_running();
    gps_searches = fake_uart_init_count(HAL_UART_2);
    CHECK(gps_searches >= 4U);              /* the self-test did search */
    fly(5000);                              /* gyro calibration */
    pass_max_us = link_max_us = accesses_max = ticks_missed = 0;
    fly(60000);
    check_loop("60 s disarmed, no GPS");
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), gps_searches);
}

static void test_no_gps_armed(void)
{
    g_aux1 = 2000;
    fly(100);
    g_throttle = 1300;
    fly(30000);
    check_loop("30 s armed, no GPS");
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), gps_searches);
    CHECK(esp_link_up());
}

static void test_no_answer(void)
{
    present = false;
    fly(10000);
    check_loop("10 s armed, ESP32 unplugged");
    CHECK(!esp_link_up());
    present = true;                         /* plugged in again */
    esp_boot();
    fly(1000);
    CHECK(esp_link_up());
}

/* Held low from a random moment on, for 5 s. */
static void test_stuck_bus(void)
{
    for (int i = 0; i < 20; i++)
    {
        fly(20U + 2U * ((uint32_t)rand() % 20U));
        for (int k = rand() % 300; k > 0; k--)
            (void)hal_time_us();
        jammed = true;
        fly(5000);
        CHECK(!esp_link_up());
        jammed = false;
        fly(1000);
        CHECK(esp_link_up());
    }
    check_loop("20 x 5 s armed, bus held low");
}

/* The ESP32 restarts at byte 0, 1, 2 ... of a write, then of a read; once
 * letting go of the bus and once holding it low until it runs again. */
static void test_restart_mid_transfer(void)
{
    int restarts = 0;
    for (int jam = 0; jam < 2; jam++)
        for (int k = 0; k < 118 + 17; k++)
        {
            die_jams = jam != 0;
            die_read = k >= 118;
            die_at_byte = die_read ? k - 118 : k;
            fly(400);                       /* long enough for a full-size packet */
            if (die_at_byte >= 0) { die_at_byte = -1; continue; }
            restarts++;
            fly(1600);
            CHECK(esp_link_up());
        }
    printf("       %d restarts\n", restarts);
    CHECK(restarts > 200);
    check_loop("armed, restart at every byte");
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), gps_searches);
}

int main(void)
{
    srand(1);
    fake_uart_reset();
    fake_flash_reset();
    fake_pwm_reset();
    fake_time_set_us(1000000);
    fake_time_on_read(on_clock_read);
    fake_time_auto_us(20);
    RUN(test_self_test_shows_both);
    fake_time_auto_us(2);
    RUN(test_no_gps_disarmed);
    RUN(test_no_gps_armed);
    RUN(test_no_answer);
    RUN(test_stuck_bus);
    RUN(test_restart_mid_transfer);
    TEST_MAIN_END();
}
