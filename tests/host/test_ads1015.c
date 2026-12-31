/* Host tests for platform/thejas32/adc_bus.c and devices/ads1015/ads1015.c.
 *
 * Below them: a fake I2C controller with an ADS1015 on it.  Time moves only
 * between polls, so a busy-wait in the driver would never end; the fake stops
 * the test when one poll touches the registers too often. */
#include "test.h"
#include <stdlib.h>
#include "ads1015.h"
#include "battery.h"

#define ADC_BUS_HOST_TEST
#include "adc_bus.c"

/* ---- fake controller + chip ---- */
static uint32_t now_us;
static struct
{
    bool     chip;              /* fitted */
    bool     stuck;             /* controller never finishes a byte */
    bool     never_ready;       /* conversion never ends */
    bool     deaf_config;       /* config writes are lost (another chip) */
    int      nack_byte;         /* refuse this data byte, -1 = none */

    uint32_t input_uv[4];
    uint8_t  pointer;
    uint16_t config, result;
    uint32_t conv_end_us;

    bool     in_write, started, stopped, nack;
    uint32_t start_us, byte_us, stop_us;
    bool     byte_busy, byte_nack;
    uint8_t  got[8];
    uint32_t got_n;
    uint8_t  read_len, rx[16];
    uint32_t rx_n, rx_pos;
    bool     reading;
    uint32_t accesses, max_accesses, order_errors, starts;
} f;

static void chip_write_done(void)
{
    if (f.got_n < 2U)
        return;
    f.pointer = f.got[1];
    if (f.got_n == 4U && f.pointer == 1U && !f.deaf_config)
    {
        f.config = (uint16_t)((f.got[2] << 8) | f.got[3]);
        if (f.config & 0x8000U)
        {
            uint32_t mux = (f.config >> 12) & 7U;
            uint32_t uv = mux >= 4U ? f.input_uv[mux - 4U] : 0U;
            uint32_t counts = uv / 2000U;           /* 2 mV per count */
            f.result = (uint16_t)((counts > 2047U ? 2047U : counts) << 4);
            f.conv_end_us = now_us + 700U;          /* 1600 SPS -10% */
        }
    }
}

static bool passed(uint32_t since, uint32_t us) { return (uint32_t)(now_us - since) >= us; }

static void count_access(void)
{
    if (++f.accesses > 100U)
    {
        printf("  FAIL a single poll does not return\n");
        exit(1);
    }
}

static uint8_t rd(uint32_t off)
{
    count_access();
    if (off == REG_SR0)
    {
        uint8_t v = SR0_TXFFE;
        bool byte_done = !f.byte_busy || (!f.stuck && passed(f.byte_us, 80));
        if (byte_done) v |= SR0_TXC;
        if (f.started && passed(f.start_us, 10)) v |= SR0_STAS;
        if (f.stopped && passed(f.stop_us, 20)) v |= SR0_STPS;
        if (f.reading && !f.byte_nack && !f.stuck && passed(f.byte_us, 90U + 90U * f.read_len))
            v |= SR0_RXC | SR0_STPS;
        if (!(v & SR0_RXC) || f.rx_pos >= f.rx_n) v |= SR0_RXFFE;
        return v;
    }
    if (off == REG_SR1)     /* the ACK is known 10 us after TxC */
        return (f.byte_busy && f.byte_nack && passed(f.byte_us, 90)) ? SR1_NACK : 0;
    if (off == REG_RXFF)
        return f.rx_pos < f.rx_n ? f.rx[f.rx_pos++] : 0xEE;
    return 0;
}

static void wr(uint32_t off, uint8_t v)
{
    count_access();
    if (off == REG_TXCLR)
        f.byte_busy = false;
    else if (off == REG_CR && (v & CR_START))
    {
        f.starts++;
        f.started = true;
        f.start_us = now_us;
        f.stopped = false;
        f.got_n = 0;
        f.reading = (v >> 2) != 0U;
        f.read_len = v >> 2;
        f.rx_pos = f.rx_n = 0;
    }
    else if (off == REG_CR && (v & CR_STOP))
    {
        if (f.started && !f.reading)
            chip_write_done();
        f.started = false;
        f.stopped = true;
        f.stop_us = now_us;
    }
    else if (off == REG_TXFF)
    {
        if (!f.started || (!f.reading && !passed(f.start_us, 10)) ||
            (f.byte_busy && !passed(f.byte_us, 90)))
            f.order_errors++;
        f.byte_busy = true;
        f.byte_us = now_us;
        if (f.got_n < sizeof(f.got))
            f.got[f.got_n++] = v;
        f.byte_nack = !f.chip || (f.got_n == 1U && (v >> 1) != 0x48U) ||
                      (f.nack_byte >= 0 && f.got_n == (uint32_t)f.nack_byte + 2U);
        if (f.reading)
        {
            uint16_t w = f.result;
            if (f.pointer == 1U)
            {
                bool done = !f.never_ready && (int32_t)(now_us - f.conv_end_us) >= 0;
                w = (uint16_t)((f.config & 0x7FFFU) | (done ? 0x8000U : 0U));
            }
            f.rx[0] = (uint8_t)(w >> 8);
            f.rx[1] = (uint8_t)w;
            f.rx_n = 2;
        }
    }
}

/* ---- helpers ---- */
static ads1015_t dev;

static void setup(uint8_t mask)
{
    memset(&f, 0, sizeof(f));
    memset(&g, 0, sizeof(g));
    f.chip = true;
    f.nack_byte = -1;
    f.config = 0x8583;
    f.conv_end_us = now_us;
    CHECK_EQ(ads1015_init(&dev, mask, now_us), 0);
}

static void run_ms(uint32_t ms)     /* one poll per 2 ms tick, as in flight */
{
    for (uint32_t t = 0; t < ms; t += 2)
    {
        now_us += 2000;
        f.accesses = 0;
        ads1015_poll(&dev, now_us);
        if (f.accesses > f.max_accesses)
            f.max_accesses = f.accesses;
    }
}

static void test_clock_registers(void)
{
    CHECK_EQ(hal_adc_bus_init(0), -EINVAL);
    CHECK_EQ(hal_adc_bus_init(400001), -EINVAL);
    CHECK_EQ(hal_adc_bus_init(100000), 0);
    CHECK_EQ(hal_adc_bus_poll(0, NULL), -EINVAL);   /* nothing started */
}

static void test_reads_voltage(void)
{
    int32_t mv;
    setup(0x01);
    f.input_uv[0] = 2546000;
    CHECK(!ads1015_online(&dev));
    run_ms(60);
    CHECK(ads1015_online(&dev));
    CHECK(ads1015_take(&dev, 0, &mv));
    CHECK_EQ(mv, 2546);
    CHECK(!ads1015_take(&dev, 0, &mv));             /* only once */
    CHECK_EQ(f.config, 0xC383);                     /* TI table 8-4, by hand */
    CHECK_EQ(f.order_errors, 0);
    CHECK_EQ(dev.error_count, 0);
}

static void test_two_channels_stay_apart(void)
{
    int32_t v0 = 0, v1 = 0;
    setup(0x03);
    f.input_uv[0] = 2400000;
    f.input_uv[1] = 600000;
    for (int i = 0; i < 20; i++)
    {
        run_ms(120);
        CHECK(ads1015_take(&dev, 0, &v0));
        CHECK(ads1015_take(&dev, 1, &v1));
        CHECK_EQ(v0, 2400);
        CHECK_EQ(v1, 600);
    }
    CHECK(!ads1015_take(&dev, 2, &v0));
    CHECK(!ads1015_take(&dev, 9, &v0));
}

static void test_rate_and_work_per_tick(void)
{
    int32_t mv;
    int n = 0;
    setup(0x01);
    for (int i = 0; i < 500; i++)
    {
        run_ms(2);
        n += ads1015_take(&dev, 0, &mv);
    }
    printf("       %d readings/s, at most %u register accesses per tick\n",
           n, f.max_accesses);
    CHECK(n >= 15 && n <= 21);
    CHECK(f.max_accesses <= 8);
}

static void test_no_chip(void)
{
    int32_t mv;
    setup(0x01);
    f.chip = false;
    run_ms(5000);
    CHECK(!ads1015_online(&dev));
    CHECK(!ads1015_take(&dev, 0, &mv));
    CHECK_EQ(dev.last_error, -ENXIO);
    CHECK(f.starts <= 10);                          /* backs off */
    CHECK(f.max_accesses <= 8);
    f.chip = true;                                  /* contact comes back */
    run_ms(1200);
    CHECK(ads1015_online(&dev));
    CHECK(ads1015_take(&dev, 0, &mv));
}

static void test_bus_stuck(void)
{
    int32_t mv;
    setup(0x01);
    run_ms(200);
    CHECK(ads1015_online(&dev));
    (void)ads1015_take(&dev, 0, &mv);
    f.stuck = true;
    run_ms(3000);
    CHECK(!ads1015_online(&dev));
    CHECK_EQ(dev.last_error, -ETIMEDOUT);
    CHECK(f.max_accesses <= 8);
    f.stuck = false;
    run_ms(1200);
    CHECK(ads1015_online(&dev));
}

static void test_faults_give_no_reading(void)
{
    int32_t mv;
    setup(0x01);
    f.never_ready = true;
    run_ms(2000);
    CHECK(!ads1015_take(&dev, 0, &mv));
    CHECK_EQ(dev.last_error, -ETIMEDOUT);

    setup(0x01);
    f.deaf_config = true;
    run_ms(2000);
    CHECK(!ads1015_take(&dev, 0, &mv));
    CHECK_EQ(dev.last_error, -ENODEV);

    setup(0x01);
    f.nack_byte = 1;
    run_ms(2000);
    CHECK(!ads1015_take(&dev, 0, &mv));
    CHECK_EQ(dev.last_error, -EIO);

    setup(0x00 | 0x01);
    CHECK_EQ(ads1015_init(&dev, 0, now_us), -EINVAL);
    run_ms(100);                                    /* harmless after a bad init */
    CHECK_EQ(f.starts, 0);
}

static void test_late_caller(void)      /* loop stalled 100 ms in every step */
{
    int32_t mv;
    setup(0x01);
    f.input_uv[0] = 1000000;
    for (int i = 0; i < 40; i++)
    {
        now_us += 100000;
        f.accesses = 0;
        ads1015_poll(&dev, now_us);
    }
    CHECK(ads1015_take(&dev, 0, &mv));
    CHECK_EQ(mv, 1000);
    CHECK_EQ(dev.error_count, 0);
}

static void test_clock_wrap(void)
{
    int32_t mv;
    now_us = UINT32_MAX - 20000U;
    setup(0x01);
    run_ms(200);
    CHECK(ads1015_take(&dev, 0, &mv));
    CHECK_EQ(dev.error_count, 0);
}

/* Chip, driver and battery module together. */
static void test_pack_voltage_end_to_end(void)
{
    battery_t b;
    battery_config_t c;
    battery_status_t st;
    battery_default_config(&c);
    CHECK(battery_init(&b, &c));
    setup(0x01);
    f.input_uv[0] = 2545454;                        /* 16.8 V / 6.6 */
    for (int i = 0; i < 1500; i++)
    {
        run_ms(2);
        battery_input_t in = { 0 };
        in.volt_new = ads1015_take(&dev, 0, &in.volt_pin_mv);
        battery_update(&b, &in, now_us / 1000U);
    }
    battery_get(&b, &st);
    CHECK_EQ(st.state, BATTERY_OK);
    CHECK(st.voltage_mv >= 16780 && st.voltage_mv <= 16820);

    f.chip = false;
    for (int i = 0; i < 1500; i++)
    {
        run_ms(2);
        battery_input_t in = { .armed = true };
        in.volt_new = ads1015_take(&dev, 0, &in.volt_pin_mv);
        battery_update(&b, &in, now_us / 1000U);
    }
    battery_get(&b, &st);
    CHECK_EQ(st.state, BATTERY_UNKNOWN);
}

int main(void)
{
    RUN(test_clock_registers);
    RUN(test_reads_voltage);
    RUN(test_two_channels_stay_apart);
    RUN(test_rate_and_work_per_tick);
    RUN(test_no_chip);
    RUN(test_bus_stuck);
    RUN(test_faults_give_no_reading);
    RUN(test_late_caller);
    RUN(test_clock_wrap);
    RUN(test_pack_voltage_end_to_end);
    TEST_MAIN_END();
}
