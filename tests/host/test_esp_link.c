/***********************************************************************************
 * FILE ID         : test_esp_link.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test: the ESP32 link over I2C, both halves together.
 *
 * The real esp_link.c and tune_link.c talk to the real ESP32 half
 * (tools/tuner/lattice_esp32/i2c_link_slave.h) over a pretend I2C bus with the
 * timing of 400 kHz.  The bus can lose the ESP32, damage packets and freeze the
 * ESP32 the way a flash write does.  What it cannot show is the electrical side
 * and the THEJAS32 registers: that is tests/esp32_link.c on the board.
 ***********************************************************************************/
#include "tune_link_helpers.h"
#include "fake_orchestrator.h"
#include "esp_link.h"
#include "events.h"
#include "hal_errno.h"
#include "hal_i2c.h"
#include "hal_timer.h"
#include "board.h"
#include "../../tools/tuner/lattice_esp32/i2c_link_slave.h"

#include <stdlib.h>

/* ============================================================================
 * THE BUS AND THE ESP32
 * ========================================================================== */
#define BYTE_NS         22500U          /* 9 bits at 400 kHz */

static i2c_link_slave_t esp;
static uint8_t  esp_rx[16384];
static uint8_t  fifo[ILS_REPLY_LEN];    /* the ESP32's transmit FIFO */
static bool     present;
static uint32_t frozen_until_us;        /* flash write: no interrupts served */
static uint32_t damage_percent;
static uint32_t transfers;

static uint32_t busy_until_us;
static int      result;

static void esp_boot(void)
{
    memset(&esp, 0, sizeof(esp));
    esp.rx = esp_rx;
    esp.rx_size = sizeof(esp_rx);
    ils_reply(&esp, fifo);
}

int hal_i2c_init(hal_i2c_bus_t bus, uint32_t hz)
{
    CHECK_EQ(bus, HAL_I2C_BUS_1);
    CHECK_EQ(hz, 400000);
    return 0;
}

static bool running(void) { return (int32_t)(hal_time_us() - busy_until_us) < 0; }

int hal_i2c_xfer_start(hal_i2c_bus_t bus, uint8_t addr, const uint8_t *tx, uint8_t *rx, uint32_t len)
{
    CHECK_EQ(bus, HAL_I2C_BUS_1);
    CHECK_EQ(addr, PORT_ESP_I2C_ADDR);
    CHECK((tx == NULL) != (rx == NULL));
    CHECK(len <= (tx ? 128U : 16U));
    if (running())
        return -EAGAIN;

    transfers++;
    busy_until_us = hal_time_us() + 100U + (len + 1U) * BYTE_NS / 1000U;
    result = present ? 0 : -ENXIO;
    if (!present)
        return 0;

    bool frozen = (int32_t)(hal_time_us() - frozen_until_us) < 0;
    bool damage = (uint32_t)(rand() % 100) < damage_percent;
    if (tx != NULL)
    {
        uint8_t p[128];
        memcpy(p, tx, len);
        if (damage)
            p[(uint32_t)rand() % len] ^= (uint8_t)(1 + rand() % 255);
        if (!frozen)
        {
            ils_on_packet(&esp, p, len);
            ils_reply(&esp, fifo);
        }
    }
    else
    {
        memcpy(rx, fifo, len);
        if (damage)
            rx[(uint32_t)rand() % len] ^= (uint8_t)(1 + rand() % 255);
        memset(fifo, rand() % 2 ? 0xFF : 0x00, sizeof(fifo));   /* empty until the next write */
    }
    return 0;
}

int hal_i2c_xfer_result(hal_i2c_bus_t bus) { CHECK_EQ(bus, HAL_I2C_BUS_1); return running() ? -EAGAIN : result; }

/* ============================================================================
 * HELPERS
 * ========================================================================== */
#define LOOP_US 2000U                   /* the 500 Hz control loop */

static frame_t F[4000];
static uint8_t raw[65536];

static void loop_ms(uint32_t ms)        /* the main loop, with tune_link */
{
    for (uint32_t t = 0; t < ms * 1000U; t += LOOP_US)
    {
        (void)hal_timer_delay_us(LOOP_US);
        tune_link_service();
    }
}

/* All complete frames the ESP32 has received; a cut one waits for its rest. */
static int esp_frames(int *junk)
{
    static uint32_t have;
    have += (uint32_t)ils_read(&esp, raw + have, sizeof(raw) - have);
    uint32_t whole = 0;
    while (whole + 6U <= have && whole + 6U + raw[whole + 3U] <= have)
        whole += 6U + raw[whole + 3U];

    fake_uart_tx_clear(HAL_UART_2);     /* only used here to reuse the frame parser */
    (void)hal_uart_write(HAL_UART_2, raw, whole);
    have -= whole;
    memmove(raw, raw + whole, have);
    return h_frames(HAL_UART_2, F, 4000, junk);
}

static void esp_send(uint8_t type, const uint8_t *p, uint8_t len)
{
    uint8_t f[80];
    uint32_t n = h_build(f, type, p, len);
    CHECK(ils_write(&esp, f, n));
}

/* ============================================================================
 * TESTS
 * ========================================================================== */
static void test_default_ports(void)
{
    CHECK_EQ(BOARD_RC_UART, HAL_UART_1);
    CHECK_EQ(BOARD_GPS_UART, HAL_UART_2);
    CHECK_EQ(BOARD_GPS_ENABLED, 1);
    CHECK_EQ(BOARD_ESP_I2C_BUS, HAL_I2C_BUS_1);
    CHECK_EQ(BOARD_I2C_COMPASS_BUS, HAL_I2C_BUS_0);
    CHECK_EQ(BOARD_I2C_IMU_BUS, HAL_I2C_BUS_0);
    CHECK_EQ(BOARD_SPI_IMU_BUS, HAL_SPI_BUS_1);
    CHECK_EQ(BOARD_SPI_BARO_BUS, HAL_SPI_BUS_2);
}

/* No ESP32: start-up is not held up, nothing blocks, USB works. */
static void test_without_esp(void)
{
    present = false;
    uint32_t t0 = hal_time_us();
    tune_link_begin_startup();
    CHECK(hal_time_us() - t0 <= 51000U);

    t0 = hal_time_us();
    tune_link_text("hello\r\n", 7);
    CHECK_EQ(hal_time_us() - t0, 0);
    tune_link_set_running();

    uint32_t before = transfers;
    loop_ms(1000);
    CHECK(transfers - before <= 11U);           /* only looks for it 10 times a second */

    fake_uart_tx_clear(UART_USB);
    h_send(UART_USB, C_PING, NULL, 0);
    loop_ms(10);
    int n = h_frames(UART_USB, F, 4000, NULL);
    CHECK(h_find_ack(F, n, C_PING) != NULL);
}

/* The ESP32 opens its log on the first heartbeat, so that must come first. */
static void test_heartbeat_first(void)
{
    events_post(EV_NOTICE, EV_BOOT, 0, 0);
    esp_boot();
    present = true;
    loop_ms(400);
    int junk;
    int n = esp_frames(&junk);
    CHECK_EQ(junk, 0);
    CHECK(n >= 2);
    CHECK_EQ(F[0].type, T_HEARTBEAT);
    CHECK(h_find(F, n, T_EVENT) != NULL);       /* posted while the ESP32 was away */
}

static void test_commands(void)
{
    esp_send(C_PING, NULL, 0);
    esp_send(C_LIST, NULL, 0);
    loop_ms(600);
    int junk, n = esp_frames(&junk), params = 0;
    CHECK_EQ(junk, 0);
    CHECK(h_find_ack(F, n, C_PING) != NULL);
    for (int i = 0; i < n; i++)
        if (F[i].type == T_PARAM) params++;
    const frame_t *p = h_find(F, n, T_PARAM);
    CHECK(p != NULL);
    if (p) CHECK_EQ(params, h_u16(p->p + 2));   /* the whole list */
}

static void stream(uint32_t seconds, uint8_t hz_wanted, bool freezes)
{
    uint8_t hz[2] = { hz_wanted, 0 };
    esp_send(C_STREAM, hz, 2);
    loop_ms(100);
    (void)esp_frames(NULL);

    uint32_t last = 0, lost = 0, got = 0;
    for (uint32_t t = 0; t < seconds * 1000U; t += 2U)
    {
        if (t % 1000U == 0U)
            esp_send(C_PING, NULL, 0);
        if (freezes && t % 1000U == 500U)
            frozen_until_us = hal_time_us() + 100000U;
        (void)hal_timer_delay_us(LOOP_US);
        g_fake_orch.tick_count++;
        tune_link_service();
        if (t % 100U != 0U)
            continue;
        int junk, n = esp_frames(&junk);
        CHECK_EQ(junk, 0);
        for (int i = 0; i < n; i++)
        {
            if (F[i].type != T_SAMPLE) continue;
            uint32_t c = h_u32(F[i].p);
            if (got++ && c - last > 500U / hz_wanted) lost++;
            last = c;
        }
    }
    printf("       %u Hz%s: %u samples, %u gaps\n", hz_wanted, freezes ? ", 100 ms freeze every s" : "", got, lost);
    CHECK(got >= seconds * hz_wanted * 98U / 100U);
    CHECK_EQ(lost, 0);
}

/* The board itself must drop nothing: heartbeat field tx_dropped. */
static uint16_t dropped_total(void)
{
    (void)esp_frames(NULL);
    loop_ms(600);
    int n = esp_frames(NULL);
    const frame_t *hb = h_find(F, n, T_HEARTBEAT);
    CHECK(hb != NULL);
    return hb ? h_u16(hb->p + 16) : 0xFFFFU;
}

static void test_stream_100hz(void)
{
    uint16_t before = dropped_total();
    stream(20, 100, false);
    CHECK_EQ(dropped_total(), before);
}

static void test_stream_max_rate(void)
{
    uint16_t before = dropped_total();
    stream(20, ESP_LINK_MAX_STREAM_HZ, false);
    CHECK_EQ(dropped_total(), before);
}

/* While the ESP32 erases flash it hears nothing; the board's queue holds on. */
static void test_stream_through_flash_writes(void)
{
    uint16_t before = dropped_total();
    stream(20, 100, true);
    CHECK_EQ(dropped_total(), before);
}

/* A long pause of the loop (GPS search, 1.3 s) is not a lost link. */
static void test_long_pause(void)
{
    loop_ms(100);
    (void)hal_timer_delay_ms(1300);
    loop_ms(20);
    CHECK(esp_link_write_nb((const uint8_t *)"", 0) == 0);
}

static void test_esp_restart(void)
{
    esp_boot();
    loop_ms(500);
    int junk, n = esp_frames(&junk);
    CHECK_EQ(junk, 0);
    CHECK(n > 0);
    CHECK_EQ(F[0].type, T_HEARTBEAT);
}

/* Unplugged: noticed within ~1-2 s; plugged in again: works again. */
static void test_unplug(void)
{
    present = false;
    loop_ms(2000);
    CHECK_EQ(esp_link_write_nb((const uint8_t *)"x", 1), -ENODEV);
    present = true;                             /* the ESP32 kept running */
    loop_ms(500);
    CHECK_EQ(esp_link_write_nb((const uint8_t *)"", 0), 0);
}

/* 10 % of all packets damaged, plus freezes: every byte arrives once and in
 * order, in both directions. */
static void test_damaged_packets(void)
{
    loop_ms(100);
    (void)ils_read(&esp, raw, sizeof(raw));
    (void)esp_link_read(raw, 256);
    damage_percent = 10;

    uint32_t out_tx = 0, out_rx = 0, in_tx = 0, in_rx = 0, wrong = 0;
    for (uint32_t t = 0; t < 60000U; t += 2U)
    {
        if (t % 3000U == 0U)
            frozen_until_us = hal_time_us() + 60000U;
        (void)hal_timer_delay_us(LOOP_US);
        CHECK(!esp_link_service((uint32_t)hal_time_ms()));      /* never thinks the ESP32 restarted */

        uint8_t b[16];
        for (int i = 0; i < 8; i++) b[i] = (uint8_t)((out_tx + (uint32_t)i) * 31U >> 3);
        if (t < 58000U && esp_link_write_nb(b, 8) == 8) out_tx += 8;
        for (int i = 0; i < 1; i++) b[i] = (uint8_t)(in_tx * 17U >> 2);
        if (t < 58000U && t % 4U == 0U && ils_write(&esp, b, 1)) in_tx++;

        size_t n = ils_read(&esp, raw, sizeof(raw));
        for (size_t i = 0; i < n; i++, out_rx++)
            if (raw[i] != (uint8_t)(out_rx * 31U >> 3)) wrong++;
        int m = esp_link_read(raw, 256);
        for (int i = 0; i < m; i++, in_rx++)
            if (raw[i] != (uint8_t)(in_rx * 17U >> 2)) wrong++;
    }
    damage_percent = 0;
    printf("       to ESP32 %u of %u bytes, from ESP32 %u of %u, rounds bad %u of %u\n", out_rx, out_tx,
           in_rx, in_tx, esp_link_rounds_bad(), esp_link_rounds_ok() + esp_link_rounds_bad());
    CHECK_EQ(wrong, 0);
    CHECK_EQ(out_rx, out_tx);
    CHECK_EQ(in_rx, in_tx);
    CHECK(out_tx > 200000U);
}

int main(void)
{
    srand(1);
    fake_uart_reset();
    fake_flash_reset();
    fake_orch_reset();
    fake_time_set_us(1000000);
    esp_boot();
    RUN(test_default_ports);
    RUN(test_without_esp);
    RUN(test_heartbeat_first);
    RUN(test_commands);
    RUN(test_stream_100hz);
    RUN(test_stream_max_rate);
    RUN(test_stream_through_flash_writes);
    RUN(test_long_pause);
    RUN(test_esp_restart);
    RUN(test_unplug);
    RUN(test_damaged_packets);
    TEST_MAIN_END();
}
