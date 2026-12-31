/***********************************************************************************
 * FILE ID         : esp_link.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Byte pipe to the ESP32 (see esp_link.h)
 ***********************************************************************************/

#include "esp_link.h"
#include "board.h"
#include "hal_errno.h"
#include "hal_i2c.h"
#include "hal_timer.h"
#include "hal_uart.h"

#include <stddef.h>
#include <string.h>

#if PORT_ESP_I2C != PORT_NONE
/* ============================================================================
 * I2C
 * ========================================================================== */

#define K_SYNC              0xA1U
#define K_DATA              0xA2U
#define K_POLL              0xA3U
#define K_REPLY_NEW         0xB0U
#define K_REPLY             0xB1U

#define DATA_MAX            112U        /* packet <= 128, the ESP32's Wire buffer */
#define REPLY_LEN           16U         /* the THEJAS32 receive FIFO */
#define REPLY_DATA_MAX      10U

#define TX_RING             2048U       /* power of two: 0.3 s of the 100 Hz stream */
#define RX_RING             256U        /* power of two */

#define GAP_US              500U        /* the ESP32 prepares its reply */
#define IDLE_MS             10U         /* between rounds with nothing to say */
#define RETRY_MS            5U
#define SEARCH_MS           100U        /* no ESP32: look for it this often */
#define LOST_MS             1000U       /* no good round for this long ... */
#define LOST_ROUNDS         10U         /* ... and this many failures: gone */
#define FIRST_WAIT_MS       50U
#define WRITE_WAIT_MS       100U

typedef enum { L_IDLE, L_WRITE, L_GAP, L_READ } lstate_t;

static struct
{
    bool     open;
    bool     up;
    lstate_t state;
    uint32_t next_ms;               /* L_IDLE: start the next round then */
    uint32_t gap_us;
    uint32_t last_ok_ms;
    uint32_t fails;                 /* in a row */
    uint32_t ok, bad;

    uint8_t  tx_seq;                /* number of the newest data (or SYNC) sent */
    uint8_t  rx_seq;                /* last ESP32 data taken, 0 = none yet */
    uint32_t in_flight;             /* bytes at tx_tail sent, not acknowledged */

    uint8_t  tx[TX_RING];
    uint32_t tx_head, tx_tail;
    uint8_t  rx[RX_RING];
    uint32_t rx_head, rx_tail;

    uint8_t  packet[3U + DATA_MAX + 2U];
    uint8_t  reply[REPLY_LEN];
} g;

/* Four bits at a time: bit by bit, a full packet took 0.15 ms of a 2 ms loop. */
static uint16_t crc16(const uint8_t *d, uint32_t n)
{
    static const uint16_t T[16] =
    {
        0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
        0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    };
    uint32_t crc = 0xFFFFU;
    while (n--)
    {
        uint32_t b = *d++;
        crc = ((crc << 4) & 0xFFFFU) ^ T[(crc >> 12) ^ (b >> 4)];
        crc = ((crc << 4) & 0xFFFFU) ^ T[(crc >> 12) ^ (b & 15U)];
    }
    return (uint16_t)crc;
}

static uint8_t next_seq(uint8_t s)
{
    return s == 255U ? 1U : (uint8_t)(s + 1U);      /* 0 is never used */
}

static int start_write(void)
{
    uint32_t n = 0;

    if (g.up && g.in_flight == 0U && g.tx_head != g.tx_tail)
    {
        uint32_t used = g.tx_head - g.tx_tail;
        g.in_flight = used < DATA_MAX ? used : DATA_MAX;
        g.tx_seq = next_seq(g.tx_seq);
    }
    if (!g.up)
        g.tx_seq = next_seq(g.tx_seq);              /* a new number for every SYNC */

    g.packet[n++] = !g.up ? K_SYNC : g.in_flight != 0U ? K_DATA : K_POLL;
    g.packet[n++] = g.tx_seq;
    g.packet[n++] = g.rx_seq;
    for (uint32_t i = 0; g.up && i < g.in_flight; i++)
        g.packet[n++] = g.tx[(g.tx_tail + i) & (TX_RING - 1U)];
    uint16_t crc = crc16(g.packet, n);
    g.packet[n++] = (uint8_t)crc;
    g.packet[n++] = (uint8_t)(crc >> 8);

    return hal_i2c_xfer_start(BOARD_ESP_I2C_BUS, PORT_ESP_I2C_ADDR, g.packet, NULL, n);
}

static void link_down(void)
{
    g.up = false;
    g.tx_tail = g.tx_head;
    g.in_flight = 0;
    g.rx_seq = 0;
}

static void round_failed(uint32_t now_ms)
{
    g.bad++;
    g.fails++;
    /* Both conditions: a long pause of the main loop alone (the GPS search on
     * the ground takes over a second) is not a lost link. */
    if (g.up && g.fails >= LOST_ROUNDS && (uint32_t)(now_ms - g.last_ok_ms) > LOST_MS)
        link_down();
    g.next_ms = now_ms + (g.up ? RETRY_MS : SEARCH_MS);
    g.state = L_IDLE;
}

/* A reply arrived.  true = the link has just come up. */
static bool handle_reply(uint32_t now_ms)
{
    const uint8_t *r = g.reply;
    uint16_t crc = crc16(r, REPLY_LEN - 2U);
    uint8_t len = r[3];

    if (r[14] != (uint8_t)crc || r[15] != (uint8_t)(crc >> 8) ||
        (r[0] != K_REPLY && r[0] != K_REPLY_NEW) || len > REPLY_DATA_MAX)
    {
        round_failed(now_ms);
        return false;
    }

    if (r[0] == K_REPLY_NEW || (!g.up && r[1] != g.tx_seq))
    {
        /* The ESP32 restarted, or this answers something older than our SYNC. */
        link_down();
        g.next_ms = now_ms + RETRY_MS;
        g.state = L_IDLE;
        return false;
    }

    bool came_up = !g.up;
    g.up = true;
    g.ok++;
    g.fails = 0;
    g.last_ok_ms = now_ms;

    if (g.in_flight != 0U && r[1] == g.tx_seq)
    {
        g.tx_tail += g.in_flight;
        g.in_flight = 0;
    }
    if (len != 0U && r[2] != g.rx_seq && RX_RING - (g.rx_head - g.rx_tail) >= len)
    {
        for (uint8_t i = 0; i < len; i++)
            g.rx[g.rx_head++ & (RX_RING - 1U)] = r[4U + i];
        g.rx_seq = r[2];
    }

    bool more = len != 0U || g.tx_head != g.tx_tail;
    g.next_ms = now_ms + (more ? 0U : IDLE_MS);
    g.state = L_IDLE;
    return came_up;
}

bool esp_link_service(uint32_t now_ms)
{
    if (!g.open)
        return false;

    bool came_up = false;
    int ret;

    switch (g.state)
    {
    case L_WRITE:
        ret = hal_i2c_xfer_result(BOARD_ESP_I2C_BUS);
        if (ret == -EAGAIN)
            return false;
        if (ret != 0)
        {
            round_failed(now_ms);
            return false;
        }
        g.gap_us = hal_time_us();
        g.state = L_GAP;
        return false;

    case L_GAP:
        if ((uint32_t)(hal_time_us() - g.gap_us) < GAP_US)
            return false;
        if (hal_i2c_xfer_start(BOARD_ESP_I2C_BUS, PORT_ESP_I2C_ADDR, NULL, g.reply, REPLY_LEN) != 0)
            round_failed(now_ms);
        else
            g.state = L_READ;
        return false;

    case L_READ:
        ret = hal_i2c_xfer_result(BOARD_ESP_I2C_BUS);
        if (ret == -EAGAIN)
            return false;
        if (ret != 0)
        {
            round_failed(now_ms);
            return false;
        }
        came_up = handle_reply(now_ms);
        break;                          /* and start the next round right away */

    case L_IDLE:
    default:
        break;
    }

    /* After came_up the caller first queues what the ESP32 must see first. */
    if (!came_up && (int32_t)(now_ms - g.next_ms) >= 0)
    {
        if (start_write() != 0)
            round_failed(now_ms);
        else
            g.state = L_WRITE;
    }
    return came_up;
}

void esp_link_init(void)
{
    uint32_t start = (uint32_t)hal_time_ms();

    memset(&g, 0, sizeof(g));
    g.tx_seq = (uint8_t)hal_time_us();  /* differs from the last power-on */
    g.next_ms = start;
    if (hal_i2c_init(BOARD_ESP_I2C_BUS, PORT_ESP_I2C_HZ) != 0)
        return;
    g.open = true;

    /* An ESP32 that is already running answers in a few ms: wait for it, so it
     * gets the self-test from the first line. */
    while (!esp_link_service((uint32_t)hal_time_ms()) &&
           (uint32_t)((uint32_t)hal_time_ms() - start) < FIRST_WAIT_MS)
        (void)hal_timer_delay_us(100);
}

int esp_link_write_nb(const uint8_t *data, uint32_t len)
{
    if (!g.up)
        return -ENODEV;
    if (len > TX_RING - (g.tx_head - g.tx_tail))
        return -EAGAIN;
    for (uint32_t i = 0; i < len; i++)
        g.tx[g.tx_head++ & (TX_RING - 1U)] = data[i];
    return (int)len;
}

int esp_link_write(const uint8_t *data, uint32_t len)
{
    uint32_t start = (uint32_t)hal_time_ms();
    int ret;

    while ((ret = esp_link_write_nb(data, len)) == -EAGAIN)
    {
        uint32_t now = (uint32_t)hal_time_ms();
        if ((uint32_t)(now - start) >= WRITE_WAIT_MS)
            break;
        (void)esp_link_service(now);
        (void)hal_timer_delay_us(100);
    }
    return ret;
}

int esp_link_read(uint8_t *data, uint32_t max)
{
    uint32_t n = 0;
    while (n < max && g.rx_tail != g.rx_head)
        data[n++] = g.rx[g.rx_tail++ & (RX_RING - 1U)];
    return (int)n;
}

uint32_t esp_link_tx_pending(void)  { return g.tx_head - g.tx_tail; }
bool esp_link_up(void)              { return g.up; }
uint32_t esp_link_rounds_ok(void)   { return g.ok; }
uint32_t esp_link_rounds_bad(void)  { return g.bad; }

#elif PORT_ESP_UART != PORT_NONE
/* ============================================================================
 * UART, 250000 8N1: exact on both sides, 100 MHz / (16 * 250000) = 25 and
 * 80 MHz / 250000 = 320 on the ESP32.
 * ========================================================================== */

void esp_link_init(void)
{
    const hal_uart_config_t cfg =
        { .baud_rate = 250000U, .data_bits = 8, .stop_bits = 1, .parity = false };
    (void)hal_uart_init(BOARD_ESP_UART, &cfg);
}

bool esp_link_service(uint32_t now_ms)
{
    (void)now_ms;
    return false;
}

int esp_link_write_nb(const uint8_t *data, uint32_t len)
{
    return hal_uart_write_nb(BOARD_ESP_UART, data, len);
}

int esp_link_write(const uint8_t *data, uint32_t len)
{
    return hal_uart_write(BOARD_ESP_UART, data, len);
}

int esp_link_read(uint8_t *data, uint32_t max)
{
    return hal_uart_read(BOARD_ESP_UART, data, max, 0);
}

uint32_t esp_link_tx_pending(void)  { return hal_uart_tx_pending(BOARD_ESP_UART); }
bool esp_link_up(void)              { return false; }
uint32_t esp_link_rounds_ok(void)   { return 0; }
uint32_t esp_link_rounds_bad(void)  { return 0; }

#else
/* ============================================================================
 * NO ESP32
 * ========================================================================== */

void esp_link_init(void) { }
bool esp_link_service(uint32_t now_ms) { (void)now_ms; return false; }
int esp_link_write_nb(const uint8_t *data, uint32_t len) { (void)data; (void)len; return -ENODEV; }
int esp_link_write(const uint8_t *data, uint32_t len) { (void)data; (void)len; return -ENODEV; }
int esp_link_read(uint8_t *data, uint32_t max) { (void)data; (void)max; return 0; }
uint32_t esp_link_tx_pending(void)  { return 0; }
bool esp_link_up(void)              { return false; }
uint32_t esp_link_rounds_ok(void)   { return 0; }
uint32_t esp_link_rounds_bad(void)  { return 0; }

#endif
