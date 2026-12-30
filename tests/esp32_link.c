/***********************************************************************************
 * FILE ID         : esp32_link.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : ESP32 link test on the port set in board/ports.h: frames both ways, CRC errors, gaps, throughput
 *
 * Tests the ARIES <-> ESP32 wire (I2C1 unless ports.h says otherwise; the real
 * app/src/esp_link.c moves the bytes) with the normal
 * ESP32 logger firmware (tools/tuner/lattice_esp32) on the other end, nothing
 * else running on the ARIES:
 *   ARIES -> ESP32: a protocol-3 heartbeat every 200 ms and a SAMPLE frame
 *                   every 10 ms (100 Hz, counter inside), like the flight firmware
 *   ESP32 -> ARIES: the ESP32 pings once a second and asks for the stream;
 *                   this test answers like the flight firmware and measures
 *                   frames received, CRC errors and the longest silence.
 * A silence over 1.5 s means the ESP32 stalled (or a wire is loose): the
 * flight firmware stops streaming after 3 s of silence, which shows up as
 * gaps in the flight logs.
 *
 * Run:  make flash TEST=esp32_link   then   make monitor  (or picocom 115200)
 * Verdict after 60 s, then a status line every 5 s (leave it running and
 * open the ESP32 status page: "frames" rising, "bad" 0).  No motors.
 ***********************************************************************************/
#include "test_console.h"
#include "esp_link.h"

#if PORT_ESP_I2C != PORT_NONE
#define WIRE            "I2C" PORT_TEXT(PORT_ESP_I2C)
#define WIRING          "SDA -> ESP32 GPIO21, SCL -> GPIO22, pull-ups to 3.3 V, common GND; LINK_USE_I2C 1 in the sketch"
#elif PORT_ESP_UART != PORT_NONE
#define WIRE            "UART" PORT_TEXT(PORT_ESP_UART)
#define WIRING          "ARIES TX -> ESP32 GPIO16, ARIES RX <- GPIO17, common GND; LINK_USE_I2C 0 in the sketch"
#else
#error "ports.h: no port for the ESP32, nothing to test"
#endif
#define VERDICT_S       60U
#define STALL_MS        1500U

#define T_HEARTBEAT     0x01U
#define T_SAMPLE        0x02U
#define T_ACK           0x11U
#define T_PING          0x81U
#define T_STREAM        0x85U

/* ---- framing (A5 5A type len payload crc16-CCITT-FALSE) ---------------- */
static uint16_t crc_step(uint16_t crc, uint8_t b)
{
    crc ^= (uint16_t)b << 8;
    for (int i = 0; i < 8; i++)
        crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    return crc;
}

static uint8_t g_tx[80];

static void send_frame(uint8_t type, const uint8_t *p, uint8_t len)
{
    g_tx[0] = 0xA5; g_tx[1] = 0x5A; g_tx[2] = type; g_tx[3] = len;
    memcpy(&g_tx[4], p, len);
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 2; i < 4U + len; i++)
        crc = crc_step(crc, g_tx[i]);
    g_tx[4 + len] = (uint8_t)crc;
    g_tx[5 + len] = (uint8_t)(crc >> 8);
    (void)esp_link_write(g_tx, 6U + len);
}

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }

/* ---- receive side ------------------------------------------------------- */
static struct
{
    uint8_t  state, type, len, pos, buf[64];
    uint16_t crc;
} rx;

static uint32_t g_frames, g_pings, g_streams, g_bad, g_bytes;
static uint32_t g_last_frame_ms, g_longest_gap_ms, g_stalls;
static uint16_t g_stream_hz;

static void on_frame(uint8_t type, const uint8_t *p, uint8_t len, uint32_t now)
{
    uint32_t gap = g_frames ? now - g_last_frame_ms : 0;
    if (gap > g_longest_gap_ms) g_longest_gap_ms = gap;
    if (gap > STALL_MS) g_stalls++;
    g_last_frame_ms = now;
    g_frames++;

    uint8_t ack[4] = { type, 0, 0, 0 };
    if (type == T_PING)
    {
        g_pings++;
        send_frame(T_ACK, ack, 4);
    }
    else if (type == T_STREAM && len >= 2)
    {
        g_streams++;
        g_stream_hz = (uint16_t)(p[0] | (p[1] << 8));
        send_frame(T_ACK, ack, 4);
    }
}

static void rx_byte(uint8_t b, uint32_t now)
{
    g_bytes++;
    switch (rx.state)
    {
    case 0: if (b == 0xA5) rx.state = 1; break;
    case 1: rx.state = (b == 0x5A) ? 2 : (b == 0xA5 ? 1 : 0); break;
    case 2: rx.type = b; rx.crc = crc_step(0xFFFFU, b); rx.state = 3; break;
    case 3:
        if (b > 64) { g_bad++; rx.state = 0; break; }
        rx.len = b; rx.pos = 0; rx.crc = crc_step(rx.crc, b);
        rx.state = b ? 4 : 5;
        break;
    case 4:
        rx.buf[rx.pos++] = b; rx.crc = crc_step(rx.crc, b);
        if (rx.pos >= rx.len) rx.state = 5;
        break;
    case 5:
        if (b != (uint8_t)rx.crc) { g_bad++; rx.state = 0; break; }
        rx.state = 6;
        break;
    case 6:
        rx.state = 0;
        if (b != (uint8_t)(rx.crc >> 8)) { g_bad++; break; }
        on_frame(rx.type, rx.buf, rx.len, now);
        break;
    default: rx.state = 0; break;
    }
}

/* ---- main --------------------------------------------------------------- */
int main(void)
{
    tc_init();
    hal_timer_delay_ms(300);
    tc_print("\r\n==== Lattice hardware test: ESP32 link (" WIRE ") ====\r\n");
    tc_print("  Needs the ESP32 logger firmware running.  Wiring:\r\n  " WIRING "\r\n");

    esp_link_init();

    uint32_t t_start = (uint32_t)hal_time_ms();
    uint32_t last_hb = t_start, last_sample = t_start, last_report = t_start;
    uint32_t samples_sent = 0;
    bool verdict_done = false;

    for (;;)
    {
        uint32_t now = (uint32_t)hal_time_ms();
        uint8_t buf[32];
        (void)esp_link_service(now);
        int n = esp_link_read(buf, sizeof(buf));
        for (int i = 0; i < n; i++)
            rx_byte(buf[i], now);

        if (now - last_hb >= 200U)
        {
            last_hb = now;
            uint8_t hb[23];
            memset(hb, 0, sizeof(hb));
            hb[0] = 3;                      /* protocol */
            hb[1] = 2;                      /* DISARMED */
            hb[2] = 0x06;                   /* imu ok, rc ok */
            put32(&hb[4], now);
            put16(&hb[8], g_stream_hz);
            put16(&hb[12], 100);            /* "tick max" field: a marker for this test */
            put16(&hb[18], (uint16_t)g_bad);
            hb[22] = 7;
            send_frame(T_HEARTBEAT, hb, sizeof(hb));
        }

        if (g_stream_hz && now - last_sample >= 10U)
        {
            last_sample = now;
            uint8_t s[58];
            memset(s, 0, sizeof(s));
            put32(&s[0], samples_sent);
            put32(&s[4], now * 1000U);
            put16(&s[48], 1000); put16(&s[50], 1000); put16(&s[52], 1000); put16(&s[54], 1000);
            send_frame(T_SAMPLE, s, sizeof(s));
            samples_sent++;
        }

        uint32_t up = (now - t_start) / 1000U;
        if (!verdict_done && up >= VERDICT_S)
        {
            verdict_done = true;
            tc_print("\r\n  --- after 60 s ---\r\n");
            tc_result(g_frames > 0, "frames received from the ESP32",
                      "nothing: ESP32 powered?  Wiring: " WIRING);
            tc_result(g_pings >= VERDICT_S - 5U, "ESP32 pings arrive once a second (>= 55)",
                      "pings missing: ESP32 stalls or the line drops bytes");
            tc_result(g_bad == 0, "no CRC errors from the ESP32", "noise/baud mismatch: check wiring length and GND");
            tc_result(g_stalls == 0, "ESP32 never silent for more than 1.5 s",
                      "ESP32 stalled: log storage nearly full or Wi-Fi busy - this causes the flight-log gaps");
            tc_result(samples_sent >= (VERDICT_S - 5U) * 100U, "100 Hz sample stream sent to the ESP32",
                      "the ESP32 never asked for the stream");
            tc_summary("esp32_link");
            tc_print("  (still running: status every 5 s; check the ESP32 page shows bad 0)\r\n");
        }

        if (now - last_report >= 5000U)
        {
            last_report = now;
            tc_print("  t="); tc_u32(up);
            tc_print("s  from ESP32: frames "); tc_u32(g_frames);
            tc_print(" pings "); tc_u32(g_pings);
            tc_print(" bad "); tc_u32(g_bad);
            tc_print(" longest gap "); tc_u32(g_longest_gap_ms);
            tc_print(" ms stalls "); tc_u32(g_stalls);
            tc_print(" | to ESP32: samples "); tc_u32(samples_sent);
            tc_print(" stream "); tc_u32(g_stream_hz); tc_print(" Hz");
            if (PORT_ESP_I2C != PORT_NONE)
            {
                tc_print(" | I2C rounds ok "); tc_u32(esp_link_rounds_ok());
                tc_print(" repeated "); tc_u32(esp_link_rounds_bad());
            }
            tc_print("\r\n");
        }
    }
    return 0;
}
