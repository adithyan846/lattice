/***********************************************************************************
 * FILE ID         : tune_link_helpers.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Frame building / parsing for the tune_link host tests.
 *                   The CRC and framing are written out again here on purpose
 *                   (not taken from tune_link.c), so a change to one side
 *                   that breaks the wire format fails the test.
 *
 *   frame: A5 5A | type | len | payload[len] | crc16 lo hi
 *   crc16: CCITT-FALSE (poly 0x1021, init 0xFFFF) over type, len, payload
 ***********************************************************************************/
#ifndef LATTICE_TUNE_LINK_HELPERS_H
#define LATTICE_TUNE_LINK_HELPERS_H

#include "test.h"
#include "fake_hal.h"
#include "tune_link.h"

#define T_HEARTBEAT 0x01
#define T_SAMPLE    0x02
#define T_EVENT     0x03
#define T_TEXT      0x04
#define T_MAVLINK   0x05
#define T_PARAM     0x10
#define T_ACK       0x11
#define T_STORE     0x22
#define C_PING      0x81
#define C_LIST      0x82
#define C_SET       0x84
#define C_STREAM    0x85
#define C_LEVEL     0x87
#define C_SAVE      0x88
#define C_STORE_GET 0x8B
#define C_EVENTS    0x8C
#define C_MAVLINK   0x8D

#define UART_USB    HAL_UART_0
#define UART_ESP    HAL_UART_2

typedef struct { uint8_t type, len; uint8_t p[64]; } frame_t;

static uint16_t h_crc(const uint8_t *d, uint32_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--)
    {
        crc ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static uint32_t h_build(uint8_t *out, uint8_t type, const uint8_t *p, uint8_t len)
{
    out[0] = 0xA5; out[1] = 0x5A; out[2] = type; out[3] = len;
    if (len) memcpy(out + 4, p, len);
    uint16_t c = h_crc(out + 2, 2U + len);
    out[4 + len] = (uint8_t)c;
    out[5 + len] = (uint8_t)(c >> 8);
    return 6U + len;
}

static void h_send(hal_uart_t u, uint8_t type, const uint8_t *p, uint8_t len)
{
    uint8_t f[80];
    uint32_t n = h_build(f, type, p, len);
    if (u == UART_USB)
        for (uint32_t i = 0; i < n; i++) (void)tune_link_feed_usb(f[i]);
    else
        fake_uart_push_rx(u, f, n);
}

/* Parse every frame the firmware sent on u (and clear it).  Returns count;
 * a bad CRC or stray byte counts in *junk. */
static int h_frames(hal_uart_t u, frame_t *out, int max, int *junk)
{
    const uint8_t *b = fake_uart_tx(u);
    uint32_t n = fake_uart_tx_len(u), i = 0;
    int count = 0, bad = 0;
    while (i < n)
    {
        if (i + 6 <= n && b[i] == 0xA5 && b[i + 1] == 0x5A && i + 6U + b[i + 3] <= n)
        {
            uint8_t len = b[i + 3];
            uint16_t c = h_crc(b + i + 2, 2U + len);
            if (b[i + 4 + len] == (uint8_t)c && b[i + 5 + len] == (uint8_t)(c >> 8))
            {
                if (count < max)
                {
                    out[count].type = b[i + 2];
                    out[count].len = len;
                    memcpy(out[count].p, b + i + 4, len);
                }
                count++;
                i += 6U + len;
                continue;
            }
        }
        bad++;
        i++;
    }
    fake_uart_tx_clear(u);
    if (junk) *junk = bad;
    return count < max ? count : max;
}

static const frame_t *h_find(const frame_t *f, int n, uint8_t type)
{
    for (int i = 0; i < n; i++)
        if (f[i].type == type) return &f[i];
    return NULL;
}

static const frame_t *h_find_ack(const frame_t *f, int n, uint8_t cmd)
{
    for (int i = 0; i < n; i++)
        if (f[i].type == T_ACK && f[i].p[0] == cmd) return &f[i];
    return NULL;
}

static uint16_t h_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t h_u32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

/* Run the link for ms milliseconds of fake time. */
static void h_pump(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++)
    {
        fake_time_advance_ms(1);
        tune_link_service();
    }
}

#endif
